package frc.robot.mechanisms;

import static frc.robot.Constants.ElevatorArmConstants.*;
import static org.wpilib.units.Units.Seconds;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.trajectory.TrapezoidProfile.Constraints;
import org.wpilib.math.trajectory.TrapezoidProfile.State;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * Elevator + arm controlled by end-effector position (x, y) using inverse kinematics, as a
 * Commands v3 {@link Mechanism}. Settings live in {@code Constants.ElevatorArmConstants}.
 *
 * <p>Coordinates (meters): x = forward from robot center, y = up from the floor.
 *
 * <ul>
 *   <li>Elevator: carriage height h in meters (0 = fully down). Relative encoder on the NEO; the
 *       code converts meters to motor rotations because REVLib 2027 removed conversion factors.
 *       Zeroed at boot, so <b>the elevator should be fully down when the robot code starts</b>. If
 *       it wasn't, or its SPARK rebooted (which resets the count), run {@link
 *       #homeElevatorCommand()}: it drives down gently on a low current limit until the elevator
 *       stalls on the bottom, then zeros there (the 2026 robot's method). After a SPARK reboot the
 *       mechanism refuses new goals until homed.
 *   <li>Arm: angle from horizontal, positive = up. Through Bore absolute encoder on the arm pivot
 *       (1:1), reading rotations 0..1 and zeroed with the arm horizontal (Pit: Rezero Arm). The
 *       SPARK's position wrapping handles the 0/1 crossover at horizontal.
 * </ul>
 *
 * <p>Each joint runs its own WPILib trapezoid profile on the robot controller; the SPARKs run P(D)
 * onboard and get gravity/velocity feedforward as arbitrary feedforward in volts.
 *
 * <p>{@link #periodic()} must be called every loop (Robot.robotPeriodic does this, after the
 * scheduler, so a goal set by a command is used the same loop). It keeps driving toward the latest
 * goal whether or not a command is running; commands just change the goal. Requiring this mechanism
 * stops two commands from fighting over the goal.
 *
 * <p>For tuning and zeroing, either joint can be switched to a fixed voltage with {@link
 * #setElevatorVoltage} / {@link #setArmVoltage}. That joint drops back to holding its current
 * position if it reaches a limit, on {@link #holdHere()}, or when the robot is disabled.
 */
public class ElevatorArm implements Mechanism {
  private static final double DT = 0.02;
  private static final double TWO_PI = 2 * Math.PI;

  private ElevatorArmGains m_gains = ElevatorArmGains.defaults();
  private Constraints m_elevMaxConstraints;
  private Constraints m_armMaxConstraints;

  // Elevator FF in meters; arm FF in radians (ArmFeedforward expects radians).
  private final ElevatorFeedforward m_elevFF;
  private final ArmFeedforward m_armFF;

  // ---------------- Hardware ----------------
  private final SparkMax m_elevMotor;
  private final SparkMax m_armMotor;
  private final RelativeEncoder m_elevEncoder;
  private final SparkAbsoluteEncoder m_armEncoder;
  private final SparkClosedLoopController m_elevController;
  private final SparkClosedLoopController m_armController;
  private final Alert m_armEncoderAlert =
      new Alert("ElevatorArm", "ArmEncoder", "Arm absolute encoder not responding", Alert.Level.HIGH);
  private final Alert m_notHomedAlert =
      new Alert(
          "ElevatorArm",
          "NotHomed",
          "Elevator lost its position (SPARK rebooted). Home it before use.",
          Alert.Level.HIGH);

  /** False after an elevator SPARK reboot until homed. Assumed true at boot (elevator down). */
  private boolean m_elevHomed = true;
  private boolean m_homing = false;

  // Idle modes. Brake unless the Tune op mode switches one to coast while it's selected.
  private boolean m_elevBrake = true;
  private boolean m_armBrake = true;

  // ---------------- Profile state ----------------
  // Elevator in meters, arm in rotations (signed: -0.5..0.5, 0 = horizontal).
  private TrapezoidProfile m_elevProfile;
  private TrapezoidProfile m_armProfile;
  private State m_elevProfileState = new State();
  private State m_armProfileState = new State();
  private State m_elevGoal = new State();
  private State m_armGoal = new State();

  // Fixed-voltage overrides for tuning/zeroing; NaN = normal closed-loop control.
  private double m_elevVoltsOverride = Double.NaN;
  private double m_armVoltsOverride = Double.NaN;

  // Last commanded end-effector target, for nudging.
  private double m_targetX;
  private double m_targetY;

  // ---------------- Simulation (ideal: each joint is exactly at its setpoint) ----------------
  private final SparkRelativeEncoderSim m_elevEncoderSim;
  private final SparkAbsoluteEncoderSim m_armEncoderSim;
  /** Sim only: the arm encoder's raw (offset-free) reading, so zero offsets can be modeled. */
  private double m_simArmRawRot = 0.0;
  /** Sim only: true height minus what the encoder reads (nonzero after a SPARK reboot). */
  private double m_simElevOffsetM = 0.0;

  // ---------------- Telemetry (/ElevatorArm) ----------------
  private final DoublePublisher m_targetXPub;
  private final DoublePublisher m_targetYPub;
  private final DoublePublisher m_elevGoalPub;
  private final DoublePublisher m_armGoalDegPub;
  private final DoublePublisher m_elevSetpointPub;
  private final DoublePublisher m_armSetpointDegPub;
  private final DoublePublisher m_elevMeasuredPub;
  private final DoublePublisher m_armMeasuredDegPub;
  private final DoublePublisher m_elevVelocityPub;
  private final DoublePublisher m_armVelocityDegPub;
  private final DoublePublisher m_elevVoltsPub;
  private final DoublePublisher m_armVoltsPub;
  private final DoublePublisher m_elevCurrentPub;
  private final DoublePublisher m_armCurrentPub;
  private final BooleanPublisher m_atGoalPub;
  private final BooleanPublisher m_lastTargetReachablePub;
  private final BooleanPublisher m_homedPub;
  private final StringPublisher m_homingStatusPub;

  /** Joint positions that put the end effector at a target. */
  public record JointTargets(double elevatorM, double armRad) {}

  public ElevatorArm() {
    m_elevFF =
        new ElevatorFeedforward(
            m_gains.elevatorKs(), m_gains.elevatorKg(), m_gains.elevatorKv(), m_gains.elevatorKa());
    m_armFF = new ArmFeedforward(m_gains.armKs(), m_gains.armKg(), m_gains.armKv(), m_gains.armKa());
    updateConstraints();

    m_elevMotor = new SparkMax(CAN_BUS, ELEVATOR_CAN_ID, MotorType.kBrushless);
    m_armMotor = new SparkMax(CAN_BUS, ARM_CAN_ID, MotorType.kBrushless);
    m_elevEncoder = m_elevMotor.getEncoder();
    m_armEncoder = m_armMotor.getAbsoluteEncoder();
    m_elevController = m_elevMotor.getClosedLoopController();
    m_armController = m_armMotor.getClosedLoopController();

    // Same boot policy as the swerve modules: start from factory defaults and save, so leftover
    // settings can't leak in and a SPARK that reboots comes back configured. The reset keeps the
    // absolute encoder zero offset, so the arm's horizontal zero survives.
    m_elevMotor.configure(
        elevatorConfig(m_gains), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    m_armMotor.configure(
        armConfig(m_gains), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Homed at the bottom: the elevator must be fully down when the code starts.
    m_elevEncoder.setPosition(0);

    if (RobotBase.isSimulation()) {
      m_elevEncoderSim = new SparkRelativeEncoderSim(m_elevMotor);
      m_armEncoderSim = new SparkAbsoluteEncoderSim(m_armMotor);
      m_simArmRawRot = wrap(getArmZeroOffset()); // start with the arm reading horizontal
      simPublishArmReading();
    } else {
      m_elevEncoderSim = null;
      m_armEncoderSim = null;
    }

    NetworkTable table = NetworkTableInstance.getDefault().getTable("ElevatorArm");
    m_targetXPub = table.getDoubleTopic("TargetX_m").publish();
    m_targetYPub = table.getDoubleTopic("TargetY_m").publish();
    m_elevGoalPub = table.getDoubleTopic("ElevatorGoal_m").publish();
    m_armGoalDegPub = table.getDoubleTopic("ArmGoal_deg").publish();
    m_elevSetpointPub = table.getDoubleTopic("ElevatorProfileSetpoint_m").publish();
    m_armSetpointDegPub = table.getDoubleTopic("ArmProfileSetpoint_deg").publish();
    m_elevMeasuredPub = table.getDoubleTopic("ElevatorMeasured_m").publish();
    m_armMeasuredDegPub = table.getDoubleTopic("ArmMeasured_deg").publish();
    m_elevVelocityPub = table.getDoubleTopic("ElevatorVelocity_mps").publish();
    m_armVelocityDegPub = table.getDoubleTopic("ArmVelocity_degps").publish();
    m_elevVoltsPub = table.getDoubleTopic("ElevatorAppliedVolts").publish();
    m_armVoltsPub = table.getDoubleTopic("ArmAppliedVolts").publish();
    m_elevCurrentPub = table.getDoubleTopic("ElevatorCurrent_A").publish();
    m_armCurrentPub = table.getDoubleTopic("ArmCurrent_A").publish();
    m_atGoalPub = table.getBooleanTopic("AtGoal").publish();
    m_lastTargetReachablePub = table.getBooleanTopic("LastTargetReachable").publish();
    m_lastTargetReachablePub.set(true);
    m_homedPub = table.getBooleanTopic("ElevatorHomed").publish();
    m_homingStatusPub = table.getStringTopic("HomingStatus").publish();
    m_homingStatusPub.set("Zeroed at boot (assumed fully down)");

    // Start with no stale "has reset" flag, so only reboots after now are caught.
    m_elevMotor.clearFaults();
    m_armMotor.clearFaults();

    resetToCurrent();
  }

  private static SparkMaxConfig elevatorConfig(ElevatorArmGains gains) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .inverted(ELEVATOR_MOTOR_INVERTED)
        .smartCurrentLimit(ELEVATOR_CURRENT_LIMIT_A);
    config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder);
    applyElevatorPid(config, gains);
    // Backup travel limits on the SPARK itself, in case the code ever commands past them.
    config
        .softLimit
        .forwardSoftLimit(ELEVATOR_MAX_M / ELEVATOR_METERS_PER_MOTOR_ROTATION)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(ELEVATOR_MIN_M / ELEVATOR_METERS_PER_MOTOR_ROTATION)
        .reverseSoftLimitEnabled(true);
    config.signals.primaryEncoderPositionPeriodMs(10).primaryEncoderVelocityPeriodMs(20);
    return config;
  }

  private static SparkMaxConfig armConfig(ElevatorArmGains gains) {
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .inverted(ARM_MOTOR_INVERTED)
        .smartCurrentLimit(ARM_CURRENT_LIMIT_A);
    // Zero offset is deliberately not set here: Pit: Rezero Arm sets it, and the reset at boot
    // keeps it.
    config
        .absoluteEncoder
        .apply(
            ARM_THROUGH_BORE_ENCODER_V2
                ? AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2
                : AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder)
        .inverted(ARM_ENCODER_INVERTED);
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, 1);
    applyArmPid(config, gains);
    config.signals.absoluteEncoderPositionPeriodMs(10).absoluteEncoderVelocityPeriodMs(20);
    return config;
  }

  /** Elevator PID in native units (motor rotations): converted from duty cycle per meter. */
  private static void applyElevatorPid(SparkMaxConfig config, ElevatorArmGains gains) {
    config.closedLoop.pid(
        gains.elevatorP() * ELEVATOR_METERS_PER_MOTOR_ROTATION,
        0.0,
        gains.elevatorD() * ELEVATOR_METERS_PER_MOTOR_ROTATION);
  }

  /** Arm PID in native units (arm rotations): converted from duty cycle per radian. */
  private static void applyArmPid(SparkMaxConfig config, ElevatorArmGains gains) {
    config.closedLoop.pid(gains.armP() * TWO_PI, 0.0, gains.armD() * TWO_PI);
  }

  // ======================================================================
  //  Live tuning
  // ======================================================================

  public ElevatorArmGains getGains() {
    return m_gains;
  }

  /**
   * Apply new gains and motion limits right away. Not saved to the SPARKs, so a reboot or code
   * restart goes back to Constants; copy values you like into Constants.
   */
  public void applyGains(ElevatorArmGains gains) {
    ElevatorArmGains old = m_gains;
    m_gains = gains;

    m_elevFF.setKs(gains.elevatorKs());
    m_elevFF.setKg(gains.elevatorKg());
    m_elevFF.setKv(gains.elevatorKv());
    m_elevFF.setKa(gains.elevatorKa());
    m_armFF.setKs(gains.armKs());
    m_armFF.setKg(gains.armKg());
    m_armFF.setKv(gains.armKv());
    m_armFF.setKa(gains.armKa());

    if (gains.elevatorP() != old.elevatorP() || gains.elevatorD() != old.elevatorD()) {
      SparkMaxConfig config = new SparkMaxConfig();
      applyElevatorPid(config, gains);
      m_elevMotor.configure(
          config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
    if (gains.armP() != old.armP() || gains.armD() != old.armD()) {
      SparkMaxConfig config = new SparkMaxConfig();
      applyArmPid(config, gains);
      m_armMotor.configure(
          config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    updateConstraints();
    // New limits apply to the move in progress, re-timed from where the joints are now.
    syncProfiles();
  }

  private void updateConstraints() {
    // Guard against zero/negative limits typed into a dashboard.
    m_elevMaxConstraints =
        new Constraints(
            Math.max(1e-3, m_gains.elevatorMaxVelocity()),
            Math.max(1e-3, m_gains.elevatorMaxAccel()));
    m_armMaxConstraints =
        new Constraints(
            Math.max(1e-3, m_gains.armMaxVelocity()), Math.max(1e-3, m_gains.armMaxAccel()));
  }

  /**
   * Drive the elevator at a fixed voltage (tuning). The arm keeps its normal control. Stops and
   * holds if the elevator reaches its top or bottom limit while pushing further.
   */
  public void setElevatorVoltage(double volts) {
    m_elevVoltsOverride = volts;
  }

  /**
   * Drive the arm at a fixed voltage (tuning, zeroing). The elevator keeps its normal control.
   * Stops and holds if the arm reaches an angle limit or the collision zone while pushing further.
   */
  public void setArmVoltage(double volts) {
    m_armVoltsOverride = volts;
  }

  /**
   * Brake or coast each motor. Only affects what a motor does at zero output (disabled, a 0 V test,
   * a stopped motor), not profile tracking. Not saved: every boot starts in brake.
   */
  public void setIdleModes(boolean elevatorBrake, boolean armBrake) {
    if (elevatorBrake != m_elevBrake) {
      m_elevBrake = elevatorBrake;
      applyIdleMode(m_elevMotor, elevatorBrake);
    }
    if (armBrake != m_armBrake) {
      m_armBrake = armBrake;
      applyIdleMode(m_armMotor, armBrake);
    }
  }

  public boolean isElevatorBrake() {
    return m_elevBrake;
  }

  public boolean isArmBrake() {
    return m_armBrake;
  }

  private static void applyIdleMode(SparkMax motor, boolean brake) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /** Cancel any voltage override and hold both joints where they are now. */
  public void holdHere() {
    resetToCurrent();
  }

  // ======================================================================
  //  Arm encoder zeroing (used by Pit: Rezero Arm)
  // ======================================================================

  /** The arm encoder's reading in rotations [0, 1), or NaN if it isn't responding. */
  public double getArmAbsoluteRotations() {
    return m_armEncoder.getPosition().get(Double.NaN);
  }

  public double getArmZeroOffset() {
    return m_armMotor.configAccessor.absoluteEncoder.getZeroOffset();
  }

  /**
   * Change the arm encoder's zero offset. Only {@code persist = true} saves it to the SPARK's
   * memory. Drive the arm with {@code setArmVoltage(0)} first: right after a write the reading can
   * be one status frame stale, so closed-loop holding could jerk the arm.
   */
  public REVLibError setArmZeroOffset(double offsetRotations, boolean persist) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.absoluteEncoder.zeroOffset(wrap(offsetRotations));
    REVLibError err =
        m_armMotor.configure(
            config,
            ResetMode.kNoResetSafeParameters,
            persist ? PersistMode.kPersistParameters : PersistMode.kNoPersistParameters);
    simPublishArmReading();
    if (Double.isNaN(m_armVoltsOverride)) {
      holdArmHere(); // the angle frame moved; don't chase the old goal
    }
    return err;
  }

  /** Sim only: physically put the arm at a raw (offset-free) encoder reading. */
  public void simSetRawArmRotations(double rawRotations) {
    m_simArmRawRot = wrap(rawRotations);
    simPublishArmReading();
  }

  // ======================================================================
  //  Kinematics
  // ======================================================================

  /** Forward kinematics: joints -> end effector (x, y). */
  public static double[] forward(double elevatorM, double armRad) {
    double x = PIVOT_X0_M + ARM_LENGTH_M * Math.cos(armRad);
    double y = PIVOT_Y0_M + elevatorM + ARM_LENGTH_M * Math.sin(armRad);
    return new double[] {x, y};
  }

  /**
   * Inverse kinematics: end effector (x, y) -> joints. Returns null if no solution is inside the
   * joint limits and collision rule. When both solutions are valid, picks the one closest to the
   * current arm angle.
   */
  public static JointTargets solveIK(double x, double y, double currentArmRad) {
    double c = (x - PIVOT_X0_M) / ARM_LENGTH_M;
    if (Math.abs(c) > 1.0) {
      return null; // farther than the arm can reach
    }

    double up = Math.acos(c); // arm-up solution
    double[] angles = {up, -up}; // and arm-down solution

    JointTargets best = null;
    for (double th : angles) {
      double h = y - PIVOT_Y0_M - ARM_LENGTH_M * Math.sin(th);
      if (h < ELEVATOR_MIN_M || h > ELEVATOR_MAX_M) {
        continue;
      }
      if (th < ARM_MIN_RAD || th > ARM_MAX_RAD) {
        continue;
      }
      if (h < ELEVATOR_SAFE_HEIGHT_M && th < ARM_SAFE_MIN_RAD) {
        continue; // final pose would collide
      }
      if (best == null
          || Math.abs(th - currentArmRad) < Math.abs(best.armRad() - currentArmRad)) {
        best = new JointTargets(h, th);
      }
    }
    return best;
  }

  // ======================================================================
  //  Goals (used by the commands below; safe to call from your own commands too)
  // ======================================================================

  /**
   * Set the end-effector target to (x, y). Both joints start right away and are timed to finish
   * together. Returns false (and keeps the old goal) if the target is unreachable.
   */
  public boolean setTarget(double x, double y) {
    if (!m_elevHomed) {
      return false;
    }
    JointTargets t = solveIK(x, y, m_armProfileState.position * TWO_PI);
    m_lastTargetReachablePub.set(t != null);
    if (t == null) {
      return false;
    }

    m_targetX = x;
    m_targetY = y;
    m_elevGoal = new State(t.elevatorM(), 0);
    m_armGoal = new State(t.armRad() / TWO_PI, 0);
    syncProfiles();
    return true;
  }

  /** Nudge the target in real units, e.g. nudge(0, 0.05) = up 5 cm. */
  public boolean nudge(double dx, double dy) {
    return setTarget(m_targetX + dx, m_targetY + dy);
  }

  /**
   * Command the joints directly (e.g. a stow pose) when IK isn't needed. Clamped to the joint
   * limits, and the arm is raised to the safe angle if the elevator goal is below the safe height.
   * Returns false (and does nothing) while the elevator needs homing.
   */
  public boolean setJointGoals(double elevatorM, double armRad) {
    if (!m_elevHomed) {
      return false;
    }
    elevatorM = Math.clamp(elevatorM, ELEVATOR_MIN_M, ELEVATOR_MAX_M);
    armRad = Math.clamp(armRad, ARM_MIN_RAD, ARM_MAX_RAD);
    if (elevatorM < ELEVATOR_SAFE_HEIGHT_M && armRad < ARM_SAFE_MIN_RAD) {
      armRad = ARM_SAFE_MIN_RAD;
    }
    m_elevGoal = new State(elevatorM, 0);
    m_armGoal = new State(armRad / TWO_PI, 0);
    double[] xy = forward(elevatorM, armRad);
    m_targetX = xy[0];
    m_targetY = xy[1];
    syncProfiles();
    return true;
  }

  public boolean isElevatorHomed() {
    return m_elevHomed;
  }

  /** True once both profiles have reached their goals. */
  public boolean atGoal() {
    return m_elevProfileState.equals(m_elevGoal) && m_armProfileState.equals(m_armGoal);
  }

  // ======================================================================
  //  Commands (Commands v3)
  // ======================================================================

  /**
   * Move the end effector to (x, y) and finish when both joints get there. Ends immediately (and
   * sets /ElevatorArm/LastTargetReachable false) if the target can't be reached.
   */
  public Command moveTo(double x, double y) {
    return run(coroutine -> {
          if (!setTarget(x, y)) {
            return;
          }
          coroutine.waitUntil(this::atGoal);
        })
        .named("ElevatorArm.MoveTo(" + x + ", " + y + ")");
  }

  /** Move the joints directly (e.g. stow) and finish when they get there. */
  public Command moveToJoints(double elevatorM, double armRad) {
    return run(coroutine -> {
          if (setJointGoals(elevatorM, armRad)) {
            coroutine.waitUntil(this::atGoal);
          }
        })
        .named("ElevatorArm.MoveToJoints");
  }

  /** Nudge the target once, e.g. bound to a D-pad press. Does nothing if the result is unreachable. */
  public Command nudgeCommand(double dx, double dy) {
    return run(coroutine -> nudge(dx, dy)).named("ElevatorArm.Nudge");
  }

  /**
   * Home the elevator: raise the arm clear of the collision zone, drive down gently on a low current
   * limit until the elevator stalls on the bottom, then zero there. Safe to run any time; it's the
   * fix for a robot that booted with the elevator up or whose elevator SPARK rebooted.
   */
  public Command homeElevatorCommand() {
    return run(coroutine -> homeElevator(coroutine))
        .whenCanceled(this::holdHere)
        .named("ElevatorArm.HomeElevator");
  }

  /**
   * The homing routine, for use inside a command that already requires this mechanism. Returns true
   * if the elevator was zeroed. If it's interrupted, call {@link #holdHere()}, which also restores
   * the normal current and soft limits.
   */
  public boolean homeElevator(Coroutine coroutine) {
    if (!m_armEncoder.getPosition().isValid()) {
      return homingDone(false, "FAILED: arm encoder not responding, can't confirm the arm is clear");
    }

    // 1. Arm up to at least the safe angle, so the elevator can go all the way down.
    double safeRot = ARM_SAFE_MIN_RAD / TWO_PI;
    if (signedArmRotations() < safeRot) {
      m_homingStatusPub.set("Raising arm clear...");
      m_armGoal = new State(safeRot, 0);
      m_armProfile = new TrapezoidProfile(m_armMaxConstraints);
      coroutine.waitUntil(() -> m_armProfileState.equals(m_armGoal), Seconds.of(3));
    }

    // 2. Down on a low current limit, with the bottom soft limit off (the zero may be wrong).
    m_homingStatusPub.set("Homing: driving down...");
    m_homing = true;
    SparkMaxConfig config = new SparkMaxConfig();
    config.smartCurrentLimit(ELEVATOR_HOMING_CURRENT_LIMIT_A);
    config.softLimit.reverseSoftLimitEnabled(false);
    m_elevMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

    // 3. Wait for it to stop on the bottom.
    Timer timer = Timer.createStarted();
    double stoppedSince = Double.NaN;
    while (timer.get() < ELEVATOR_HOMING_TIMEOUT_SEC) {
      setElevatorVoltage(ELEVATOR_HOMING_VOLTS);
      boolean stopped =
          timer.get() > 0.3 && Math.abs(getElevatorVelocityMps()) < ELEVATOR_HOMING_STALL_MPS;
      if (!stopped) {
        stoppedSince = Double.NaN;
      } else if (Double.isNaN(stoppedSince)) {
        stoppedSince = timer.get();
      } else if (timer.get() - stoppedSince >= ELEVATOR_HOMING_STALL_SEC) {
        endHoming();
        m_elevEncoder.setPosition(0);
        if (m_elevEncoderSim != null) {
          m_elevEncoderSim.setPosition(0);
          m_simElevOffsetM = 0.0; // it really is on the bottom
        }
        m_elevHomed = true;
        // Hold at exactly 0: the encoder reading may still be the old value for one status frame.
        holdElevatorAt(0.0);
        return homingDone(true, "Homed: zeroed at the bottom");
      }
      coroutine.yield();
    }
    endHoming();
    holdElevatorHere();
    return homingDone(false, "FAILED: never stopped within the timeout; kept the old zero");
  }

  private boolean homingDone(boolean ok, String status) {
    m_homingStatusPub.set(status);
    System.out.println("[ElevatorArm] " + status);
    if (!ok) {
      DriverStationErrors.reportWarning("Elevator homing " + status, false);
    }
    return ok;
  }

  /** Restore the normal current limit and bottom soft limit after homing. */
  private void endHoming() {
    if (!m_homing) {
      return;
    }
    m_homing = false;
    SparkMaxConfig config = new SparkMaxConfig();
    config.smartCurrentLimit(ELEVATOR_CURRENT_LIMIT_A);
    config.softLimit.reverseSoftLimitEnabled(true);
    m_elevMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  // ======================================================================
  //  Loop
  // ======================================================================

  /** Call every loop, after the scheduler. */
  public void periodic() {
    handleSparkReboots();
    publishMeasured();
    m_homedPub.set(m_elevHomed);
    m_notHomedAlert.set(!m_elevHomed);

    if (RobotState.isDisabled()) {
      resetToCurrent(); // also clears any voltage override
      return;
    }

    // Arm encoder unplugged or not responding: don't feed a garbage angle to the arm.
    boolean armEncoderOk = m_armEncoder.getPosition().isValid();
    m_armEncoderAlert.set(!armEncoderOk);

    double h = getElevatorHeightM();
    double armRad = getArmAngleRad();

    // ---- Voltage overrides: stop pushing past a limit, and hold there instead. ----
    if (!Double.isNaN(m_elevVoltsOverride) && !m_homing) {
      // Position unknown until homed: limits can't be trusted, so don't allow voltage tests.
      boolean pushingPastTop = h >= ELEVATOR_MAX_M && m_elevVoltsOverride > 0;
      boolean pushingPastBottom = h <= ELEVATOR_MIN_M && m_elevVoltsOverride < 0;
      if (!m_elevHomed || pushingPastTop || pushingPastBottom) {
        holdElevatorHere();
      }
    }
    if (!Double.isNaN(m_armVoltsOverride)) {
      boolean pushingPastTop = armRad >= ARM_MAX_RAD && m_armVoltsOverride > 0;
      boolean pushingPastBottom =
          m_armVoltsOverride < 0
              && (armRad <= ARM_MIN_RAD
                  || (h < ELEVATOR_SAFE_HEIGHT_M && armRad <= ARM_SAFE_MIN_RAD));
      if (armEncoderOk && (pushingPastTop || pushingPastBottom)) {
        holdArmHere();
      }
    }

    // ---- Elevator ----
    double elevMotorRot = Double.NaN;
    if (!Double.isNaN(m_elevVoltsOverride)) {
      m_elevMotor.setVoltage(m_elevVoltsOverride);
      // Keep the profile following reality so switching back to closed loop doesn't jump.
      m_elevProfileState = new State(h, 0);
      m_elevGoal = new State(h, 0);
    } else {
      State elevNext = m_elevProfile.calculate(DT, m_elevProfileState, m_elevGoal);
      // 2027 rename: calculateWithVelocities(...) is now calculate(current, next).
      double elevFFVolts = m_elevFF.calculate(m_elevProfileState.velocity, elevNext.velocity);
      elevMotorRot = elevNext.position / ELEVATOR_METERS_PER_MOTOR_ROTATION;
      // The 4-argument setSetpoint takes the arbitrary feedforward in volts.
      m_elevController.setSetpoint(
          elevMotorRot, ControlType.kPosition, ClosedLoopSlot.kSlot0, elevFFVolts);
      m_elevProfileState = elevNext;
    }

    // ---- Arm ----
    double armSetpointRot = Double.NaN;
    if (!armEncoderOk) {
      m_armMotor.stopMotor();
    } else if (!Double.isNaN(m_armVoltsOverride)) {
      m_armMotor.setVoltage(m_armVoltsOverride);
      m_armProfileState = new State(armRad / TWO_PI, 0);
      m_armGoal = new State(armRad / TWO_PI, 0);
    } else {
      // Collision rule while moving: if the elevator is still low, hold the arm at or above the
      // safe angle. The arm continues to its real goal once the elevator clears.
      State armGoalNow = m_armGoal;
      double armSafeRot = ARM_SAFE_MIN_RAD / TWO_PI;
      if (m_elevProfileState.position < ELEVATOR_SAFE_HEIGHT_M
          && m_armGoal.position < armSafeRot) {
        armGoalNow = new State(armSafeRot, 0);
      }
      State armNext = m_armProfile.calculate(DT, m_armProfileState, armGoalNow);
      double armFFVolts =
          m_armFF.calculate(
              m_armProfileState.position * TWO_PI,
              m_armProfileState.velocity * TWO_PI,
              armNext.velocity * TWO_PI);
      // The SPARK's wrapped range is 0..1, so send -0.05 as 0.95.
      armSetpointRot = wrap(armNext.position);
      m_armController.setSetpoint(
          armSetpointRot, ControlType.kPosition, ClosedLoopSlot.kSlot0, armFFVolts);
      m_armProfileState = armNext;
    }

    if (m_elevEncoderSim != null) {
      // Ideal sim: a closed-loop joint is exactly at its setpoint; a voltage-driven one stays put.
      if (!Double.isNaN(elevMotorRot)) {
        m_elevEncoderSim.setPosition(elevMotorRot);
        m_elevEncoderSim.setVelocity(0);
      } else if (m_homing) {
        // Homing: falls at 0.3 m/s until it really reaches the bottom, then stalls.
        double trueH = getElevatorHeightM() + m_simElevOffsetM;
        double newTrueH = Math.max(0.0, trueH - 0.3 * DT);
        m_elevEncoderSim.setPosition(
            (newTrueH - m_simElevOffsetM) / ELEVATOR_METERS_PER_MOTOR_ROTATION);
        m_elevEncoderSim.setVelocity(
            newTrueH > 0 ? -0.3 / ELEVATOR_METERS_PER_MOTOR_ROTATION * 60.0 : 0.0);
      }
      if (!Double.isNaN(armSetpointRot)) {
        m_simArmRawRot = wrap(armSetpointRot + getArmZeroOffset());
        simPublishArmReading();
      }
    }

    m_targetXPub.set(m_targetX);
    m_targetYPub.set(m_targetY);
    m_elevGoalPub.set(m_elevGoal.position);
    m_armGoalDegPub.set(m_armGoal.position * 360);
    m_elevSetpointPub.set(m_elevProfileState.position);
    m_armSetpointDegPub.set(m_armProfileState.position * 360);
    m_atGoalPub.set(atGoal());
  }

  // ======================================================================
  //  Helpers
  // ======================================================================

  /** Measured elevator height in meters. */
  public double getElevatorHeightM() {
    return m_elevEncoder.getPosition().get(0.0) * ELEVATOR_METERS_PER_MOTOR_ROTATION;
  }

  /** Measured elevator velocity in m/s (the SPARK reports RPM). */
  public double getElevatorVelocityMps() {
    return m_elevEncoder.getVelocity().get(0.0) / 60.0 * ELEVATOR_METERS_PER_MOTOR_ROTATION;
  }

  /** Measured arm angle in radians (from horizontal, positive up). */
  public double getArmAngleRad() {
    return signedArmRotations() * TWO_PI;
  }

  private void publishMeasured() {
    m_elevMeasuredPub.set(getElevatorHeightM());
    m_armMeasuredDegPub.set(signedArmRotations() * 360);
    // Velocities are reported in RPM (REVLib 2027 has no conversion factors).
    m_elevVelocityPub.set(getElevatorVelocityMps());
    m_armVelocityDegPub.set(m_armEncoder.getVelocity().get(0.0) / 60.0 * 360.0);
    m_elevVoltsPub.set(
        m_elevMotor.getAppliedOutput().get(0.0) * m_elevMotor.getBusVoltage().get(0.0));
    m_armVoltsPub.set(
        m_armMotor.getAppliedOutput().get(0.0) * m_armMotor.getBusVoltage().get(0.0));
    m_elevCurrentPub.set(m_elevMotor.getOutputCurrent().get(0.0));
    m_armCurrentPub.set(m_armMotor.getOutputCurrent().get(0.0));
  }

  /**
   * Start both profiles from where the mechanism really is, hold there, drop overrides, and end any
   * homing in progress.
   */
  private void resetToCurrent() {
    endHoming();
    holdElevatorHere();
    holdArmHere();
    double[] xy = forward(m_elevGoal.position, m_armGoal.position * TWO_PI);
    m_targetX = xy[0];
    m_targetY = xy[1];
  }

  private void holdElevatorHere() {
    holdElevatorAt(getElevatorHeightM());
  }

  private void holdElevatorAt(double h) {
    m_elevVoltsOverride = Double.NaN;
    m_elevProfileState = new State(h, 0);
    m_elevGoal = new State(h, 0);
    m_elevProfile = new TrapezoidProfile(m_elevMaxConstraints);
  }

  private void holdArmHere() {
    m_armVoltsOverride = Double.NaN;
    double armRot = signedArmRotations();
    m_armProfileState = new State(armRot, 0);
    m_armGoal = new State(armRot, 0);
    m_armProfile = new TrapezoidProfile(m_armMaxConstraints);
  }

  /** Absolute encoder reads 0..1; turn 0.95 into -0.05 so arm-down angles are negative. */
  private double signedArmRotations() {
    double r = m_armEncoder.getPosition().get(0.0);
    return (r > 0.5) ? r - 1.0 : r;
  }

  /**
   * A SPARK that rebooted (brownout, loose power) comes back with the settings saved at boot, so
   * re-send the live ones (tuned gains). The elevator's motor encoder restarts at 0, so its position
   * is lost until homed.
   */
  private void handleSparkReboots() {
    if (hasRebooted(m_elevMotor)) {
      m_elevMotor.configureAsync(
          elevatorConfig(m_gains),
          ResetMode.kNoResetSafeParameters,
          PersistMode.kNoPersistParameters);
      applyIdleMode(m_elevMotor, m_elevBrake);
      m_homing = false;
      m_elevHomed = false;
      holdElevatorHere();
      m_homingStatusPub.set("NOT HOMED: elevator SPARK rebooted");
      DriverStationErrors.reportWarning(
          "Elevator SPARK MAX rebooted: position lost, home the elevator", false);
    }
    if (hasRebooted(m_armMotor)) {
      m_armMotor.configureAsync(
          armConfig(m_gains), ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
      applyIdleMode(m_armMotor, m_armBrake);
      DriverStationErrors.reportWarning("Arm SPARK MAX rebooted; re-applied config", false);
    }
  }

  private static boolean hasRebooted(SparkBase spark) {
    var sticky = spark.getStickyWarnings();
    if (sticky.isValid() && sticky.get().hasReset) {
      spark.clearFaults();
      return true;
    }
    return false;
  }

  /** Sim only: the elevator SPARK reboots (its encoder count restarts at 0). */
  public void simRebootElevatorSpark(double trueHeightM) {
    new com.revrobotics.sim.SparkSimFaultManager(m_elevMotor)
        .setStickyWarnings(new SparkBase.Warnings(0x40));
    m_elevEncoderSim.setPosition(0.0);
    m_simElevOffsetM = trueHeightM;
  }

  private static double wrap(double rotations) {
    return rotations - Math.floor(rotations);
  }

  private void simPublishArmReading() {
    if (m_armEncoderSim != null) {
      m_armEncoderSim.setPosition(wrap(m_simArmRawRot - getArmZeroOffset()));
    }
  }

  /**
   * Time both moves to finish together: find how long each joint takes at full speed, then slow
   * the faster one down to match.
   *
   * <p>Dividing max velocity by r and max acceleration by r^2 stretches a profile's time by
   * exactly r when it starts from rest. If a joint is already moving, the timing is close but not
   * exact, which is fine.
   */
  private void syncProfiles() {
    m_elevProfile = new TrapezoidProfile(m_elevMaxConstraints);
    m_armProfile = new TrapezoidProfile(m_armMaxConstraints);
    // 2027: totalTime() is gone; timeLeftUntil() gives the same answer without a calculate() call.
    double tElev = m_elevProfile.timeLeftUntil(m_elevProfileState, m_elevGoal);
    double tArm = m_armProfile.timeLeftUntil(m_armProfileState, m_armGoal);

    if (tElev < 1e-3 || tArm < 1e-3) {
      return; // one joint isn't moving
    }
    if (tElev < tArm) {
      m_elevProfile = new TrapezoidProfile(scale(m_elevMaxConstraints, tArm / tElev));
    } else if (tArm < tElev) {
      m_armProfile = new TrapezoidProfile(scale(m_armMaxConstraints, tElev / tArm));
    }
  }

  private static Constraints scale(Constraints c, double r) {
    return new Constraints(c.maxVelocity / r, c.maxAcceleration / (r * r));
  }
}
