package frc.robot.mechanisms;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.sim.SparkAbsoluteEncoderSim;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.system.Timer;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.util.Alert;

/**
 * One REV MAXSwerve module: NEO Vortex + SPARK Flex driving, NEO 550 + SPARK MAX turning, and a REV
 * through-bore encoder on the SPARK MAX data port in absolute mode.
 *
 * <p>Not a Mechanism by itself: the {@link Drive} mechanism owns all four modules so a command
 * either controls the whole drivetrain or none of it.
 */
public class MAXSwerveModule {
  private final String m_name;
  private final SparkFlex m_drivingSpark;
  private final SparkMax m_turningSpark;
  private final RelativeEncoder m_drivingEncoder;
  private final SparkAbsoluteEncoder m_turningEncoder;
  private final RelativeEncoder m_turningMotorEncoder;
  private final SparkClosedLoopController m_drivingController;
  private final SparkClosedLoopController m_turningController;

  /** Radians the absolute encoder reads when the wheel points forward (see Constants). */
  private final double m_chassisAngularOffset;

  private SwerveModuleVelocity m_desiredState = new SwerveModuleVelocity(0.0, new Rotation2d());

  /** How the module knows its steering angle. Only ever gets worse until code restarts. */
  public enum TurningHealth {
    /** Absolute encoder working normally. */
    OK,
    /** Absolute encoder failed; steering from the NEO 550's built-in encoder instead. */
    MOTOR_ENCODER_FALLBACK,
    /** No usable angle sensor; both motors coast and the wheel casters. */
    COASTING
  }

  // ---- Turning encoder health (see updateHealth) ----
  private TurningHealth m_health = TurningHealth.OK;
  private SwerveGains m_gains = SwerveGains.defaults();
  private boolean m_brakeRequested = true;
  /**
   * absolute reading - (motor rotations / reduction), in module rotations. Constant while both
   * encoders work (they're geared together), so a value captured while healthy stays valid for as
   * long as the SPARK MAX stays powered. Only captured from a window where the two clearly agreed.
   */
  private double m_referenceOffsetRot = 0;
  private boolean m_referenceValid = false;
  private double m_windowStartOffsetRot = Double.NaN;
  private int m_motorInvalidLoops = 0;

  // ---- Driving SPARK health ----
  /** Latched: the SPARK Flex stopped reporting, so wheel distance is estimated from commands. */
  private boolean m_driveOffline = false;

  private int m_driveInvalidLoops = 0;
  private double m_lastGoodDriveM = 0;
  private double m_estimatedDriveM = 0;
  private double m_lastHealthTime = Double.NaN;
  private final Alert m_driveAlert;
  // Simulation only: pretend SPARKs dropped off CAN.
  private boolean m_simDriveOffline = false;
  private boolean m_simTurningOffline = false;

  private final Alert m_faultAlert;
  private int m_invalidLoops = 0;
  private int m_sensorFaultLoops = 0;
  private int m_windowLoops = 0;
  private int m_badWindows = 0;
  private double m_windowMotorTravel = 0;
  private double m_windowAbsTravel = 0;
  private double m_lastMotorModuleRot = Double.NaN;
  private double m_lastAbsRot = Double.NaN;
  // While faulted: angle we assume the castering wheel trails at, and |distance| it has rolled.
  private Rotation2d m_faultedAngle = Rotation2d.ZERO;
  private double m_faultedDistanceM = 0;
  private double m_lastDriveM = Double.NaN;

  // Simulation: the SPARK sims don't model the mechanism, so we treat the loops as ideal.
  private final SparkRelativeEncoderSim m_drivingEncoderSim;
  private final SparkAbsoluteEncoderSim m_turningEncoderSim;
  private double m_simDrivePositionRot = 0.0;
  /** Simulated physical encoder angle with no zero offset applied, rotations. */
  private double m_simRawTurnRot = 0.0;
  private final SparkRelativeEncoderSim m_turningMotorEncoderSim;
  private double m_simTurnMotorRot = 0.0;
  private boolean m_simEncoderBroken = false;
  private double m_simFrozenAbsRot = 0.0;

  public MAXSwerveModule(
      String name,
      CANPort canBus,
      int drivingCanId,
      int turningCanId,
      double chassisAngularOffset) {
    m_name = name;
    m_drivingSpark = new SparkFlex(canBus, drivingCanId, MotorType.kBrushless);
    m_turningSpark = new SparkMax(canBus, turningCanId, MotorType.kBrushless);
    m_drivingEncoder = m_drivingSpark.getEncoder();
    m_turningEncoder = m_turningSpark.getAbsoluteEncoder();
    m_turningMotorEncoder = m_turningSpark.getEncoder();
    m_driveAlert =
        new Alert(
            "Alerts",
            "Drive/" + name + "/DrivingSpark",
            "Swerve " + name + " driving SPARK Flex offline",
            Alert.Level.HIGH);
    m_faultAlert =
        new Alert(
            "Alerts",
            "Drive/" + name + "/TurningEncoder",
            "Swerve " + name + " turning encoder failed",
            Alert.Level.HIGH);
    m_drivingController = m_drivingSpark.getClosedLoopController();
    m_turningController = m_turningSpark.getClosedLoopController();
    m_chassisAngularOffset = chassisAngularOffset;

    // Boot configuration, the same way REV's MAXSwerve template does it:
    //  - kResetSafeParameters: start from factory defaults, so nothing left on the SPARK by old
    //    code or REV Hardware Client can leak in. Per REVLib, this does NOT reset the CAN ID, motor
    //    type, idle mode, or the absolute encoder zero offset ("Duty Cycle Offset"), so jig zeros
    //    survive.
    //  - kPersistParameters: save it, so a SPARK that reboots mid-match comes back configured.
    // We never set the zero offset here; only the Rezero op modes write it.
    // Everything changed at runtime (tuned gains, coast, motor-encoder fallback) is NOT persisted,
    // so a reboot or power cycle always returns to these code defaults.
    m_drivingSpark.configure(
        drivingConfig(SwerveGains.defaults()),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
    m_turningSpark.configure(
        turningConfig(SwerveGains.defaults()),
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    // Clear sticky faults/warnings, so a later sticky "has reset" means the SPARK rebooted while
    // we were running (e.g. a brownout).
    m_drivingSpark.clearFaults();
    m_turningSpark.clearFaults();

    m_desiredState.angle = new Rotation2d(getAbsoluteRotations() * 2 * Math.PI);
    m_drivingEncoder.setPosition(0);

    if (RobotBase.isSimulation()) {
      m_drivingEncoderSim = new SparkRelativeEncoderSim(m_drivingSpark);
      m_turningEncoderSim = new SparkAbsoluteEncoderSim(m_turningSpark);
      m_turningMotorEncoderSim = new SparkRelativeEncoderSim(m_turningSpark);
    } else {
      m_drivingEncoderSim = null;
      m_turningEncoderSim = null;
      m_turningMotorEncoderSim = null;
    }
  }

  // ---------------------------------------------------------------------------------------------
  // Configuration
  // ---------------------------------------------------------------------------------------------

  // Base configs match REV's 2026 MAXSwerve template (and the 2026 robot) except where noted:
  //  - no conversion factors (removed in REVLib 2027); SwerveGains converts gains instead
  //  - feedforward kS/kA added (0 by default), Through Bore V1 preset, CAN bus status frames below
  // No voltage compensation, like REV's template: the feedforward is already in volts, and
  // compensating to 12 V would cap output at 12 V even on a fresh 13 V battery.

  private static SparkFlexConfig drivingConfig(SwerveGains gains) {
    SparkFlexConfig config = new SparkFlexConfig();
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(ModuleConstants.DRIVING_CURRENT_LIMIT_A);
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(gains.nativeDriveP(), gains.nativeDriveI(), gains.nativeDriveD())
        .outputRange(-1, 1);
    config
        .closedLoop
        .feedForward
        .kS(gains.driveKs())
        .kV(gains.nativeDriveKv())
        .kA(gains.nativeDriveKa());
    // Odometry runs every 20 ms; make sure the position/velocity frames are at least that fast.
    config.signals.primaryEncoderPositionPeriodMs(10).primaryEncoderVelocityPeriodMs(10);
    return config;
  }

  private static SparkMaxConfig turningConfig(SwerveGains gains) {
    SparkMaxConfig config = new SparkMaxConfig();
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(ModuleConstants.TURNING_CURRENT_LIMIT_A);
    config
        .absoluteEncoder
        .inverted(ModuleConstants.TURNING_ENCODER_INVERTED)
        // Sample averaging left at REV's default, as in their template.
        // Pulse-width timing only; does not touch the zero offset.
        .apply(
            ModuleConstants.THROUGH_BORE_ENCODER_V2
                ? AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2
                : AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder);
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(gains.nativeTurnP(), gains.nativeTurnI(), gains.nativeTurnD())
        .outputRange(-1, 1)
        // Let the controller go through 0 to get to the setpoint, e.g. 0.95 -> 0.05 rotations.
        // Bounds are in absolute-encoder rotations (REVLib 2027 alpha-9+, needs current firmware).
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, 1);
    config.signals.absoluteEncoderPositionPeriodMs(10).absoluteEncoderVelocityPeriodMs(20);
    // The NEO 550's built-in encoder: cross-checks the absolute encoder and is the fallback sensor.
    config.signals.primaryEncoderPositionPeriodMs(10);
    return config;
  }

  /**
   * Apply new PID/FF gains without touching anything else. Not persisted to flash: the code always
   * re-applies gains at boot, so flash only needs to hold the encoder zero.
   */
  public void applyGains(SwerveGains gains) {
    m_gains = gains;
    SparkFlexConfig driving = new SparkFlexConfig();
    driving.closedLoop.pid(gains.nativeDriveP(), gains.nativeDriveI(), gains.nativeDriveD());
    driving
        .closedLoop
        .feedForward
        .kS(gains.driveKs())
        .kV(gains.nativeDriveKv())
        .kA(gains.nativeDriveKa());
    m_drivingSpark.configureAsync(
        driving, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

    SparkMaxConfig turning;
    if (m_health == TurningHealth.MOTOR_ENCODER_FALLBACK) {
      turning = fallbackTurningConfig(gains);
    } else {
      turning = new SparkMaxConfig();
      turning.closedLoop.pid(gains.nativeTurnP(), gains.nativeTurnI(), gains.nativeTurnD());
    }
    m_turningSpark.configureAsync(
        turning, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /**
   * Turning closed loop on the NEO 550's built-in encoder (motor rotations). Same gains as normal,
   * rescaled: one module rotation is TURNING_MOTOR_REDUCTION motor rotations. Wrapping is off;
   * {@link #setTurningSetpoint} picks the nearest motor position instead.
   */
  private static SparkMaxConfig fallbackTurningConfig(SwerveGains gains) {
    double r = ModuleConstants.TURNING_MOTOR_REDUCTION;
    SparkMaxConfig config = new SparkMaxConfig();
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(gains.nativeTurnP() / r, gains.nativeTurnI() / r, gains.nativeTurnD() / r)
        .positionWrappingEnabled(false);
    return config;
  }

  // ---------------------------------------------------------------------------------------------
  // Absolute encoder zeroing (used by the pit rezero op mode)
  // ---------------------------------------------------------------------------------------------

  /** Current absolute encoder reading, rotations in [0, 1), with the current zero offset. */
  public double getAbsoluteRotations() {
    return m_turningEncoder.getPosition().get(Double.NaN);
  }

  /** The zero offset currently stored on the SPARK MAX, rotations in [0, 1). */
  public double getZeroOffset() {
    return m_turningSpark.configAccessor.absoluteEncoder.getZeroOffset();
  }

  /** Write a new absolute encoder zero offset. Optionally burn it to the SPARK's flash. */
  public REVLibError setZeroOffset(double offsetRotations, boolean persist) {
    // The absolute frame moves, so the motor-encoder reference must be re-learned.
    m_referenceValid = false;
    m_windowStartOffsetRot = Double.NaN;
    SparkMaxConfig config = new SparkMaxConfig();
    config.absoluteEncoder.zeroOffset(wrapRotations(offsetRotations));
    return m_turningSpark.configure(
        config,
        ResetMode.kNoResetSafeParameters,
        persist ? PersistMode.kPersistParameters : PersistMode.kNoPersistParameters);
  }

  // ---------------------------------------------------------------------------------------------
  // Control
  // ---------------------------------------------------------------------------------------------

  /**
   * Wrap to [0, 1). (MathUtil.inputModulus(x, 0, 1) can return exactly 1.0, which the SPARK rejects
   * as a zero offset.)
   */
  public static double wrapRotations(double rotations) {
    double wrapped = rotations - Math.floor(rotations);
    return wrapped >= 1.0 ? 0.0 : wrapped;
  }

  /** NEO 550 built-in encoder, converted to module rotations (not wrapped). */
  private double getMotorModuleRotations() {
    return m_turningMotorEncoder.getPosition().get(0.0) / ModuleConstants.TURNING_MOTOR_REDUCTION;
  }

  /**
   * Steering angle in the absolute encoder's frame, rotations [0, 1): from the absolute encoder
   * normally, or reconstructed from the motor encoder in fallback.
   */
  private double getTurningEncoderRotations() {
    if (m_health == TurningHealth.MOTOR_ENCODER_FALLBACK) {
      return wrapRotations(getMotorModuleRotations() + m_referenceOffsetRot);
    }
    return getAbsoluteRotations();
  }

  /**
   * Module angle relative to the robot (wheel forward = 0). While COASTING this is an estimate: the
   * wheel casters, so it trails along the direction it's being pushed.
   */
  public Rotation2d getAngle() {
    if (m_health == TurningHealth.COASTING) {
      return m_faultedAngle;
    }
    return new Rotation2d(getTurningEncoderRotations() * 2 * Math.PI - m_chassisAngularOffset);
  }

  /** Steering angle in the absolute encoder's frame: measured, or estimated in fallback. */
  public double getAbsoluteRotationsOrEstimate() {
    return getTurningEncoderRotations();
  }

  public TurningHealth getTurningHealth() {
    return m_health;
  }

  /** True once the absolute encoder has been declared failed (latched until code restarts). */
  public boolean isEncoderFaulted() {
    return m_health != TurningHealth.OK;
  }

  /** Command the steering to an angle in the absolute encoder's frame (rotations). */
  private void setTurningSetpoint(double encoderRotations) {
    if (m_health == TurningHealth.MOTOR_ENCODER_FALLBACK) {
      double error = encoderRotations - getTurningEncoderRotations();
      error -= Math.round(error); // shortest way round
      double motorTarget =
          m_turningMotorEncoder.getPosition().get(0.0)
              + error * ModuleConstants.TURNING_MOTOR_REDUCTION;
      m_turningController.setSetpoint(motorTarget, ControlType.kPosition);
    } else {
      m_turningController.setSetpoint(encoderRotations, ControlType.kPosition);
    }
  }

  public SwerveModuleVelocity getVelocity() {
    double mps =
        m_driveOffline
            ? m_desiredState.velocity
            : m_drivingEncoder.getVelocity().get(0.0) / ModuleConstants.MOTOR_RPM_PER_MPS;
    return new SwerveModuleVelocity(mps, getAngle());
  }

  /** Wheel distance from the drive encoder, or estimated from commands if its SPARK is offline. */
  private double getDriveDistanceMeters() {
    if (m_driveOffline) {
      return m_estimatedDriveM;
    }
    return m_drivingEncoder.getPosition().get(0.0) * ModuleConstants.METERS_PER_MOTOR_ROTATION;
  }

  /** True once the driving SPARK Flex has stopped reporting (latched until code restarts). */
  public boolean isDriveOffline() {
    return m_driveOffline;
  }

  public SwerveModulePosition getPosition() {
    double meters = getDriveDistanceMeters();
    if (m_health == TurningHealth.COASTING) {
      // A castering wheel may trail either way round, so the encoder's sign means nothing. Count
      // how far it rolled and assume it rolled along the commanded direction.
      if (!Double.isNaN(m_lastDriveM)) {
        m_faultedDistanceM += Math.abs(meters - m_lastDriveM);
      }
      m_lastDriveM = meters;
      return new SwerveModulePosition(m_faultedDistanceM, m_faultedAngle);
    }
    return new SwerveModulePosition(meters, getAngle());
  }

  /** Last commanded (optimized) state, for telemetry. */
  public SwerveModuleVelocity getDesiredState() {
    return m_desiredState;
  }

  /** Drive the module to a desired state (robot-relative). */
  public void setDesiredState(SwerveModuleVelocity desiredState) {
    if (m_health == TurningHealth.COASTING) {
      // Don't drive a module whose angle we can't see. Remember where it's being pushed instead.
      if (Math.abs(desiredState.velocity) > 0.05) {
        m_faultedAngle =
            desiredState.velocity >= 0 ? desiredState.angle : desiredState.angle.plus(Rotation2d.PI);
      }
      m_desiredState = new SwerveModuleVelocity(Math.abs(desiredState.velocity), m_faultedAngle);
      return;
    }
    Rotation2d current = getAngle();
    // optimize() and cosineScale() return new objects in 2027; don't mutate the caller's state.
    SwerveModuleVelocity optimized = desiredState.optimize(current).cosineScale(current);

    // Convert from robot-relative module angle to the absolute encoder's frame.
    double encoderRadians = optimized.angle.getRadians() + m_chassisAngularOffset;
    double encoderRotations = wrapRotations(encoderRadians / (2 * Math.PI));
    double motorRpm = optimized.velocity * ModuleConstants.MOTOR_RPM_PER_MPS;

    m_drivingController.setSetpoint(motorRpm, ControlType.kVelocity);
    setTurningSetpoint(encoderRotations);
    m_desiredState = optimized;

    if (m_turningEncoderSim != null) {
      // Ideal sim: the wheel snaps to the setpoint. Track it in the raw (offset-free) frame.
      simTurnTo(encoderRotations + getZeroOffset());
      if (!m_simEncoderBroken) {
        m_turningEncoderSim.setPosition(encoderRotations);
      }
    }
  }

  /** Drive at a velocity while holding a fixed angle, without optimization (used for tuning). */
  public void setRawState(double velocityMps, Rotation2d angle) {
    if (m_health == TurningHealth.COASTING) {
      return;
    }
    double encoderRotations =
        wrapRotations((angle.getRadians() + m_chassisAngularOffset) / (2 * Math.PI));
    m_drivingController.setSetpoint(
        velocityMps * ModuleConstants.MOTOR_RPM_PER_MPS, ControlType.kVelocity);
    setTurningSetpoint(encoderRotations);
    m_desiredState = new SwerveModuleVelocity(velocityMps, angle);
    if (m_turningEncoderSim != null) {
      // Ideal sim: the wheel snaps to the setpoint. Track it in the raw (offset-free) frame.
      simTurnTo(encoderRotations + getZeroOffset());
      if (!m_simEncoderBroken) {
        m_turningEncoderSim.setPosition(encoderRotations);
      }
    }
  }

  /** Open-loop voltage on the drive motor with the turning motor held at an angle (for kS/kV). */
  public void setDriveVoltage(double volts, Rotation2d angle) {
    if (m_health == TurningHealth.COASTING) {
      return;
    }
    double encoderRotations =
        wrapRotations((angle.getRadians() + m_chassisAngularOffset) / (2 * Math.PI));
    m_drivingSpark.setVoltage(volts);
    setTurningSetpoint(encoderRotations);
  }

  public void stop() {
    m_drivingSpark.stopMotor();
    m_turningSpark.stopMotor();
    m_desiredState = new SwerveModuleVelocity(0.0, getAngle());
  }

  /**
   * Brake or coast both motors (not saved to flash; every boot starts in brake). A module with a
   * module that is COASTING stays in coast regardless.
   */
  public void setBrakeMode(boolean brake) {
    m_brakeRequested = brake;
    applyIdleMode(brake && m_health != TurningHealth.COASTING);
  }

  private void applyIdleMode(boolean brake) {
    IdleMode mode = brake ? IdleMode.kBrake : IdleMode.kCoast;
    SparkFlexConfig driving = new SparkFlexConfig();
    driving.idleMode(mode);
    m_drivingSpark.configureAsync(
        driving, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    SparkMaxConfig turning = new SparkMaxConfig();
    turning.idleMode(mode);
    m_turningSpark.configureAsync(
        turning, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  /** True if the motors are currently configured to brake (reads the SPARK's config). */
  public boolean isBrakeMode() {
    return m_drivingSpark.configAccessor.getIdleMode() == IdleMode.kBrake;
  }

  // ---------------------------------------------------------------------------------------------
  // Turning encoder health
  // ---------------------------------------------------------------------------------------------

  /**
   * Watch the steering sensors and degrade gracefully. Call once per loop.
   *
   * <p><b>OK → MOTOR_ENCODER_FALLBACK</b> (absolute encoder failed, SPARK MAX fine):
   *
   * <ul>
   *   <li>no valid absolute-encoder data for 0.1 s while the motor encoder still reports, or
   *   <li>the NEO 550's encoder says the module turned but the absolute encoder saw under a quarter
   *       of that, in two 0.25 s windows in a row (unplugged or broken cable)
   * </ul>
   *
   * <p>The module keeps steering from the motor encoder, lined up using the offset between the two
   * encoders captured while they last clearly agreed. If no such offset has been captured yet (the
   * robot hasn't steered since boot or a rezero), it goes straight to COASTING.
   *
   * <p><b>→ COASTING</b>: the SPARK MAX stops responding, reports a sensor fault (the NEO 550's own
   * sensor may be bad), or reboots while in fallback (its motor count resets, so the line-up is
   * lost). Both motors coast so the wheel casters; odometry uses an estimated angle.
   *
   * <p>Health only gets worse until code restarts, so a flaky connector can't make the module switch
   * back and forth mid-match. A SPARK that reboots while healthy just gets its config re-applied.
   */
  public void updateHealth() {
    updateDriveHealth();
    if (m_health == TurningHealth.COASTING) {
      return;
    }
    handleSparkReboots();
    if (m_health == TurningHealth.COASTING) {
      return;
    }

    var absSignal = m_turningEncoder.getPosition();
    var motorSignal = m_turningMotorEncoder.getPosition();
    boolean absValid = absSignal.isValid() && !m_simTurningOffline;
    boolean motorValid = motorSignal.isValid() && !m_simTurningOffline;
    m_motorInvalidLoops = motorValid ? 0 : m_motorInvalidLoops + 1;
    m_invalidLoops = m_health == TurningHealth.OK && !absValid ? m_invalidLoops + 1 : 0;
    if (m_motorInvalidLoops >= 5) {
      enterCoasting("SPARK MAX not responding (CAN or power?)");
      return;
    }

    var faults = m_turningSpark.getFaults();
    m_sensorFaultLoops = faults.isValid() && faults.get().sensor ? m_sensorFaultLoops + 1 : 0;
    if (m_sensorFaultLoops >= 5) {
      enterCoasting("SPARK MAX reports a sensor fault");
      return;
    }

    if (m_health != TurningHealth.OK) {
      return; // in fallback the absolute encoder is no longer trusted or checked
    }
    if (m_invalidLoops >= 5) {
      enterFallback("no data from the absolute encoder");
      return;
    }
    if (!absValid || !motorValid) {
      return;
    }

    double abs = absSignal.get();
    double motorModuleRot = motorSignal.get() / ModuleConstants.TURNING_MOTOR_REDUCTION;
    if (Double.isNaN(m_windowStartOffsetRot)) {
      m_windowStartOffsetRot = wrapRotations(abs - motorModuleRot);
    }
    if (!Double.isNaN(m_lastAbsRot)) {
      double absDelta = abs - m_lastAbsRot;
      absDelta -= Math.round(absDelta); // wrap to [-0.5, 0.5]
      m_windowAbsTravel += Math.abs(absDelta);
      m_windowMotorTravel += Math.abs(motorModuleRot - m_lastMotorModuleRot);
    }
    m_lastAbsRot = abs;
    m_lastMotorModuleRot = motorModuleRot;

    if (++m_windowLoops >= 12) {
      boolean bad = m_windowMotorTravel > 0.05 && m_windowAbsTravel < 0.25 * m_windowMotorTravel;
      boolean good =
          m_windowMotorTravel > 0.02
              && m_windowAbsTravel > 0.75 * m_windowMotorTravel
              && m_windowAbsTravel < 1.33 * m_windowMotorTravel;
      if (good) {
        // The encoders agreed for this whole window, so the offset from its start is trustworthy
        // (a failure part-way through can't have corrupted it yet).
        m_referenceOffsetRot = m_windowStartOffsetRot;
        m_referenceValid = true;
        m_badWindows = 0;
      } else if (bad) {
        m_badWindows++;
      }
      // Windows with too little motion to judge leave m_badWindows alone.
      if (m_badWindows >= 2) {
        enterFallback(
            String.format(
                "motor turned the module %.0f deg but the encoder saw %.0f deg (cable?)",
                m_windowMotorTravel * 360, m_windowAbsTravel * 360));
      }
      m_windowLoops = 0;
      m_windowMotorTravel = 0;
      m_windowAbsTravel = 0;
      m_windowStartOffsetRot = wrapRotations(abs - motorModuleRot);
    }
  }

  /**
   * Driving SPARK Flex check: no valid encoder data for 0.1 s means it dropped off CAN (or lost
   * power). We can't tell it to coast, so keep commanding it (it obeys if it comes back) but stop
   * trusting its encoder: from then on the wheel's distance is integrated from the commanded speed,
   * which is close as long as the module still steers along its direction of travel. Vision and
   * QuestNav correct the rest. Latched until code restarts.
   */
  private void updateDriveHealth() {
    double now = Timer.getTimestamp();
    double dt = Double.isNaN(m_lastHealthTime) ? 0 : Math.clamp(now - m_lastHealthTime, 0, 0.1);
    m_lastHealthTime = now;

    if (m_driveOffline) {
      m_estimatedDriveM += m_desiredState.velocity * dt;
      return;
    }
    var position = m_drivingEncoder.getPosition();
    if (position.isValid() && !m_simDriveOffline) {
      m_driveInvalidLoops = 0;
      m_lastGoodDriveM = position.get() * ModuleConstants.METERS_PER_MOTOR_ROTATION;
      return;
    }
    if (++m_driveInvalidLoops >= 5) {
      m_driveOffline = true;
      m_estimatedDriveM = m_lastGoodDriveM;
      String text =
          "Swerve "
              + m_name
              + " driving SPARK Flex not responding (CAN or power?). Wheel distance is now"
              + " estimated. (Latched until code restarts.)";
      m_driveAlert.setText(text);
      m_driveAlert.set(true);
      DriverStationErrors.reportError(text, false);
    }
  }

  /**
   * A SPARK that reboots mid-match (brownout, loose power) comes back with the boot config saved in
   * its flash, but loses runtime changes (tuned gains, coast) and resets its motor encoder count to
   * 0. Re-apply the current config; if the turning SPARK rebooted while we were steering from its
   * motor encoder, the line-up is gone, so coast.
   */
  private void handleSparkReboots() {
    if (hasRebooted(m_drivingSpark)) {
      DriverStationErrors.reportWarning(
          "Swerve " + m_name + " driving SPARK Flex rebooted; re-applied config", false);
      m_drivingSpark.configureAsync(
          drivingConfig(m_gains), ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
      applyIdleMode(m_brakeRequested);
    }
    if (hasRebooted(m_turningSpark)) {
      m_turningSpark.configureAsync(
          turningConfig(m_gains), ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
      m_referenceValid = false;
      m_windowStartOffsetRot = Double.NaN;
      m_lastAbsRot = Double.NaN;
      if (m_health == TurningHealth.MOTOR_ENCODER_FALLBACK) {
        enterCoasting("SPARK MAX rebooted while steering from the motor encoder");
      } else {
        applyIdleMode(m_brakeRequested);
        DriverStationErrors.reportWarning(
            "Swerve " + m_name + " turning SPARK MAX rebooted; re-applied config", false);
      }
    }
  }

  private static boolean hasRebooted(com.revrobotics.spark.SparkBase spark) {
    var sticky = spark.getStickyWarnings();
    if (sticky.isValid() && sticky.get().hasReset) {
      spark.clearFaults();
      return true;
    }
    return false;
  }

  private void enterFallback(String reason) {
    if (!m_referenceValid) {
      enterCoasting(reason + "; no motor-encoder line-up captured yet");
      return;
    }
    m_health = TurningHealth.MOTOR_ENCODER_FALLBACK;
    m_turningSpark.configureAsync(
        fallbackTurningConfig(m_gains),
        ResetMode.kNoResetSafeParameters,
        PersistMode.kNoPersistParameters);
    report(
        "Swerve "
            + m_name
            + " absolute encoder failed: "
            + reason
            + ". Steering from the NEO 550 encoder; fix the cable after the match.");
  }

  private void enterCoasting(String reason) {
    m_health = TurningHealth.COASTING;
    // Direction of travel (an optimized state can point backwards with a negative speed).
    m_faultedAngle =
        m_desiredState.velocity >= 0
            ? m_desiredState.angle
            : m_desiredState.angle.plus(Rotation2d.PI);
    m_faultedDistanceM = 0;
    m_lastDriveM = Double.NaN;
    m_drivingSpark.stopMotor();
    m_turningSpark.stopMotor();
    applyIdleMode(false);
    report("Swerve " + m_name + " cannot steer: " + reason + ". Module is coasting.");
  }

  private void report(String text) {
    m_faultAlert.setText(text + " (Latched until code restarts.)");
    m_faultAlert.set(true);
    DriverStationErrors.reportError(text, false);
  }

  public void resetDriveEncoder() {
    m_drivingEncoder.setPosition(0);
    m_simDrivePositionRot = 0;
  }

  public String getName() {
    return m_name;
  }

  public double getDriveCurrentAmps() {
    return m_drivingSpark.getOutputCurrent().get(0.0);
  }

  public double getDriveAppliedVolts() {
    return m_drivingSpark.getAppliedOutput().get(0.0) * m_drivingSpark.getBusVoltage().get(0.0);
  }

  /** Ideal simulation: the drive wheel instantly reaches its commanded speed. */
  public void simulationPeriodic(double dtSeconds) {
    if (m_drivingEncoderSim == null) {
      return;
    }
    double rpm = m_desiredState.velocity * ModuleConstants.MOTOR_RPM_PER_MPS;
    m_simDrivePositionRot += rpm / 60.0 * dtSeconds;
    m_drivingEncoderSim.setVelocity(rpm);
    m_drivingEncoderSim.setPosition(m_simDrivePositionRot);
    // The real SPARK subtracts its stored zero offset from the raw angle; the sim does not, so we do.
    if (m_simEncoderBroken) {
      m_turningEncoderSim.setPosition(m_simFrozenAbsRot);
    } else {
      m_turningEncoderSim.setPosition(wrapRotations(m_simRawTurnRot - getZeroOffset()));
    }
  }

  /** Simulation only: the real steering angle, in the absolute encoder's frame. */
  public double simTrueEncoderRotations() {
    return wrapRotations(m_simRawTurnRot - getZeroOffset());
  }

  /** Simulation only: make the turning SPARK MAX report that it rebooted. */
  public void simRebootTurningSpark() {
    new com.revrobotics.sim.SparkSimFaultManager(m_turningSpark)
        .setStickyWarnings(new com.revrobotics.spark.SparkBase.Warnings(0x40));
  }

  /** Simulation only: this module's CAN bus fails, so both of its SPARKs stop reporting. */
  public void simCanBusDown() {
    m_simDriveOffline = true;
    m_simTurningOffline = true;
  }

  /** Simulation only: unplug the turning encoder. Its reading freezes; the motor keeps turning. */
  public void simBreakEncoder() {
    m_simFrozenAbsRot = getAbsoluteRotations();
    m_simEncoderBroken = true;
  }

  /** Sim: move the wheel (raw frame) and spin the NEO 550's built-in encoder to match. */
  private void simTurnTo(double newRawRot) {
    double delta = newRawRot - m_simRawTurnRot;
    delta -= Math.round(delta);
    m_simTurnMotorRot += delta * ModuleConstants.TURNING_MOTOR_REDUCTION;
    m_turningMotorEncoderSim.setPosition(m_simTurnMotorRot);
    m_simRawTurnRot = wrapRotations(newRawRot);
  }

  /** Simulation only: physically turn the wheel so the raw (offset-free) encoder reads this. */
  public void simSetRawTurnRotations(double rawRotations) {
    simTurnTo(rawRotations); // turning the module by hand also turns the motor
  }
}
