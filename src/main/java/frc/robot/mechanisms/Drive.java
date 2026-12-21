package frc.robot.mechanisms;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.gyro.Gyro;
import frc.robot.gyro.SimGyro;
import frc.robot.gyro.SystemCoreGyro;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.Timer;

/**
 * The swerve drivetrain as a Commands v3 {@link Mechanism}. Only one command may drive it at a
 * time; scheduling a new drive command interrupts the old one.
 *
 * <p>{@link #periodic()} must be called every loop (Robot.robotPeriodic does this) to update
 * odometry before the scheduler runs.
 */
public class Drive implements Mechanism {
  private final MAXSwerveModule[] m_modules = new MAXSwerveModule[4];
  private final Gyro m_gyro;
  private final SwerveDriveKinematics m_kinematics = DriveConstants.KINEMATICS;
  private final SwerveDrivePoseEstimator m_poseEstimator;
  private final List<Consumer<Pose2d>> m_poseResetListeners = new ArrayList<>();
  private SwerveGains m_gains = SwerveGains.defaults();
  private boolean m_poseSeeded = false;

  // Telemetry (view in AdvantageScope / Elastic under /Drive).
  private final StructPublisher<Pose2d> m_posePub;
  private final StructPublisher<Pose2d> m_odometryOnlyPosePub;
  private final StructArrayPublisher<SwerveModuleVelocity> m_measuredStatesPub;
  private final StructArrayPublisher<SwerveModuleVelocity> m_desiredStatesPub;
  private final StructPublisher<ChassisVelocities> m_robotVelocityPub;
  private final DoublePublisher m_gyroYawPub;

  // Simulation
  private ChassisVelocities m_lastCommandedRobotRelative = new ChassisVelocities();
  private Pose2d m_odometryOnlyPose = Pose2d.ZERO;
  private SwerveModulePosition[] m_lastPositions;

  public Drive() {
    for (int i = 0; i < 4; i++) {
      m_modules[i] =
          new MAXSwerveModule(
              DriveConstants.MODULE_NAMES[i],
              DriveConstants.MODULE_CAN_BUSES[i],
              DriveConstants.DRIVING_CAN_IDS[i],
              DriveConstants.TURNING_CAN_IDS[i],
              DriveConstants.CHASSIS_ANGULAR_OFFSETS_RAD[i]);
    }

    // ---- Swap IMUs here. ----
    m_gyro =
        RobotBase.isSimulation()
            ? new SimGyro()
            : new SystemCoreGyro(DriveConstants.IMU_MOUNT);

    m_lastPositions = getModulePositions();
    m_poseEstimator =
        new SwerveDrivePoseEstimator(
            m_kinematics, m_gyro.getYaw(), m_lastPositions, Pose2d.ZERO);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("Drive");
    m_posePub = table.getStructTopic("Pose", Pose2d.struct).publish();
    m_odometryOnlyPosePub = table.getStructTopic("OdometryOnlyPose", Pose2d.struct).publish();
    m_measuredStatesPub =
        table.getStructArrayTopic("MeasuredStates", SwerveModuleVelocity.struct).publish();
    m_desiredStatesPub =
        table.getStructArrayTopic("DesiredStates", SwerveModuleVelocity.struct).publish();
    m_robotVelocityPub =
        table.getStructTopic("RobotRelativeVelocity", ChassisVelocities.struct).publish();
    m_gyroYawPub = table.getDoubleTopic("GyroYawDeg").publish();
  }

  // ---------------------------------------------------------------------------------------------
  // Periodic
  // ---------------------------------------------------------------------------------------------

  /** Update odometry and telemetry. Call once per loop, before the scheduler runs. */
  public void periodic() {
    m_gyro.update();
    for (MAXSwerveModule module : m_modules) {
      module.updateHealth();
    }
    SwerveModulePosition[] positions = getModulePositions();
    m_poseEstimator.update(m_gyro.getYaw(), positions);

    // Pure wheel+gyro odometry, published only for comparison against the fused estimate.
    var twist = m_kinematics.toTwist2d(m_lastPositions, positions);
    m_odometryOnlyPose = m_odometryOnlyPose.plus(twist.exp());
    m_lastPositions = positions;

    m_posePub.set(getPose());
    m_odometryOnlyPosePub.set(m_odometryOnlyPose);
    m_measuredStatesPub.set(getModuleVelocities());
    SwerveModuleVelocity[] desired = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      desired[i] = m_modules[i].getDesiredState();
    }
    m_desiredStatesPub.set(desired);
    m_robotVelocityPub.set(getRobotRelativeVelocity());
    m_gyroYawPub.set(m_gyro.getYaw().getDegrees());
  }

  /** Simulation physics (ideal modules). Call from Robot.simulationPeriodic. */
  public void simulationPeriodic(double dtSeconds) {
    for (MAXSwerveModule module : m_modules) {
      module.simulationPeriodic(dtSeconds);
    }
    if (m_gyro instanceof SimGyro simGyro) {
      simGyro.integrate(m_lastCommandedRobotRelative.omega, dtSeconds);
    }
  }

  // ---------------------------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------------------------

  public Pose2d getPose() {
    return m_poseEstimator.getEstimatedPosition();
  }

  /**
   * Reset the estimated pose. Anything registered with {@link #onPoseReset} (e.g. QuestNav) is told
   * as well so all localization sources agree.
   */
  public void resetPose(Pose2d pose) {
    m_poseEstimator.resetPosition(m_gyro.getYaw(), getModulePositions(), pose);
    m_odometryOnlyPose = pose;
    m_poseSeeded = true;
    for (Consumer<Pose2d> listener : m_poseResetListeners) {
      listener.accept(pose);
    }
  }

  /**
   * True once something (auto start, a multi-tag vision fix, the driver) has told the robot where it
   * is on the field. Before that the pose is just "wherever we booted".
   */
  public boolean isPoseSeeded() {
    return m_poseSeeded;
  }

  /** Register a callback that runs whenever {@link #resetPose} is called. */
  public void onPoseReset(Consumer<Pose2d> listener) {
    m_poseResetListeners.add(listener);
  }

  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    m_poseEstimator.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  public Rotation2d getGyroYaw() {
    return m_gyro.getYaw();
  }

  public double getYawRateRadPerSec() {
    return m_gyro.getYawRateRadPerSec();
  }

  public SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = m_modules[i].getPosition();
    }
    return positions;
  }

  public SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      states[i] = m_modules[i].getVelocity();
    }
    return states;
  }

  /** Measured chassis velocity, robot-relative (m/s, rad/s). */
  public ChassisVelocities getRobotRelativeVelocity() {
    return m_kinematics.toChassisVelocities(getModuleVelocities());
  }

  /** Gains currently applied to the modules. */
  public SwerveGains getGains() {
    return m_gains;
  }

  /** Apply new gains to every module (RAM only; code defaults are re-applied at boot). */
  public void applyGains(SwerveGains gains) {
    m_gains = gains;
    for (MAXSwerveModule module : m_modules) {
      module.applyGains(gains);
    }
  }

  public MAXSwerveModule[] getModules() {
    return m_modules;
  }

  /** Brake (default) or coast all drive and turning motors. Not saved; every boot is brake. */
  public void setBrakeMode(boolean brake) {
    for (MAXSwerveModule module : m_modules) {
      module.setBrakeMode(brake);
    }
  }

  /** True if we're on the red alliance (used to flip field-relative driving and paths). */
  public static boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  /** The rotation that points "away from the driver" for the current alliance. */
  public static Rotation2d allianceForward() {
    return isRedAlliance() ? Rotation2d.PI : Rotation2d.ZERO;
  }

  // ---------------------------------------------------------------------------------------------
  // Low-level outputs (call these only from a command that requires this mechanism)
  // ---------------------------------------------------------------------------------------------

  /** Drive with a robot-relative chassis velocity. */
  public void runRobotRelative(ChassisVelocities velocity) {
    ChassisVelocities discrete = velocity.discretize(0.02);
    // Note: in 2027 desaturateWheelVelocities returns a NEW array (it no longer mutates in place).
    SwerveModuleVelocity[] states =
        SwerveDriveKinematics.desaturateWheelVelocities(
            m_kinematics.toSwerveModuleVelocities(discrete), DriveConstants.MAX_SPEED_MPS);
    for (int i = 0; i < 4; i++) {
      m_modules[i].setDesiredState(states[i]);
    }
    m_lastCommandedRobotRelative = velocity;
  }

  /** Drive with a field-relative chassis velocity (blue-alliance origin, WPILib convention). */
  public void runFieldRelative(ChassisVelocities fieldVelocity) {
    runRobotRelative(fieldVelocity.toRobotRelative(getPose().getRotation()));
  }

  public void stopModules() {
    for (MAXSwerveModule module : m_modules) {
      module.stop();
    }
    m_lastCommandedRobotRelative = new ChassisVelocities();
  }

  /** Point the wheels in an X so the robot is hard to push. */
  public void lockWheels() {
    Rotation2d[] angles = {
      Rotation2d.fromDegrees(45),
      Rotation2d.fromDegrees(-45),
      Rotation2d.fromDegrees(-45),
      Rotation2d.fromDegrees(45)
    };
    for (int i = 0; i < 4; i++) {
      m_modules[i].setDesiredState(new SwerveModuleVelocity(0, angles[i]));
    }
    m_lastCommandedRobotRelative = new ChassisVelocities();
  }

  // ---------------------------------------------------------------------------------------------
  // Commands
  // ---------------------------------------------------------------------------------------------

  /** Default/idle behavior: stop the modules and hold. Lowest priority so anything can take over. */
  @Override
  public Command idle() {
    return run(coroutine -> {
          stopModules();
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive.Idle");
  }

  /**
   * Field-relative joystick driving from the driver's perspective (alliance-aware). Left stick
   * translates, right stick X rotates. Never ends on its own.
   */
  public Command joystickDrive(CommandGamepad controller) {
    return joystickDrive(
        () -> -controller.getLeftY(), () -> -controller.getLeftX(), () -> -controller.getRightX());
  }

  public Command joystickDrive(
      Supplier<Double> xSupplier, Supplier<Double> ySupplier, Supplier<Double> omegaSupplier) {
    return run(coroutine -> {
          // Start the limiter from how fast we're actually moving, so taking over from another
          // command (or from auto) doesn't cause a jump.
          Rotation2d startAngle = getPose().getRotation().minus(allianceForward());
          ChassisVelocities measured = getRobotRelativeVelocity().toFieldRelative(startAngle);
          Translation2d lastVelocity = new Translation2d(measured.vx, measured.vy);
          double lastTime = Timer.getTimestamp();

          while (true) {
            double now = Timer.getTimestamp();
            double dt = Math.clamp(now - lastTime, 0.0, 0.1);
            lastTime = now;

            double x = shapeAxis(xSupplier.get());
            double y = shapeAxis(ySupplier.get());
            double omega = shapeAxis(omegaSupplier.get());
            Translation2d requested =
                new Translation2d(x, y).times(DriveConstants.MAX_SPEED_MPS);
            lastVelocity =
                limitAcceleration(
                    lastVelocity,
                    requested,
                    DriveConstants.TELEOP_MAX_ACCEL_MPS2 * dt,
                    DriveConstants.TELEOP_MAX_DECEL_MPS2 * dt);

            ChassisVelocities driverRelative =
                new ChassisVelocities(
                    lastVelocity.getX(),
                    lastVelocity.getY(),
                    omega * DriveConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
            // Field-relative from the driver's perspective: on red, "forward" is -X.
            Rotation2d robotAngleFromDriver = getPose().getRotation().minus(allianceForward());
            runRobotRelative(driverRelative.toRobotRelative(robotAngleFromDriver));
            coroutine.yield();
          }
        })
        .named("Drive.Joystick");
  }

  /**
   * Move {@code last} toward {@code requested}, changing it by at most {@code maxAccelStep} m/s
   * (speeding up or turning) and {@code maxDecelStep} m/s (slowing down) this loop. Slowing down
   * is the part of the change that points against the current direction of travel.
   */
  static Translation2d limitAcceleration(
      Translation2d last, Translation2d requested, double maxAccelStep, double maxDecelStep) {
    Translation2d change = requested.minus(last);
    double speed = last.getNorm();
    Translation2d braking = Translation2d.ZERO;
    if (speed > 1e-6) {
      Translation2d direction = last.div(speed);
      double along = change.getX() * direction.getX() + change.getY() * direction.getY();
      if (along < 0) {
        // Never brake past a stop in one step; reversing direction counts as accelerating.
        braking = direction.times(-Math.min(-along, speed));
      }
    }
    Translation2d rest = change.minus(braking);
    return last.plus(clampNorm(braking, maxDecelStep)).plus(clampNorm(rest, maxAccelStep));
  }

  private static Translation2d clampNorm(Translation2d v, double max) {
    double norm = v.getNorm();
    return norm > max ? v.times(max / norm) : v;
  }

  /** Robot-relative velocity supplier, for things like vision alignment. Never ends. */
  public Command driveRobotRelative(Supplier<ChassisVelocities> velocity) {
    return runRepeatedly(() -> runRobotRelative(velocity.get())).named("Drive.RobotRelative");
  }

  /** Hold the wheels in an X while running. */
  public Command lockWheelsCommand() {
    return runRepeatedly(this::lockWheels).named("Drive.LockWheels");
  }

  /**
   * Re-zero the heading so the robot's current front is "away from the driver." Does not require
   * the drive, so the driver keeps control.
   */
  public Command resetHeadingCommand() {
    return Command.noRequirements(
            coroutine -> {
              Pose2d pose = getPose();
              resetPose(new Pose2d(pose.getTranslation(), allianceForward()));
            })
        .named("Drive.ResetHeading");
  }

  private static double shapeAxis(double value) {
    double deadbanded = MathUtil.applyDeadband(value, OIConstants.DRIVE_DEADBAND);
    // Square for finer low-speed control while keeping the sign.
    return MathUtil.copyDirectionPow(deadbanded, 2);
  }
}
