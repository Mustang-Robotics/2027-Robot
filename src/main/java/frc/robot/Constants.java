package frc.robot;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.util.Units;

/**
 * Robot-wide constants. Everything you are likely to change for a new robot lives here.
 *
 * <p>Units: meters, seconds, radians unless the name says otherwise.
 */
public final class Constants {
  private Constants() {}

  /** Driver station / controller setup. */
  public static final class OIConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final double DRIVE_DEADBAND = 0.05; // 2026 robot value
  }

  /** Chassis-level drive constants. */
  public static final class DriveConstants {
    /**
     * SystemCore CAN bus for each module (FL, FR, BL, BR); both of a module's SPARKs go on its bus.
     * Split diagonally: if one bus fails you lose two opposite corners, and the remaining diagonal
     * pair can still translate and rotate. (Losing a whole side drives much worse.) S0..S4 are the
     * SystemCore's own buses; D0..D19 are MotionCore buses.
     */
    public static final CANPort[] MODULE_CAN_BUSES = {
      CANPort.CAN_S0, // FL
      CANPort.CAN_S1, // FR
      CANPort.CAN_S1, // BL
      CANPort.CAN_S0 // BR
    };

    // Max speeds the driver is allowed to command (not necessarily the module free speed).
    public static final double MAX_SPEED_MPS = 4.8;
    public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = 2 * Math.PI;

    /**
     * Teleop acceleration limit (m/s^2) on the translation stick. Carpet traction tops out around
     * 1.1 g, about 10 m/s^2, so a limit near that only removes wheel spin and doesn't feel slow.
     * Lower it if the robot tips or browns out. Use Double.POSITIVE_INFINITY to turn it off.
     */
    public static final double TELEOP_MAX_ACCEL_MPS2 = 8.0;

    /**
     * Teleop braking limit (m/s^2), applied when the stick asks to slow down. Unlimited by default
     * so the robot stops as soon as the driver lets go. Set a number if hard stops tip the robot.
     */
    public static final double TELEOP_MAX_DECEL_MPS2 = Double.POSITIVE_INFINITY;

    // Distance between centers of left and right / front and back wheels.
    // 2026 robot: 23.5 in both ways. (Your 2026 path settings file said 25.5 in; measure!)
    public static final double TRACK_WIDTH_M = Units.inchesToMeters(23.5);
    public static final double WHEEL_BASE_M = Units.inchesToMeters(23.5);

    // Module order everywhere in this project: FL, FR, BL, BR.
    public static final Translation2d[] MODULE_LOCATIONS = {
      new Translation2d(WHEEL_BASE_M / 2, TRACK_WIDTH_M / 2),
      new Translation2d(WHEEL_BASE_M / 2, -TRACK_WIDTH_M / 2),
      new Translation2d(-WHEEL_BASE_M / 2, TRACK_WIDTH_M / 2),
      new Translation2d(-WHEEL_BASE_M / 2, -TRACK_WIDTH_M / 2)
    };
    public static final SwerveDriveKinematics KINEMATICS =
        new SwerveDriveKinematics(MODULE_LOCATIONS);

    public static final String[] MODULE_NAMES = {"FL", "FR", "BL", "BR"};

    // CAN IDs (FL, FR, BL, BR). Driving = SPARK Flex + NEO Vortex, Turning = SPARK MAX + NEO 550.
    // Values from the 2026 robot.
    public static final int[] DRIVING_CAN_IDS = {11, 12, 10, 13};
    public static final int[] TURNING_CAN_IDS = {21, 22, 20, 23};

    /**
     * Angle (radians) the absolute encoder reads when that module's wheel points straight forward.
     *
     * <p>These are REV's values for zeroing with the MAXSwerve alignment jig: with the jig on, every
     * module's encoder is zeroed, and the wheels then point these angles away from robot-forward
     * once installed. The "Pit: Rezero Swerve" op mode uses the same convention, so modules zeroed
     * by it and modules zeroed in REV Hardware Client are interchangeable.
     */
    public static final double[] CHASSIS_ANGULAR_OFFSETS_RAD = {
      -Math.PI / 2, 0, Math.PI, Math.PI / 2
    };


    /** Which way the SystemCore is mounted. FLAT = label up. */
    public static final OnboardIMU.MountOrientation IMU_MOUNT = OnboardIMU.MountOrientation.FLAT;
  }

  /**
   * MAXSwerve module constants.
   *
   * <p>REVLib 2027 removed encoder conversion factors, so the SPARKs always report motor rotations /
   * RPM (driving) and absolute-encoder rotations in [0, 1) (turning). The conversions below are done
   * in code instead.
   */
  public static final class ModuleConstants {
    /**
     * MAXSwerve pinion tooth count: 12, 13, or 14 (High: 14T is most common for Vortex). The spur is
     * 22T and the bevel pair is 45:15.
     */
    public static final int DRIVING_PINION_TEETH = 12; // 2026 robot

    public static final double DRIVING_REDUCTION = (45.0 * 22) / (DRIVING_PINION_TEETH * 15);
    public static final double WHEEL_DIAMETER_M = 0.0762;
    public static final double WHEEL_CIRCUMFERENCE_M = WHEEL_DIAMETER_M * Math.PI;

    public static final double VORTEX_FREE_SPEED_RPM = 6784;
    public static final double WHEEL_FREE_SPEED_MPS =
        VORTEX_FREE_SPEED_RPM / 60.0 / DRIVING_REDUCTION * WHEEL_CIRCUMFERENCE_M;

    /** Motor RPM per wheel meter-per-second. */
    public static final double MOTOR_RPM_PER_MPS = DRIVING_REDUCTION * 60.0 / WHEEL_CIRCUMFERENCE_M;

    /** Wheel meters per motor rotation. */
    public static final double METERS_PER_MOTOR_ROTATION =
        WHEEL_CIRCUMFERENCE_M / DRIVING_REDUCTION;

    /** The MAXSwerve turning output spins opposite the through-bore encoder. */
    public static final boolean TURNING_ENCODER_INVERTED = true;

    /**
     * Which REV Through Bore Encoder the modules use: false = original (V1, what we have), true = V2.
     * Sets the encoder's pulse-width timing, so it must match the hardware or angles read wrong. If
     * you change it, re-zero the modules afterward.
     */
    public static final boolean THROUGH_BORE_ENCODER_V2 = false;

    /** MAXSwerve steering reduction (NEO 550 rotations per module rotation): 9424:203. */
    public static final double TURNING_MOTOR_REDUCTION = 9424.0 / 203.0;

    public static final int DRIVING_CURRENT_LIMIT_A = 50; // 2026 robot
    public static final int TURNING_CURRENT_LIMIT_A = 20;
    /** Voltage the drive feedforward kV is computed for (free speed at 12 V). */
    public static final double NOMINAL_VOLTAGE = 12.0;

    /**
     * Default gains, in "human" units. The tuning op mode edits these live; MAXSwerveModule
     * converts them to SPARK native units. Copy tuned values back here when you are happy.
     */
    public static final class DefaultGains {
      // Driving velocity loop. P is (duty cycle) per (m/s of error). kS in volts, kV in V/(m/s).
      public static final double DRIVE_P = 0.04;
      public static final double DRIVE_I = 0.0;
      public static final double DRIVE_D = 0.0;
      public static final double DRIVE_KS = 0.0;
      public static final double DRIVE_KV = NOMINAL_VOLTAGE / WHEEL_FREE_SPEED_MPS;
      public static final double DRIVE_KA = 0.0;

      // Turning position loop. P is (duty cycle) per (radian of error).
      public static final double TURN_P = 1.0;
      public static final double TURN_I = 0.0;
      public static final double TURN_D = 0.0;
    }
  }

  /**
   * Elevator + arm (end effector placed by inverse kinematics). Everything marked TODO must be
   * measured or tuned on the robot.
   *
   * <p>Coordinates: x = forward from robot center, y = up from the floor (meters). Arm angle is
   * from horizontal, positive = up (radians).
   */
  public static final class ElevatorArmConstants {
    // ---- CAN (own bus, so a broken wire here can't take down the drivetrain) ----
    // TODO: set to how it's wired. CAN IDs only need to be unique within a bus.
    public static final CANPort CAN_BUS = CANPort.CAN_S2;
    public static final int ELEVATOR_CAN_ID = 30;
    public static final int ARM_CAN_ID = 31;

    // ---- Motors (NEOs on SPARK MAXes) ----
    public static final boolean ELEVATOR_MOTOR_INVERTED = false; // TODO: positive must go up
    public static final boolean ARM_MOTOR_INVERTED = false; // TODO: positive must go up
    /** Arm absolute encoder: must read increasing as the arm goes up. */
    public static final boolean ARM_ENCODER_INVERTED = false; // TODO
    /** true = REV Through Bore Encoder V2, false = original Through Bore (V1). */
    public static final boolean ARM_THROUGH_BORE_ENCODER_V2 = false;
    public static final int ELEVATOR_CURRENT_LIMIT_A = 40;
    public static final int ARM_CURRENT_LIMIT_A = 40;

    // ---- Elevator gearing (REVLib 2027 has no conversion factors, so the code converts) ----
    // TODO: measure. Example: 5:1 gearbox driving a 22-tooth #25 chain sprocket (0.25 in pitch).
    public static final double ELEVATOR_GEAR_REDUCTION = 5.0;
    public static final double ELEVATOR_SPROCKET_CIRCUMFERENCE_M = Units.inchesToMeters(22 * 0.25);
    /** Carriage travel per sprocket travel: 1 for a single stage or cascade carriage, etc. */
    public static final double ELEVATOR_RIGGING_MULTIPLIER = 1.0;
    public static final double ELEVATOR_METERS_PER_MOTOR_ROTATION =
        ELEVATOR_SPROCKET_CIRCUMFERENCE_M * ELEVATOR_RIGGING_MULTIPLIER / ELEVATOR_GEAR_REDUCTION;

    // ---- Homing (2026 robot's method: drive down gently on a low current limit until it stalls) ----
    public static final double ELEVATOR_HOMING_VOLTS = -1.8; // about the 2026 robot's -0.15 duty
    public static final int ELEVATOR_HOMING_CURRENT_LIMIT_A = 10;
    /** Below this speed (m/s) the elevator counts as stopped on the bottom. */
    public static final double ELEVATOR_HOMING_STALL_MPS = 0.01;
    /** How long it must stay stopped before zeroing. */
    public static final double ELEVATOR_HOMING_STALL_SEC = 0.25;
    /** Give up (and keep the old zero) if it hasn't stalled by then. */
    public static final double ELEVATOR_HOMING_TIMEOUT_SEC = 5.0;

    // ---- Geometry (TODO: measure) ----
    public static final double ARM_LENGTH_M = 0.60; // pivot to end effector
    public static final double PIVOT_X0_M = 0.10; // pivot x when the elevator is at 0
    public static final double PIVOT_Y0_M = 0.35; // pivot y when the elevator is at 0

    // ---- Joint limits ----
    public static final double ELEVATOR_MIN_M = 0.0;
    public static final double ELEVATOR_MAX_M = 1.20;
    public static final double ARM_MIN_RAD = Math.toRadians(-60);
    public static final double ARM_MAX_RAD = Math.toRadians(100);

    // Collision rule: while the elevator is below this height, the arm may not go below this angle
    // (e.g. it would hit the bumpers or frame).
    public static final double ELEVATOR_SAFE_HEIGHT_M = 0.25;
    public static final double ARM_SAFE_MIN_RAD = Math.toRadians(-10);

    // ---- Motion profile limits (the faster joint is slowed so both finish together) ----
    public static final double ELEVATOR_MAX_VELOCITY_MPS = 1.5;
    public static final double ELEVATOR_MAX_ACCEL_MPS2 = 4.0;
    public static final double ARM_MAX_VELOCITY_ROT_PER_S = 0.75;
    public static final double ARM_MAX_ACCEL_ROT_PER_S2 = 2.0;

    // ---- Feedforward (TODO: tune). Run on the robot code and sent to the SPARK in volts. ----
    // Elevator: kS V, kG V, kV V/(m/s), kA V/(m/s^2).
    public static final double ELEVATOR_KS = 0.05;
    public static final double ELEVATOR_KG = 0.35;
    public static final double ELEVATOR_KV = 3.0;
    public static final double ELEVATOR_KA = 0.05;
    // Arm: kS V, kG V (holding horizontal), kV V/(rad/s), kA V/(rad/s^2).
    public static final double ARM_KS = 0.05;
    public static final double ARM_KG = 0.20;
    public static final double ARM_KV = 0.126 / (2 * Math.PI);
    public static final double ARM_KA = 0.0;

    // ---- PID on the SPARKs (TODO: tune). Output is duty cycle (-1..1). ----
    /** Duty cycle per meter of elevator error. */
    public static final double ELEVATOR_P = 2.0;
    public static final double ELEVATOR_D = 0.0;
    /** Duty cycle per radian of arm error. */
    public static final double ARM_P = 1.0;
    public static final double ARM_D = 0.0;
  }

  /** BLine path following constants. */
  public static final class AutoConstants {

    // BLine controllers (translation & cross-track: meters -> m/s, rotation: radians -> rad/s).
    public static final double BLINE_TRANSLATION_P = 5.0;
    public static final double BLINE_ROTATION_P = 3.0;
    public static final double BLINE_CROSS_TRACK_P = 2.0;
  }

  /** PhotonVision cameras + QuestNav. */
  public static final class VisionConstants {
    /** A camera running on a PhotonVision coprocessor. Name must match the PhotonVision UI. */
    public record CameraConfig(String name, Transform3d robotToCamera) {}

    // 2026 robot cameras. Names must match the PhotonVision UI.
    public static final CameraConfig[] CAMERAS = {
      new CameraConfig(
          "Front",
          new Transform3d(
              new Translation3d(0.301, -0.144, 0.364), new Rotation3d(0, 0.262, -0.262))),
      new CameraConfig(
          "Back",
          new Transform3d(
              new Translation3d(0.301, 0.144, 0.364), new Rotation3d(0, 0.262, 0.262))),
    };

    // Std devs from the 2026 robot, scaled by (1 + avgDistance^2 / 30).
    public static final double SINGLE_TAG_XY_STD_DEV = 0.1;
    public static final double SINGLE_TAG_THETA_STD_DEV = 0.2;
    public static final double MULTI_TAG_XY_STD_DEV = 0.05;
    public static final double MULTI_TAG_THETA_STD_DEV = 0.1;
    public static final double DISTANCE_SCALE_M2 = 30.0;
    public static final double MAX_SINGLE_TAG_AMBIGUITY = 0.2;
    /** Single-tag estimates farther than this are ignored (2026: 4 m). */
    public static final double MAX_SINGLE_TAG_DISTANCE_M = 4.0;
    /** Single-tag estimates farther than this from the current pose are ignored (2026: 1 m). */
    public static final double MAX_SINGLE_TAG_JUMP_M = 1.0;

    /** Where the Quest headset sits relative to robot center (QuestNav docs call this robotToQuest). */
    public static final Transform3d ROBOT_TO_QUEST =
        new Transform3d(new Translation3d(0.076, 0.398, 0.621), new Rotation3d(0, 0, Math.PI / 2));

    // QuestNav is very precise frame-to-frame; trust it heavily (per QuestNav docs).
    public static final double QUEST_XY_STD_DEV = 0.02;
    public static final double QUEST_THETA_STD_DEV = 0.0872665; // 5 deg, 2026 robot

    /**
     * Re-seed QuestNav from PhotonVision (2026 robot behavior): the first good multi-tag pose seeds
     * the robot pose, and later multi-tag poses that disagree with QuestNav by more than their own
     * std dev re-seed the Quest. Only multi-tag poses with xy std dev below this are trusted.
     */
    public static final boolean AUTO_SEED_QUEST_FROM_VISION = true;

    public static final double QUEST_RESEED_MAX_STD_DEV = 0.15;
    public static final double QUEST_RESEED_COOLDOWN_S = 0.5;

    /** Use QuestNav measurements in the pose estimator. */
    public static final boolean USE_QUESTNAV = true;
    /** Use PhotonVision measurements in the pose estimator. */
    public static final boolean USE_PHOTONVISION = true;
  }
}
