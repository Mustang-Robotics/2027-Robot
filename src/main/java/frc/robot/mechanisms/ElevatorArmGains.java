package frc.robot.mechanisms;

import static frc.robot.Constants.ElevatorArmConstants.*;

/**
 * Elevator/arm gains and motion limits in human units, so the Tune op mode can change them live.
 * Units match {@code Constants.ElevatorArmConstants}, so tuned values can be pasted straight in.
 *
 * <ul>
 *   <li>Elevator: P/D are duty cycle per meter; kS, kG volts; kV V/(m/s); kA V/(m/s²); limits m/s
 *       and m/s².
 *   <li>Arm: P/D are duty cycle per radian; kS, kG volts; kV V/(rad/s); kA V/(rad/s²); limits rot/s
 *       and rot/s².
 * </ul>
 */
public record ElevatorArmGains(
    double elevatorP,
    double elevatorD,
    double elevatorKs,
    double elevatorKg,
    double elevatorKv,
    double elevatorKa,
    double elevatorMaxVelocity,
    double elevatorMaxAccel,
    double armP,
    double armD,
    double armKs,
    double armKg,
    double armKv,
    double armKa,
    double armMaxVelocity,
    double armMaxAccel) {

  /** The values in Constants. */
  public static ElevatorArmGains defaults() {
    return new ElevatorArmGains(
        ELEVATOR_P,
        ELEVATOR_D,
        ELEVATOR_KS,
        ELEVATOR_KG,
        ELEVATOR_KV,
        ELEVATOR_KA,
        ELEVATOR_MAX_VELOCITY_MPS,
        ELEVATOR_MAX_ACCEL_MPS2,
        ARM_P,
        ARM_D,
        ARM_KS,
        ARM_KG,
        ARM_KV,
        ARM_KA,
        ARM_MAX_VELOCITY_ROT_PER_S,
        ARM_MAX_ACCEL_ROT_PER_S2);
  }

  /** The same gains as Java lines to paste into Constants.ElevatorArmConstants. */
  public String toConstantsText() {
    return String.format(
        """
            public static final double ELEVATOR_MAX_VELOCITY_MPS = %s;
            public static final double ELEVATOR_MAX_ACCEL_MPS2 = %s;
            public static final double ARM_MAX_VELOCITY_ROT_PER_S = %s;
            public static final double ARM_MAX_ACCEL_ROT_PER_S2 = %s;
            public static final double ELEVATOR_KS = %s;
            public static final double ELEVATOR_KG = %s;
            public static final double ELEVATOR_KV = %s;
            public static final double ELEVATOR_KA = %s;
            public static final double ARM_KS = %s;
            public static final double ARM_KG = %s;
            public static final double ARM_KV = %s;
            public static final double ARM_KA = %s;
            public static final double ELEVATOR_P = %s;
            public static final double ELEVATOR_D = %s;
            public static final double ARM_P = %s;
            public static final double ARM_D = %s;""",
        elevatorMaxVelocity, elevatorMaxAccel, armMaxVelocity, armMaxAccel,
        elevatorKs, elevatorKg, elevatorKv, elevatorKa,
        armKs, armKg, armKv, armKa,
        elevatorP, elevatorD, armP, armD);
  }
}
