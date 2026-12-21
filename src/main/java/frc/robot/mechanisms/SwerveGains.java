package frc.robot.mechanisms;

import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.ModuleConstants.DefaultGains;

/**
 * Closed-loop gains for every swerve module, in human units.
 *
 * <ul>
 *   <li>Driving: P/I/D are (duty cycle) per (m/s of velocity error); kS in volts; kV in volts per
 *       m/s; kA in volts per m/s².
 *   <li>Turning: P/I/D are (duty cycle) per (radian of angle error).
 * </ul>
 *
 * <p>REVLib 2027 removed conversion factors, so the SPARKs run their loops in motor RPM (driving)
 * and absolute-encoder rotations (turning). The {@code native*} helpers convert.
 */
public record SwerveGains(
    double driveP,
    double driveI,
    double driveD,
    double driveKs,
    double driveKv,
    double driveKa,
    double turnP,
    double turnI,
    double turnD) {

  public static SwerveGains defaults() {
    return new SwerveGains(
        DefaultGains.DRIVE_P,
        DefaultGains.DRIVE_I,
        DefaultGains.DRIVE_D,
        DefaultGains.DRIVE_KS,
        DefaultGains.DRIVE_KV,
        DefaultGains.DRIVE_KA,
        DefaultGains.TURN_P,
        DefaultGains.TURN_I,
        DefaultGains.TURN_D);
  }

  // Driving: error is in motor RPM on the SPARK, so divide per-(m/s) gains by RPM-per-(m/s).
  double nativeDriveP() {
    return driveP / ModuleConstants.MOTOR_RPM_PER_MPS;
  }

  double nativeDriveI() {
    return driveI / ModuleConstants.MOTOR_RPM_PER_MPS;
  }

  double nativeDriveD() {
    return driveD / ModuleConstants.MOTOR_RPM_PER_MPS;
  }

  double nativeDriveKv() {
    return driveKv / ModuleConstants.MOTOR_RPM_PER_MPS;
  }

  double nativeDriveKa() {
    return driveKa / ModuleConstants.MOTOR_RPM_PER_MPS;
  }

  // Turning: error is in rotations on the SPARK; one rotation = 2*pi radians.
  double nativeTurnP() {
    return turnP * 2 * Math.PI;
  }

  double nativeTurnI() {
    return turnI * 2 * Math.PI;
  }

  double nativeTurnD() {
    return turnD * 2 * Math.PI;
  }
}
