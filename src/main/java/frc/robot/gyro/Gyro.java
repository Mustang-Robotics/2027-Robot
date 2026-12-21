package frc.robot.gyro;

import org.wpilib.math.geometry.Rotation2d;

/**
 * Minimal gyro abstraction so the drivetrain does not care which IMU is installed.
 *
 * <p>To switch IMUs (e.g. to a Pigeon 2 or navX), add an implementation of this interface and
 * change the one line in {@link frc.robot.mechanisms.Drive} that constructs the gyro.
 */
public interface Gyro {
  /** Robot yaw, counter-clockwise positive, continuous (not wrapped). */
  Rotation2d getYaw();

  /** Yaw rate in radians per second, counter-clockwise positive. */
  double getYawRateRadPerSec();

  /** Whether the device is present and reporting. */
  default boolean isConnected() {
    return true;
  }

  /** Called periodically; use for devices that need polling. */
  default void update() {}
}
