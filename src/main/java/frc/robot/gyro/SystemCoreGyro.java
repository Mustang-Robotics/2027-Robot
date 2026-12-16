package frc.robot.gyro;

import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.geometry.Rotation2d;

/** The IMU built into SystemCore. */
public class SystemCoreGyro implements Gyro {
  private final OnboardIMU m_imu;

  public SystemCoreGyro(OnboardIMU.MountOrientation mountOrientation) {
    m_imu = new OnboardIMU(mountOrientation);
  }

  @Override
  public Rotation2d getYaw() {
    return m_imu.getRotation2d();
  }

  @Override
  public double getYawRateRadPerSec() {
    // Raw IMU Z-axis rate (rad/s). This is the IMU axis, not mount-corrected: if the SystemCore is
    // not mounted flat, pick the matching axis here.
    return m_imu.getGyroRateZ();
  }
}
