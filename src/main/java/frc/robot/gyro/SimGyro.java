package frc.robot.gyro;

import org.wpilib.math.geometry.Rotation2d;

/** Simulation-only gyro whose yaw is integrated from the commanded chassis rotation rate. */
public class SimGyro implements Gyro {
  private double m_yawRad = 0.0;
  private double m_rateRadPerSec = 0.0;

  @Override
  public Rotation2d getYaw() {
    return new Rotation2d(m_yawRad);
  }

  @Override
  public double getYawRateRadPerSec() {
    return m_rateRadPerSec;
  }

  /** Advance the simulated yaw. */
  public void integrate(double rateRadPerSec, double dtSeconds) {
    m_rateRadPerSec = rateRadPerSec;
    m_yawRad += rateRadPerSec * dtSeconds;
  }
}
