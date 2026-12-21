package frc.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

class DriveLimiterTest {
  private static final double ACCEL_STEP = 8.0 * 0.02; // 0.16 m/s per loop
  private static final double INF = Double.POSITIVE_INFINITY;

  @Test
  void speedingUpIsLimited() {
    var v = Drive.limitAcceleration(Translation2d.ZERO, new Translation2d(4.8, 0), ACCEL_STEP, INF);
    assertEquals(0.16, v.getX(), 1e-9);
  }

  @Test
  void lettingGoStopsImmediatelyWithUnlimitedBraking() {
    var v = Drive.limitAcceleration(new Translation2d(4.8, 0), Translation2d.ZERO, ACCEL_STEP, INF);
    assertEquals(0.0, v.getNorm(), 1e-9);
  }

  @Test
  void reversingBrakesToZeroThenAcceleratesTheOtherWay() {
    var v =
        Drive.limitAcceleration(
            new Translation2d(4.8, 0), new Translation2d(-4.8, 0), ACCEL_STEP, INF);
    assertEquals(-0.16, v.getX(), 1e-9);
  }

  @Test
  void brakingLimitIsUsedWhenSet() {
    var v =
        Drive.limitAcceleration(new Translation2d(4.8, 0), Translation2d.ZERO, ACCEL_STEP, 0.2);
    assertEquals(4.6, v.getX(), 1e-9);
  }

  @Test
  void unlimitedAccelerationPassesStraightThrough() {
    var v = Drive.limitAcceleration(Translation2d.ZERO, new Translation2d(3, 4), INF, INF);
    assertEquals(3.0, v.getX(), 1e-9);
    assertEquals(4.0, v.getY(), 1e-9);
  }
}
