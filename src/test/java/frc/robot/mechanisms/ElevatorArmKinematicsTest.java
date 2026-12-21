package frc.robot.mechanisms;

import static frc.robot.Constants.ElevatorArmConstants.*;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import org.junit.jupiter.api.Test;

class ElevatorArmKinematicsTest {
  // A reach where both the arm-up and arm-down solutions exist (arm at +/-30 degrees).
  private static final double X_30 = PIVOT_X0_M + ARM_LENGTH_M * Math.cos(Math.toRadians(30));

  @Test
  void inverseThenForwardReturnsTheTarget() {
    double[][] targets = {{0.4, 0.9}, {0.6, 1.2}, {X_30, 1.0}, {0.2, 1.5}};
    for (double[] t : targets) {
      var joints = ElevatorArm.solveIK(t[0], t[1], 0.0);
      assertNotNull(joints, "should reach " + t[0] + ", " + t[1]);
      double[] xy = ElevatorArm.forward(joints.elevatorM(), joints.armRad());
      assertEquals(t[0], xy[0], 1e-9);
      assertEquals(t[1], xy[1], 1e-9);
    }
  }

  @Test
  void tooFarIsUnreachable() {
    assertNull(ElevatorArm.solveIK(PIVOT_X0_M + ARM_LENGTH_M + 0.01, 1.0, 0.0));
  }

  @Test
  void picksTheSolutionClosestToTheCurrentArmAngle() {
    assertEquals(30, Math.toDegrees(ElevatorArm.solveIK(X_30, 1.0, 0.5).armRad()), 1e-6);
    assertEquals(-30, Math.toDegrees(ElevatorArm.solveIK(X_30, 1.0, -0.5).armRad()), 1e-6);
  }

  @Test
  void rejectsAFinalPoseThatBreaksTheCollisionRule() {
    // Arm-down at -30 degrees would need the elevator at 0.1 m (below the safe height), and the
    // arm-up solution would need it below the floor.
    double y = PIVOT_Y0_M + 0.1 - ARM_LENGTH_M * Math.sin(Math.toRadians(30));
    assertNull(ElevatorArm.solveIK(X_30, y, 0.0));
  }
}
