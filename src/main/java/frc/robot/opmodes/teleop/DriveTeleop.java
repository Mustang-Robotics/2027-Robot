package frc.robot.opmodes.teleop;

import frc.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/**
 * Standard competition teleop. Bindings made here only exist while this op mode is selected.
 *
 * <ul>
 *   <li>Left stick: translate (field-relative, from the driver's alliance wall)
 *   <li>Right stick X: rotate
 *   <li>Start: reset heading so the robot's front faces away from the driver
 *   <li>Face-left (X on Xbox) held: lock wheels in an X
 *   <li>Back: re-seed odometry + QuestNav from a fresh multi-tag PhotonVision pose
 * </ul>
 */
@Teleop(name = "Drive", description = "Field-relative swerve teleop")
public class DriveTeleop implements OpMode {
  public DriveTeleop(Robot robot) {
    robot.drive.setDefaultCommand(robot.drive.joystickDrive(robot.driver));

    robot.driver.start().onTrue(robot.drive.resetHeadingCommand());
    robot.driver.faceLeft().whileTrue(robot.drive.lockWheelsCommand());
    robot
        .driver
        .back()
        .onTrue(
            Command.noRequirements(
                    coroutine ->
                        robot.photonVision.getRecentMultiTagPose().ifPresent(robot.drive::resetPose))
                .named("SeedPoseFromVision"));
  }
}
