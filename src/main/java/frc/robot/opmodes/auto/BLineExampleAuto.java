package frc.robot.opmodes.auto;

import frc.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * Example BLine auto: follow "example" (deploy/autos/paths/example.json), resetting odometry to
 * the path's start first.
 */
@Autonomous(name = "BLine Example", group = "BLine")
public class BLineExampleAuto implements OpMode {
  public BLineExampleAuto(Robot robot) {
    Command auto =
        Command.noRequirements(
                coroutine -> {
                  coroutine.await(robot.bline.followPathWithPoseReset("example"));
                  // coroutine.await(robot.bline.followPath("example-part-2"));
                })
            .named("BLine Example Auto");

    new Trigger(RobotState::isEnabled).onTrue(auto);
  }
}
