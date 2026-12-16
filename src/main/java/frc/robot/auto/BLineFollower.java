package frc.robot.auto;

import bline.commands.FollowPath;
import bline.following.DriveType;
import bline.path.Path;
import frc.robot.Constants.AutoConstants;
import frc.robot.mechanisms.Drive;
import org.wpilib.command3.Command;
import org.wpilib.math.controller.PIDController;

/**
 * BLine path following. BLine 2027 beta ships a native Commands v3 {@code FollowPath}, so no
 * adapter is needed. Paths live in {@code deploy/autos/paths/<name>.json} and are made with the
 * BLine 2027 beta web editor.
 */
public class BLineFollower {
  private final FollowPath.Builder m_builder;

  public BLineFollower(Drive drive) {
    m_builder =
        new FollowPath.Builder(
                DriveType.SWERVE,
                drive,
                drive::getPose,
                drive::resetPose,
                drive::getRobotRelativeVelocity,
                drive::runRobotRelative,
                new PIDController(AutoConstants.BLINE_TRANSLATION_P, 0, 0),
                new PIDController(AutoConstants.BLINE_ROTATION_P, 0, 0),
                new PIDController(AutoConstants.BLINE_CROSS_TRACK_P, 0, 0))
            // Flip for red alliance based on DriverStation alliance.
            .withDefaultShouldFlip();
  }

  /** Follow {@code deploy/autos/paths/<name>.json}. */
  public Command followPath(String pathName) {
    return m_builder.build(new Path(pathName));
  }

  /** Follow a path, first resetting odometry (and QuestNav) to the path's authored start. */
  public Command followPathWithPoseReset(String pathName) {
    return m_builder.build(new Path(pathName)).withPoseReset();
  }

  /**
   * Register an action for a BLine event-trigger key placed in the editor. Call before building
   * the command that uses it.
   */
  public static void registerEvent(String key, Runnable action) {
    FollowPath.registerEventTrigger(key, action);
  }

  public static void registerEvent(String key, Command command) {
    FollowPath.registerEventTrigger(key, command);
  }
}
