package frc.robot.opmodes.utility;

import frc.robot.Constants.DriveConstants;
import frc.robot.Robot;
import frc.robot.mechanisms.MAXSwerveModule;
import org.wpilib.opmode.Utility;

/**
 * Pit utility: zero MAXSwerve modules without a jig, by pointing every wheel robot-forward.
 *
 * <p>Each encoder is set to read {@code CHASSIS_ANGULAR_OFFSETS_RAD[i]} with its wheel forward, so
 * the result is the same as zeroing with REV's jig as long as the modules are mounted the way REV
 * shows (and the drive code needs no changes either way).
 *
 * <ol>
 *   <li>Robot on a cart. Select <i>Pit: Rezero (wheels forward)</i> in Utility mode.
 *   <li>Point the selected wheels straight forward (robot +X) with all bevel gears on the same side
 *       as the front-right module's bevel gear when it sits in REV's jig. REV's front-right offset
 *       is 0, so in the jig that wheel already points forward; use it as the reference. Use a
 *       straightedge.
 *   <li>Enable, wait for Done, Disable.
 * </ol>
 */
@Utility(
    name = "Pit: Rezero (wheels forward)",
    group = "Pit",
    description = "Wheels forward, bevel gears same side as FR in jig; Enable")
public class RezeroWheelsForwardOpMode extends RezeroSwerveOpMode {
  public RezeroWheelsForwardOpMode(Robot robot) {
    super(robot, "Point the wheels forward (bevel gears same side), then Enable.");
  }

  @Override
  protected double targetRotations(int moduleIndex) {
    return MAXSwerveModule.wrapRotations(
        DriveConstants.CHASSIS_ANGULAR_OFFSETS_RAD[moduleIndex] / (2 * Math.PI));
  }
}
