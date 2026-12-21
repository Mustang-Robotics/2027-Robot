package frc.robot.opmodes.utility;

import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/**
 * Pit utility: zero MAXSwerve modules with REV's alignment jig, replacing REV Hardware Client.
 *
 * <p>This does exactly what the REV procedure does: with the jig installed, the module's absolute
 * encoder is set to read 0. Because {@code CHASSIS_ANGULAR_OFFSETS_RAD} holds REV's per-corner
 * values, the wheels do NOT need to point robot-forward; the jig position is all that matters.
 *
 * <ol>
 *   <li>Robot on a cart. Select <i>Pit: Rezero (REV jig)</i> in Utility mode.
 *   <li>Optional: set {@code /Pit/Rezero/Modules} to the module(s) that have a jig on, e.g. {@code
 *       FL}. Default is {@code ALL}.
 *   <li>Install the jig on those modules.
 *   <li>Enable. Watch {@code /Pit/Rezero/Status} and the DS console. Disable when it says Done.
 *   <li>Remove the jig. Repeat for the next module if you only have one jig.
 * </ol>
 */
@Utility(
    name = "Pit: Rezero (REV jig)",
    group = "Pit",
    description = "Install REV jig (see /Pit/Rezero/Modules), then Enable")
public class RezeroJigOpMode extends RezeroSwerveOpMode {
  public RezeroJigOpMode(Robot robot) {
    super(robot, "Install the REV jig, then Enable.");
  }

  @Override
  protected double targetRotations(int moduleIndex) {
    return 0.0; // Same as "Zero offset" in REV Hardware Client with the jig installed.
  }
}
