package frc.robot.opmodes.utility;

import frc.robot.Robot;
import frc.robot.mechanisms.Drive;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

/**
 * Pit utility: coast the swerve so the robot can be pushed around and the modules turned by hand
 * (handy for installing the REV jig).
 *
 * <p>Coast is on only while this op mode is selected. Picking any other op mode (which the field
 * does for every match) puts the drive back in brake, and every boot starts in brake, so the robot
 * can't end up coasting on the field by accident. After a match it stays in brake until you
 * choose this.
 */
@Utility(
    name = "Pit: Coast Drive",
    group = "Pit",
    description = "Coast swerve motors while selected; other op modes = brake")
public class CoastDriveOpMode implements OpMode {
  private final Drive m_drive;
  private final StringPublisher m_statusPub;

  public CoastDriveOpMode(Robot robot) {
    m_drive = robot.drive;
    m_drive.setBrakeMode(false);
    m_statusPub =
        NetworkTableInstance.getDefault().getStringTopic("/Pit/Coast/Status").publish();
    m_statusPub.set("COAST: push away. Select another op mode to brake.");
    System.out.println("[Coast] Swerve motors in coast");
  }

  @Override
  public void periodic() {}

  @Override
  public void close() {
    m_drive.setBrakeMode(true);
    m_statusPub.set("Brake");
    m_statusPub.close();
    System.out.println("[Coast] Swerve motors back in brake");
  }
}
