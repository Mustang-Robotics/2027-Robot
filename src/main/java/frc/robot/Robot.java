package frc.robot;

import frc.robot.Constants.OIConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.auto.BLineFollower;
import frc.robot.mechanisms.Drive;
import frc.robot.mechanisms.ElevatorArm;
import frc.robot.vision.PhotonVisionLocalizer;
import frc.robot.vision.QuestNavLocalizer;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.DataLogManager;

/**
 * The robot. Holds every mechanism and shared service; op modes (in {@code frc.robot.opmodes}) are
 * discovered automatically from their {@code @Teleop}, {@code @Autonomous} and {@code @Utility}
 * annotations and receive this object in their constructor.
 *
 * <p>Anything bound or set as a default command here is active in every op mode. Anything bound
 * inside an op mode's constructor only applies while that op mode is selected.
 */
public class Robot extends OpModeRobot {
  static {
    // Match logging, started before anything else so nothing is missed. Records every
    // NetworkTables value (all /Drive, /Vision, /Pit, ... telemetry), console output, and joystick
    // and DS data to a .wpilog: on a USB stick in a "logs" folder if one is plugged into the
    // SystemCore, otherwise /home/systemcore/logs. Logs are named by match number at events and old
    // practice logs are deleted automatically when space runs low. REVLib separately records SPARK
    // CAN traffic to .revlog files in the same place. Open either in AdvantageScope.
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());
  }

  public final Drive drive = new Drive();
  public final ElevatorArm elevatorArm = new ElevatorArm();
  public final QuestNavLocalizer questNav = new QuestNavLocalizer(drive);
  public final PhotonVisionLocalizer photonVision = new PhotonVisionLocalizer(drive);
  public final BLineFollower bline = new BLineFollower(drive);
  public final CommandGamepad driver = new CommandGamepad(OIConstants.DRIVER_CONTROLLER_PORT);

  private final Scheduler m_scheduler = Scheduler.getDefault();
  private final CanBusMonitor m_canBusMonitor = new CanBusMonitor();

  public Robot() {
    // Safe global default: stop the drive whenever nothing else is using it.
    drive.setDefaultCommand(drive.idle());
    // The elevator/arm keeps holding its last goal while idle (its loop runs in periodic()).
    elevatorArm.setDefaultCommand(elevatorArm.idle());
    // Good multi-tag poses seed the robot pose and keep QuestNav honest (2026 robot behavior).
    photonVision.onMultiTagPose(questNav::onVisionPose);
  }

  @Override
  public void robotPeriodic() {
    // 1. Sensors / localization first so commands see fresh data.
    m_canBusMonitor.periodic();
    drive.periodic();
    questNav.periodic();
    if (VisionConstants.USE_PHOTONVISION) {
      photonVision.periodic();
    }

    // 2. Poll triggers and run commands.
    m_scheduler.run();

    // 3. Mechanisms whose control loop follows the goal a command just set.
    elevatorArm.periodic();
  }

  @Override
  public void simulationPeriodic() {
    drive.simulationPeriodic(getPeriod());
  }
}
