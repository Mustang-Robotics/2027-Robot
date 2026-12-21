package frc.robot.opmodes.utility;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Robot;
import frc.robot.mechanisms.Drive;
import frc.robot.vision.QuestNavLocalizer;
import java.util.Optional;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.util.Units;
import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

/**
 * One-time calibration: measure the wheels' effective diameter on carpet. This is the size they
 * actually roll at, which differs from the nominal 3 in because the wheels sink into the carpet.
 * If the code's number is too big, the robot thinks it went farther than it did and wheel odometry
 * drifts. (QuestNav and vision correct most of that, so this matters most when QuestNav isn't
 * tracking.)
 *
 * <p><b>Only run it on carpet like the field's</b> (practice-field carpet, or an event's practice
 * field). Never on a hard floor: spiked wheels ride on their spike tips there instead of sinking
 * in, so the result comes out too large and makes odometry worse on the field. The effective size
 * depends on the carpet and on how deep the robot's weight presses the wheels in, not on spike
 * wear, so re-run it only if you change carpet type, wheel type, or the robot's weight changes a
 * lot.
 *
 * <p><b>How:</b> the robot spins in place. Each wheel rolls around a circle of known radius (the
 * distance from robot center to the module), so (heading turned × that radius) is how far each
 * wheel really travelled. Comparing that with what the drive encoders report gives the effective
 * diameter.
 *
 * <ol>
 *   <li>Robot on field-like carpet with room to spin.
 *   <li>Select <i>Carpet: Wheel Diameter</i> (Utility). Optional: change {@code
 *       /Pit/WheelDiameter/SpinRadPerSec} (default 1.5) or {@code Turns} (default 3).
 *   <li>Enable. It ramps up, measures over the full turns at a steady speed, then stops.
 *   <li>Read {@code /Pit/WheelDiameter/MeasuredInches} (from the gyro) and {@code
 *       QuestMeasuredInches} (from QuestNav, if it's tracking). They should agree within ~1%. Copy
 *       the result into {@code ModuleConstants.WHEEL_DIAMETER_M}.
 * </ol>
 *
 * <p>If the gyro and QuestNav values disagree, trust QuestNav and suspect the IMU's yaw scale.
 */
@Utility(
    name = "Carpet: Wheel Diameter",
    group = "Calibration",
    description = "FIELD-LIKE CARPET ONLY, never hard floor. Spins in place")
public class WheelDiameterOpMode implements OpMode {
  private static final double RAMP_SECONDS = 1.0;
  private static final double SETTLE_SECONDS = 1.0;

  private final Drive m_drive;
  private final QuestNavLocalizer m_questNav;
  private final DoubleEntry m_spinEntry;
  private final DoubleEntry m_turnsEntry;
  private final StringPublisher m_statusPub;
  private final DoublePublisher m_progressPub;
  private final DoublePublisher m_resultPub;
  private final DoublePublisher m_questResultPub;
  private final DoublePublisher m_currentPub;

  public WheelDiameterOpMode(Robot robot) {
    m_drive = robot.drive;
    m_questNav = robot.questNav;
    NetworkTable table = NetworkTableInstance.getDefault().getTable("Pit/WheelDiameter");
    m_spinEntry = table.getDoubleTopic("SpinRadPerSec").getEntry(1.5);
    m_spinEntry.setDefault(1.5);
    m_turnsEntry = table.getDoubleTopic("Turns").getEntry(3.0);
    m_turnsEntry.setDefault(3.0);
    m_statusPub = table.getStringTopic("Status").publish();
    m_progressPub = table.getDoubleTopic("TurnsDone").publish();
    m_resultPub = table.getDoubleTopic("MeasuredInches").publish();
    m_questResultPub = table.getDoubleTopic("QuestMeasuredInches").publish();
    m_currentPub = table.getDoubleTopic("CurrentInches").publish();
    m_currentPub.set(Units.metersToInches(ModuleConstants.WHEEL_DIAMETER_M));
    m_statusPub.set(
        "Field-like CARPET only (never a hard floor: spiked wheels read too big). Room to spin,"
            + " then Enable.");

    new Trigger(RobotState::isEnabled).onTrue(measureCommand());
  }

  @Override
  public void close() {
    m_spinEntry.close();
    m_turnsEntry.close();
    m_statusPub.close();
    m_progressPub.close();
    m_resultPub.close();
    m_questResultPub.close();
    m_currentPub.close();
  }

  private Command measureCommand() {
    return m_drive
        .run(
            coroutine -> {
              double omega = Math.copySign(Math.min(Math.abs(m_spinEntry.get()), 4.0), m_spinEntry.get());
              double targetRad = Math.abs(m_turnsEntry.get()) * 2 * Math.PI;

              m_statusPub.set("Ramping up...");
              spinFor(coroutine, omega, RAMP_SECONDS, true);
              spinFor(coroutine, omega, SETTLE_SECONDS, false);

              // Measure at steady speed, accumulating heading change loop by loop.
              SwerveModulePosition[] start = m_drive.getModulePositions();
              Rotation2d lastGyro = m_drive.getGyroYaw();
              Optional<Pose2d> lastQuest = m_questNav.getLatestRobotPose();
              double gyroRad = 0;
              double questRad = 0;
              boolean questOk = lastQuest.isPresent();
              m_statusPub.set("Measuring...");
              while (Math.abs(gyroRad) < targetRad) {
                m_drive.runRobotRelative(new ChassisVelocities(0, 0, omega));
                coroutine.yield();
                Rotation2d gyro = m_drive.getGyroYaw();
                gyroRad += gyro.minus(lastGyro).getRadians();
                lastGyro = gyro;
                Optional<Pose2d> quest = m_questNav.getLatestRobotPose();
                if (questOk && quest.isPresent()) {
                  questRad +=
                      quest.get().getRotation().minus(lastQuest.get().getRotation()).getRadians();
                  lastQuest = quest;
                } else {
                  questOk = false;
                }
                m_progressPub.set(Math.abs(gyroRad) / (2 * Math.PI));
              }
              SwerveModulePosition[] end = m_drive.getModulePositions();

              m_statusPub.set("Stopping...");
              spinFor(coroutine, omega, RAMP_SECONDS, true, true);
              m_drive.stopModules();

              // Each wheel's encoder distance vs. the arc it really rolled.
              double encoderMeters = 0;
              for (int i = 0; i < 4; i++) {
                encoderMeters += Math.abs(end[i].distance - start[i].distance);
              }
              encoderMeters /= 4;
              double radius = DriveConstants.MODULE_LOCATIONS[0].getNorm();
              double current = ModuleConstants.WHEEL_DIAMETER_M;

              double measured = current * Math.abs(gyroRad) * radius / encoderMeters;
              m_resultPub.set(Units.metersToInches(measured));
              String status =
                  String.format(
                      "Done. Gyro: %.4f in (%.5f m)",
                      Units.metersToInches(measured), measured);
              if (questOk) {
                double questMeasured = current * Math.abs(questRad) * radius / encoderMeters;
                m_questResultPub.set(Units.metersToInches(questMeasured));
                status +=
                    String.format(
                        ", QuestNav: %.4f in (%.5f m)",
                        Units.metersToInches(questMeasured), questMeasured);
              } else {
                status += ", QuestNav: not tracking";
              }
              status +=
                  String.format(". Code has %.4f in. Disable now.", Units.metersToInches(current));
              m_statusPub.set(status);
              System.out.println("[WheelDiameter] " + status);
              coroutine.park();
            })
        .named("Pit.WheelDiameter");
  }

  private void spinFor(Coroutine coroutine, double omega, double seconds, boolean ramp) {
    spinFor(coroutine, omega, seconds, ramp, false);
  }

  /** Spin for a while, optionally ramping speed up (or down) linearly to avoid wheel slip. */
  private void spinFor(
      Coroutine coroutine, double omega, double seconds, boolean ramp, boolean down) {
    double startTime = org.wpilib.system.Timer.getTimestamp();
    double elapsed;
    while ((elapsed = org.wpilib.system.Timer.getTimestamp() - startTime) < seconds) {
      double fraction = ramp ? Math.min(elapsed / seconds, 1.0) : 1.0;
      if (down) {
        fraction = 1.0 - fraction;
      }
      m_drive.runRobotRelative(new ChassisVelocities(0, 0, omega * fraction));
      coroutine.yield();
    }
  }
}
