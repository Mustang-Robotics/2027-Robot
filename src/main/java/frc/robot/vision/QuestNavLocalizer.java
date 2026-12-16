package frc.robot.vision;

import frc.robot.Constants.VisionConstants;
import frc.robot.mechanisms.Drive;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.IntegerPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.Timer;

/**
 * QuestNav (Meta Quest headset) localization.
 *
 * <p>QuestNav tracks motion very precisely but only knows where it is on the field relative to the
 * last pose it was given. Whenever the drive's pose is reset (start of auto, driver re-seed from
 * vision), we tell the Quest too, via {@link Drive#onPoseReset}.
 */
public class QuestNavLocalizer {
  private final Drive m_drive;
  private final QuestNav m_questNav = new QuestNav();

  private final StructPublisher<Pose2d> m_posePub;
  private final BooleanPublisher m_connectedPub;
  private final BooleanPublisher m_trackingPub;
  private final IntegerPublisher m_batteryPub;
  private final StringPublisher m_alignmentPub;
  private final BooleanPublisher m_seededPub;

  /** False until the Quest has been told where the robot is; its poses are ignored until then. */
  private boolean m_seeded = false;

  private Pose2d m_lastRobotPose = null;
  private double m_lastReseedTime = -1e9;

  public QuestNavLocalizer(Drive drive) {
    m_drive = drive;

    m_questNav.onDisconnected(
        () -> DriverStationErrors.reportWarning("QuestNav disconnected", false));
    m_questNav.onTrackingLost(
        () -> DriverStationErrors.reportWarning("QuestNav tracking lost", false));
    m_questNav.onLowBattery(
        20, level -> DriverStationErrors.reportWarning("QuestNav battery " + level + "%", false));

    drive.onPoseReset(this::setRobotPose);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("Vision/QuestNav");
    m_posePub = table.getStructTopic("RobotPose", Pose2d.struct).publish();
    m_connectedPub = table.getBooleanTopic("Connected").publish();
    m_trackingPub = table.getBooleanTopic("Tracking").publish();
    m_batteryPub = table.getIntegerTopic("BatteryPercent").publish();
    m_alignmentPub = table.getStringTopic("AlignmentState").publish();
    m_seededPub = table.getBooleanTopic("Seeded").publish();
  }

  /** Tell the Quest where the robot is (converts robot pose to headset pose). */
  public void setRobotPose(Pose2d robotPose) {
    m_questNav.setPose(new Pose3d(robotPose).transformBy(VisionConstants.ROBOT_TO_QUEST));
    m_seeded = true;
    m_lastReseedTime = Timer.getTimestamp();
  }

  /**
   * Feed a trusted multi-tag PhotonVision pose (2026 robot behavior). The first one seeds the whole
   * robot pose. After that, if QuestNav disagrees by more than the vision pose's own uncertainty,
   * only the Quest is re-seeded, so a bumped or drifted headset gets corrected.
   */
  public void onVisionPose(Pose2d visionPose, double xyStdDev) {
    if (!VisionConstants.AUTO_SEED_QUEST_FROM_VISION
        || xyStdDev > VisionConstants.QUEST_RESEED_MAX_STD_DEV) {
      return;
    }
    if (!m_drive.isPoseSeeded()) {
      m_drive.resetPose(visionPose); // also seeds the Quest via onPoseReset
      return;
    }
    if (Timer.getTimestamp() - m_lastReseedTime < VisionConstants.QUEST_RESEED_COOLDOWN_S) {
      return; // give the last setPose time to take effect
    }
    Pose2d questPose = m_lastRobotPose != null ? m_lastRobotPose : m_drive.getPose();
    if (questPose.getTranslation().getDistance(visionPose.getTranslation()) > xyStdDev) {
      setRobotPose(new Pose2d(visionPose.getTranslation(), questPose.getRotation()));
    }
  }

  /** Latest robot pose from QuestNav, if it's tracking. Not corrected by the pose estimator. */
  public java.util.Optional<Pose2d> getLatestRobotPose() {
    return isTracking() ? java.util.Optional.ofNullable(m_lastRobotPose) : java.util.Optional.empty();
  }

  public boolean isSeeded() {
    return m_seeded;
  }

  public boolean isTracking() {
    return m_questNav.isConnected() && m_questNav.isTracking();
  }

  public void periodic() {
    // Must be called every loop to process command responses and fire callbacks.
    m_questNav.commandPeriodic();

    m_connectedPub.set(m_questNav.isConnected());
    m_trackingPub.set(m_questNav.isTracking());
    m_batteryPub.set(m_questNav.getBatteryPercent().orElse(-1));
    m_alignmentPub.set(m_questNav.getAlignmentState().name());
    m_seededPub.set(m_seeded);

    for (PoseFrame frame : m_questNav.getAllUnreadPoseFrames()) {
      if (!frame.isTracking()) {
        continue;
      }
      Pose2d robotPose =
          frame.questPose3d().transformBy(VisionConstants.ROBOT_TO_QUEST.inverse()).toPose2d();
      m_posePub.set(robotPose);
      m_lastRobotPose = robotPose;
      if (VisionConstants.USE_QUESTNAV && m_seeded) {
        m_drive.addVisionMeasurement(
            robotPose,
            frame.dataTimestamp(),
            VecBuilder.fill(
                VisionConstants.QUEST_XY_STD_DEV,
                VisionConstants.QUEST_XY_STD_DEV,
                VisionConstants.QUEST_THETA_STD_DEV));
      }
    }
  }
}
