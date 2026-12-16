package frc.robot.vision;

import frc.robot.Constants.VisionConstants;
import frc.robot.Constants.VisionConstants.CameraConfig;
import frc.robot.mechanisms.Drive;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BiConsumer;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.networktables.BooleanPublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.system.Timer;

/**
 * AprilTag localization from one or more PhotonVision cameras (running on coprocessors, not on
 * SystemCore). Each new result is turned into a pose estimate with distance-scaled standard
 * deviations and fed to the drive's pose estimator.
 */
public class PhotonVisionLocalizer {
  private final List<BiConsumer<Pose2d, Double>> m_multiTagListeners = new ArrayList<>();
  private final Drive m_drive;
  private final Field m_field;
  private final List<CameraEntry> m_cameras = new ArrayList<>();
  private Pose2d m_lastMultiTagPose = null;
  private double m_lastMultiTagTimestamp = Double.NEGATIVE_INFINITY;

  private record CameraEntry(
      PhotonCamera camera,
      PhotonPoseEstimator estimator,
      StructPublisher<Pose2d> posePub,
      StructArrayPublisher<Pose3d> tagsPub,
      BooleanPublisher connectedPub) {}

  public PhotonVisionLocalizer(Drive drive) {
    m_drive = drive;
    // TODO(2027 kickoff): switch to the 2027 field once WPILib publishes it in Fields.
    m_field = Field.loadField(Fields.DEFAULT_FIELD);

    NetworkTable table = NetworkTableInstance.getDefault().getTable("Vision/Photon");
    for (CameraConfig config : VisionConstants.CAMERAS) {
      NetworkTable camTable = table.getSubTable(config.name());
      m_cameras.add(
          new CameraEntry(
              new PhotonCamera(config.name()),
              new PhotonPoseEstimator(m_field, config.robotToCamera()),
              camTable.getStructTopic("EstimatedPose", Pose2d.struct).publish(),
              camTable.getStructArrayTopic("TagsUsed", Pose3d.struct).publish(),
              camTable.getBooleanTopic("Connected").publish()));
    }
  }

  /** Pull every unread camera result and push accepted estimates into the pose estimator. */
  public void periodic() {
    for (CameraEntry entry : m_cameras) {
      entry.connectedPub().set(entry.camera().isConnected());
      for (PhotonPipelineResult result : entry.camera().getAllUnreadResults()) {
        Optional<EstimatedRobotPose> estimate =
            entry.estimator().estimateCoprocMultiTagPose(result);
        if (estimate.isEmpty()) {
          estimate = entry.estimator().estimateLowestAmbiguityPose(result);
        }
        estimate.ifPresent(est -> handleEstimate(entry, est));
      }
    }
  }

  private void handleEstimate(CameraEntry entry, EstimatedRobotPose est) {
    Pose3d pose3d = est.estimatedPose;
    List<PhotonTrackedTarget> targets = est.targetsUsed;
    if (targets.isEmpty()) {
      return;
    }

    // Reject poses that are clearly wrong: off the field or flying/buried.
    if (pose3d.getX() < -0.5
        || pose3d.getX() > m_field.getFieldLength() + 0.5
        || pose3d.getY() < -0.5
        || pose3d.getY() > m_field.getFieldWidth() + 0.5
        || Math.abs(pose3d.getZ()) > 0.5) {
      return;
    }

    int tagCount = targets.size();
    double totalDistance = 0;
    List<Pose3d> tagPoses = new ArrayList<>();
    for (PhotonTrackedTarget target : targets) {
      totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
      m_field.getTagPose(target.getFiducialId()).ifPresent(tagPoses::add);
    }
    double avgDistance = totalDistance / tagCount;

    Pose2d pose2d = pose3d.toPose2d();
    if (tagCount == 1) {
      if (targets.get(0).getPoseAmbiguity() > VisionConstants.MAX_SINGLE_TAG_AMBIGUITY
          || avgDistance > VisionConstants.MAX_SINGLE_TAG_DISTANCE_M) {
        return;
      }
      // Once we know where we are, ignore single tags that would teleport us (2026 robot filter).
      if (m_drive.isPoseSeeded()
          && m_drive.getPose().getTranslation().getDistance(pose2d.getTranslation())
              > VisionConstants.MAX_SINGLE_TAG_JUMP_M) {
        return;
      }
    }

    double xyBase =
        tagCount > 1
            ? VisionConstants.MULTI_TAG_XY_STD_DEV
            : VisionConstants.SINGLE_TAG_XY_STD_DEV;
    double thetaBase =
        tagCount > 1
            ? VisionConstants.MULTI_TAG_THETA_STD_DEV
            : VisionConstants.SINGLE_TAG_THETA_STD_DEV;
    // Error grows with distance squared (2026 robot heuristic).
    double scale = 1 + (avgDistance * avgDistance) / VisionConstants.DISTANCE_SCALE_M2;

    double xyStdDev = xyBase * scale;
    m_drive.addVisionMeasurement(
        pose2d, est.timestampSeconds, VecBuilder.fill(xyStdDev, xyStdDev, thetaBase * scale));

    if (tagCount > 1) {
      m_lastMultiTagPose = pose2d;
      m_lastMultiTagTimestamp = est.timestampSeconds;
      for (BiConsumer<Pose2d, Double> listener : m_multiTagListeners) {
        listener.accept(pose2d, xyStdDev);
      }
    }
    entry.posePub().set(pose2d);
    entry.tagsPub().set(tagPoses.toArray(new Pose3d[0]));
  }

  /** Called with (pose, xy std dev) for every accepted multi-tag estimate. */
  public void onMultiTagPose(BiConsumer<Pose2d, Double> listener) {
    m_multiTagListeners.add(listener);
  }

  /**
   * The most recent multi-tag pose from any camera, if one arrived in the last half second. Used to
   * seed QuestNav, which only measures motion relative to where it was last told it is.
   */
  public Optional<Pose2d> getRecentMultiTagPose() {
    if (m_lastMultiTagPose == null || Timer.getTimestamp() - m_lastMultiTagTimestamp > 0.5) {
      return Optional.empty();
    }
    return Optional.of(m_lastMultiTagPose);
  }
}
