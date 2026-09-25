package frc.robot.subsystems;

import static frc.robot.Constants.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.photonvision.PhotonCamera;
import org.photonvision.targeting.PhotonPipelineResult;

/** Reads, filters, logs, and fuses AprilTag observations from multiple PhotonVision cameras. */
public class VisionSubsystem extends SubsystemBase {
  private final CameraState[] cameras;
  private final VisionConsumer consumer;

  // Kept public for commands that use the latest target/pose directly.
  public Optional<Pose3d> robotPose = Optional.empty();
  public Pose2d bestAprilTagPose;

  public VisionSubsystem(VisionConsumer consumer, CameraConfig... configs) {
    this.consumer = consumer;
    cameras = new CameraState[configs.length];
    for (int i = 0; i < configs.length; i++) {
      cameras[i] = new CameraState(configs[i]);
    }
  }

  /** Returns the horizontal angle to a camera's latest best target for simple aiming. */
  public Rotation2d getTargetX(int cameraIndex) {
    return cameras[cameraIndex].latestTargetX;
  }

  @Override
  public void periodic() {
    List<Pose3d> allTagPoses = new ArrayList<>();
    List<Pose3d> allRobotPoses = new ArrayList<>();
    List<Pose3d> allAcceptedPoses = new ArrayList<>();
    List<Pose3d> allRejectedPoses = new ArrayList<>();

    for (int cameraIndex = 0; cameraIndex < cameras.length; cameraIndex++) {
      CameraState camera = cameras[cameraIndex];
      camera.disconnectedAlert.set(!camera.photonCamera.isConnected());

      List<Pose3d> tagPoses = new ArrayList<>();
      List<Pose3d> robotPoses = new ArrayList<>();
      List<Pose3d> acceptedPoses = new ArrayList<>();
      List<Pose3d> rejectedPoses = new ArrayList<>();

      // Process every unread result so observations are not dropped when cameras run faster than
      // the robot loop.
      for (PhotonPipelineResult result : camera.photonCamera.getAllUnreadResults()) {
        processResult(
            cameraIndex,
            camera,
            result,
            tagPoses,
            robotPoses,
            acceptedPoses,
            rejectedPoses);
      }

      String logRoot = "Vision/Camera" + cameraIndex;
      Logger.recordOutput(logRoot + "/TagPoses", tagPoses.toArray(Pose3d[]::new));
      Logger.recordOutput(logRoot + "/RobotPoses", robotPoses.toArray(Pose3d[]::new));
      Logger.recordOutput(logRoot + "/RobotPosesAccepted", acceptedPoses.toArray(Pose3d[]::new));
      Logger.recordOutput(logRoot + "/RobotPosesRejected", rejectedPoses.toArray(Pose3d[]::new));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allAcceptedPoses.addAll(acceptedPoses);
      allRejectedPoses.addAll(rejectedPoses);
    }

    Logger.recordOutput("Vision/Summary/TagPoses", allTagPoses.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Summary/RobotPoses", allRobotPoses.toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesAccepted", allAcceptedPoses.toArray(Pose3d[]::new));
    Logger.recordOutput(
        "Vision/Summary/RobotPosesRejected", allRejectedPoses.toArray(Pose3d[]::new));
  }

  private void processResult(
      int cameraIndex,
      CameraState camera,
      PhotonPipelineResult result,
      List<Pose3d> tagPoses,
      List<Pose3d> robotPoses,
      List<Pose3d> acceptedPoses,
      List<Pose3d> rejectedPoses) {
    if (!result.hasTargets()) {
      camera.latestTargetX = Rotation2d.kZero;
      return;
    }

    var bestTarget = result.getBestTarget();
    camera.latestTargetX = Rotation2d.fromDegrees(bestTarget.getYaw());
    APRIL_TAG_LAYOUT
        .getTagPose(bestTarget.getFiducialId())
        .ifPresent(pose -> bestAprilTagPose = pose.toPose2d());
    for (var target : result.getTargets()) {
      APRIL_TAG_LAYOUT.getTagPose(target.getFiducialId()).ifPresent(tagPoses::add);
    }

    Optional<PoseObservation> estimate = estimatePose(camera, result);
    if (estimate.isEmpty()) {
      return;
    }

    PoseObservation observation = estimate.get();
    Pose3d pose = observation.pose();
    robotPose = Optional.of(pose);
    int tagCount = observation.tagCount();

    boolean rejectPose =
        tagCount == 0
            || (tagCount == 1 && observation.ambiguity() > MAX_AMBIGUITY)
            || Math.abs(pose.getZ()) > MAX_Z_ERROR_METERS
            || pose.getX() < 0.0
            || pose.getX() > APRIL_TAG_LAYOUT.getFieldLength()
            || pose.getY() < 0.0
            || pose.getY() > APRIL_TAG_LAYOUT.getFieldWidth();

    robotPoses.add(pose);
    if (rejectPose) {
      rejectedPoses.add(pose);
      return;
    }

    acceptedPoses.add(pose);
    double stdDevFactor = Math.pow(observation.averageTagDistance(), 2.0) / tagCount;
    double cameraFactor =
        cameraIndex < CAMERA_STD_DEV_FACTORS.length
            ? CAMERA_STD_DEV_FACTORS[cameraIndex]
            : 1.0;
    consumer.accept(
        pose.toPose2d(),
        observation.timestampSeconds(),
        VecBuilder.fill(
            LINEAR_STD_DEV_BASELINE_METERS * stdDevFactor * cameraFactor,
            LINEAR_STD_DEV_BASELINE_METERS * stdDevFactor * cameraFactor,
            ANGULAR_STD_DEV_BASELINE_RADIANS * stdDevFactor * cameraFactor));
  }

  private Optional<PoseObservation> estimatePose(
      CameraState camera, PhotonPipelineResult result) {
    if (result.multitagResult.isPresent()) {
      var multitag = result.multitagResult.get();
      Transform3d fieldToRobot = multitag.estimatedPose.best.plus(camera.robotToCamera.inverse());
      double totalDistance = 0.0;
      for (var target : result.targets) {
        totalDistance += target.getBestCameraToTarget().getTranslation().getNorm();
      }
      int tagCount = multitag.fiducialIDsUsed.size();
      return Optional.of(
          new PoseObservation(
              result.getTimestampSeconds(),
              new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation()),
              multitag.estimatedPose.ambiguity,
              tagCount,
              result.targets.isEmpty()
                  ? Double.POSITIVE_INFINITY
                  : totalDistance / result.targets.size()));
    }

    var target = result.targets.get(0);
    return APRIL_TAG_LAYOUT
        .getTagPose(target.getFiducialId())
        .map(
            tagPose -> {
              Transform3d fieldToTarget =
                  new Transform3d(tagPose.getTranslation(), tagPose.getRotation());
              Transform3d fieldToRobot =
                  fieldToTarget
                      .plus(target.getBestCameraToTarget().inverse())
                      .plus(camera.robotToCamera.inverse());
              return new PoseObservation(
                  result.getTimestampSeconds(),
                  new Pose3d(fieldToRobot.getTranslation(), fieldToRobot.getRotation()),
                  target.getPoseAmbiguity(),
                  1,
                  target.getBestCameraToTarget().getTranslation().getNorm());
            });
  }

  public record CameraConfig(String name, Transform3d robotToCamera) {}

  private record PoseObservation(
      double timestampSeconds,
      Pose3d pose,
      double ambiguity,
      int tagCount,
      double averageTagDistance) {}

  private static class CameraState {
    final PhotonCamera photonCamera;
    final Transform3d robotToCamera;
    final Alert disconnectedAlert;
    Rotation2d latestTargetX = Rotation2d.kZero;

    CameraState(CameraConfig config) {
      photonCamera = new PhotonCamera(config.name());
      robotToCamera = config.robotToCamera();
      disconnectedAlert =
          new Alert(
              "Vision camera \"" + config.name() + "\" is disconnected.", AlertType.kWarning);
    }
  }

  @FunctionalInterface
  public interface VisionConsumer {
    void accept(
        Pose2d visionRobotPoseMeters,
        double timestampSeconds,
        Matrix<N3, N1> visionMeasurementStdDevs);
  }
}
