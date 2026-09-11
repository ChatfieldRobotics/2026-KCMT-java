package frc.robot.subsystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.targeting.PhotonPipelineResult;

public class VisionSubsystem extends SubsystemBase {
    private PhotonCamera photonCamera;
    public PhotonPoseEstimator poseEstimator;
    public Optional<EstimatedRobotPose> robotPose = Optional.empty();

    private final AprilTagFieldLayout aprilTagFieldLayout;
    public Pose2d bestAprilTagPose;

    public VisionSubsystem(String cameraName) {
        try {
            aprilTagFieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
        } catch (Exception e) {
            throw new RuntimeException("Could not load AprilTag field layout: " + e.getMessage());
        }

        photonCamera = new PhotonCamera(cameraName);
        
        poseEstimator = 
            new PhotonPoseEstimator(
                aprilTagFieldLayout,
                PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR,
                VisionConstants.kRobotToCamera);
    }

    @Override
    public void periodic() {
        List<PhotonPipelineResult> cameraResults = photonCamera.getAllUnreadResults();

        if (cameraResults.isEmpty()) {
            return;
        }

        for (PhotonPipelineResult result : cameraResults) {
            if (!result.hasTargets()) continue;
        
            Optional<Pose3d> potentialTagPose =
                aprilTagFieldLayout.getTagPose(result.getBestTarget().getFiducialId());

            if (potentialTagPose.isPresent()) {
                bestAprilTagPose = potentialTagPose.get().toPose2d();
            }

            robotPose = poseEstimator.update(result);
        }
    }

}
