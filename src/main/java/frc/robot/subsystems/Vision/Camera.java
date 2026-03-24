package frc.robot.subsystems.Vision;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.littletonrobotics.junction.Logger;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;

import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DoubleArrayLogEntry;

import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.FieldLayout;
import frc.robot.subsystems.Vision.VisionSubsystem.PoseAndTimestampAndDev;

import edu.wpi.first.apriltag.AprilTagFields;

public class Camera {
    private final PhotonCamera cam;
    private final PhotonPoseEstimator poseEstimator;
    public List<PhotonTrackedTarget> targets = new ArrayList<>();
    private Optional<PoseAndTimestampAndDev> estimate = Optional.empty();
    private Optional<Double> poseStdDevs;
    private final Transform3d robotToCam;

    private String estimationStatus = "NO_DATA";
    private String rejectionReason = "NONE";
    private boolean usedMultiTag = false;
    private int targetsSeen = 0;
    private double resultTimestampSeconds = -1.0;

    public DoubleArrayLogEntry cameraPoseEntry;


    public static Boolean isWeldedField = true;


    public Camera(PhotonCamera cam, Transform3d robotToCam) {
        this.cam = cam;
        this.robotToCam = robotToCam;

        AprilTagFieldLayout fieldLayout = AprilTagFieldLayout.loadField(
                isWeldedField ? AprilTagFields.k2026RebuiltWelded : AprilTagFields.k2026RebuiltAndymark);
        poseEstimator = new PhotonPoseEstimator(fieldLayout, robotToCam);


        DataLog log = DataLogManager.getLog();

        cameraPoseEntry = new DoubleArrayLogEntry(log, "/vision/" + cam.getName() + "PoseEstimate");            

    }
  
    public void updateCameraPoseEntry() {
        SmartDashboard.putBoolean(cam.getName() + " Vision Has Estimate", estimate.isPresent());
        SmartDashboard.putString(cam.getName() + " Vision Status", estimationStatus);
        SmartDashboard.putString(cam.getName() + " Vision Rejection Reason", rejectionReason);
        SmartDashboard.putBoolean(cam.getName() + " Vision Used MultiTag", usedMultiTag);
        SmartDashboard.putNumber(cam.getName() + " Vision Targets", targetsSeen);
        SmartDashboard.putNumber(cam.getName() + " Vision Timestamp", resultTimestampSeconds);

        Logger.recordOutput("Vision/" + cam.getName() + "/HasEstimate", estimate.isPresent());
        Logger.recordOutput("Vision/" + cam.getName() + "/Status", estimationStatus);
        Logger.recordOutput("Vision/" + cam.getName() + "/RejectionReason", rejectionReason);
        Logger.recordOutput("Vision/" + cam.getName() + "/UsedMultiTag", usedMultiTag);
        Logger.recordOutput("Vision/" + cam.getName() + "/TargetsSeen", targetsSeen);
        Logger.recordOutput("Vision/" + cam.getName() + "/Timestamp", resultTimestampSeconds);

        // Check if there is an estimate available
        if (estimate.isPresent()) {
            Pose2d pose = estimate.get().getPose();
            
            // Flatten the Pose2d data into individual components
            double[] poseData = { pose.getTranslation().getX(), 
                                  pose.getTranslation().getY(),
                                  pose.getRotation().getDegrees()};
    
            // Append the pose data to the DoubleArrayLogEntry
            SmartDashboard.putNumberArray(cam.getName() + "Pose Estimate", poseData);
            cameraPoseEntry.append(poseData);
            Logger.recordOutput("Vision/" + cam.getName() + "/PreFusionPose", pose);
        } else {
            SmartDashboard.putNumberArray(
                    cam.getName() + "Pose Estimate",
                    new double[] {Double.NaN, Double.NaN, Double.NaN});
        }
    }
     
    public void setFieldAsAndymark() {
        isWeldedField = false;
    }
    public void setFieldAsWelded() {
        isWeldedField = true;
    }


    public void updateEstimate() {
        /* Clear last estimate */
        estimate = Optional.empty();
        poseStdDevs = Optional.empty();
        usedMultiTag = false;
        targetsSeen = 0;
        resultTimestampSeconds = -1.0;
        estimationStatus = "NO_UNREAD_RESULTS";
        rejectionReason = "NO_UNREAD_RESULTS";

        List<PhotonPipelineResult> results = cam.getAllUnreadResults();
        if (results.isEmpty()) {
            return;
        }

        PhotonPipelineResult latestResult = results.get(results.size() - 1);
        targetsSeen = latestResult.getTargets().size();
        resultTimestampSeconds = latestResult.getTimestampSeconds();

        if (!latestResult.hasTargets()) {
            estimationStatus = "NO_TARGETS";
            rejectionReason = "NO_TARGETS";
            return;
        }

        Optional<EstimatedRobotPose> opt = poseEstimator.estimateCoprocMultiTagPose(latestResult);
        if (opt.isPresent()) {
            usedMultiTag = true;
        } else {
            opt = poseEstimator.estimateLowestAmbiguityPose(latestResult);
            if (opt.isEmpty()) {
                estimationStatus = "NO_MULTITAG_OR_SINGLETAG_POSE";
                rejectionReason = "NO_MULTITAG_OR_SINGLETAG_POSE";
                return;
            }
        }

        EstimatedRobotPose result = opt.get();
        Pose3d pose = result.estimatedPose;
        boolean shouldRejectPose = false;

        List<Double> tagDistances = new ArrayList<>();
        List<PhotonTrackedTarget> targetsForFiltering =
                result.targetsUsed.isEmpty() ? latestResult.getTargets() : result.targetsUsed;

        // Filtering intentionally disabled for now; keeping the logic here for quick re-enable.
        /*
        if (isPoseOutOfBounds(pose)) {
            estimationStatus = "REJECTED_OUT_OF_BOUNDS";
            shouldRejectPose = true;
            rejectionReason = "OUT_OF_BOUNDS";
        }
        */
        
        /*if (robotPoseSupplier != null) {
            if (!isPosePhysicallyPossible(robotPoseSupplier.get(), pose.toPose2d()) && !isPoseOutOfBounds(robotPoseSupplier.get())) {
                shouldRejectPose = true;
            }
        }*/

        for (PhotonTrackedTarget target : targetsForFiltering) {
            /*
            double ambiguity = target.getPoseAmbiguity();
            if (ambiguity >= 0.0 && ambiguity > 0.2) {
                shouldRejectPose = true;
                estimationStatus = "REJECTED_AMBIGUITY";
                rejectionReason = "AMBIGUITY";
            }
            */

            Translation3d translation = target.getBestCameraToTarget().getTranslation();
            tagDistances.add(Math.hypot(translation.getX(), translation.getY()));
        }

        if (tagDistances.isEmpty()) {
            estimationStatus = "NO_TAG_DISTANCE_DATA";
            rejectionReason = "NO_TAG_DISTANCE_DATA";
            return;
        }

        // if (shouldRejectPose) { return; } // Disabled with rejection filtering

        double sum = 0.0;
        for (double distance : tagDistances) {
            sum += distance;
        }

        double meanDist = sum / tagDistances.size();

        double sumOfSquares = 0.0;
        for (double dist : tagDistances) {
            sumOfSquares += Math.pow(dist - meanDist, 2);
        }

        double xyStdDev = Math.max(0.05, Math.sqrt(sumOfSquares / tagDistances.size()));
        poseStdDevs = Optional.of(xyStdDev);
        estimate = Optional.of(new PoseAndTimestampAndDev(
                result.estimatedPose.toPose2d(),
                result.timestampSeconds,
                xyStdDev));
        estimationStatus = usedMultiTag ? "ACCEPTED_MULTITAG" : "ACCEPTED_SINGLETAG";
        rejectionReason = "NONE";
    }

    public void updateTargets() {
        targets.clear();
        List<PhotonPipelineResult> results = cam.getAllUnreadResults();
        if (results.isEmpty()) {
            return;
        }
        PhotonPipelineResult result = results.get(results.size() - 1);
        
        if (result.hasTargets()) {
            List<PhotonTrackedTarget> trgts = result.getTargets();
            for (PhotonTrackedTarget trgt : trgts) {
                if (trgt.getPoseAmbiguity() < 0.2) {
                    targets.add(trgt);
                }
            }
        }
    }

    public Optional<PoseAndTimestampAndDev> getEstimate() {
        return estimate;
    }

    public PhotonCamera getPhotonCamera() {
        return cam;
    }

    public String getName() {
        return cam.getName();
    }

    public Transform3d getRobotToCamera() {
        return robotToCam;
    }

    /*
     * Checks if a new pose estimate is possible for the robot to achieve
     * e.g, robot can't move faster than 18ft/s
     * 
     * Max distance is based off distance robot travels in 20ms (1 code cycle)
     */
    private boolean isPosePhysicallyPossible(Pose2d prevPose, Pose2d newPose) {

        Translation2d prevPoseTranslation = prevPose.getTranslation();
        Translation2d newPoseTranslation = newPose.getTranslation();
        
        double maxDist = Constants.PoseFilter.MAX_DIST_BETWEEN_POSE;

        return Math.abs(prevPoseTranslation.getDistance(newPoseTranslation)) < maxDist;
    }

    /*
     * Checks if a given pose is outside of the field.
     * Also checks for robot height off ground within a tolerance.
     */
    private boolean isPoseOutOfBounds(Pose3d pose) {
        if (pose.getX() < 0 || pose.getX() > FieldLayout.FIELD_LENGTH) {
            return true;
        } else if (pose.getY() < 0 || pose.getY() > FieldLayout.FIELD_WIDTH) {
            return true;
        } else if (Math.abs(pose.getZ()) > Constants.PoseFilter.POSE_HEIGHT_TOLERANCE) {
            return true;
        } else {
            return false;
        }
    }
}
