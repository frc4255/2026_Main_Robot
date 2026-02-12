package frc.robot.sim;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.subsystems.Vision.Camera;
import frc.robot.subsystems.Vision.VisionSubsystem;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/**
 * Drives PhotonVision simulation so the real vision subsystem can run unchanged.
 * Configure camera properties in {@link SimConstants.Vision}.
 */
public class VisionSimManager {
    private final VisionSystemSim visionSim;
    private final Supplier<Pose2d> poseSupplier;
    private final List<PhotonCameraSim> cameraSims = new ArrayList<>();

    public VisionSimManager(VisionSubsystem visionSubsystem, Supplier<Pose2d> poseSupplier) {
        this.poseSupplier = poseSupplier;

        visionSim = new VisionSystemSim("mainVisionSim");
        visionSim.addAprilTags(AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded));

        SimCameraProperties props = new SimCameraProperties();
        props.setCalibration(SimConstants.Vision.CAMERA_RES_WIDTH,
                SimConstants.Vision.CAMERA_RES_HEIGHT,
                Rotation2d.fromDegrees(SimConstants.Vision.CAMERA_FOV_DEG));
        props.setFPS(SimConstants.Vision.CAMERA_FPS);
        props.setAvgLatencyMs(SimConstants.Vision.CAMERA_LATENCY_MS);
        props.setLatencyStdDevMs(SimConstants.Vision.CAMERA_LATENCY_STDDEV_MS);

        for (Camera cam : visionSubsystem.getCameraArray()) {
            PhotonCameraSim camSim = new PhotonCameraSim(cam.getPhotonCamera(), props);
            cameraSims.add(camSim);
            Transform3d robotToCam = cam.getRobotToCamera();
            visionSim.addCamera(camSim, robotToCam);
        }
    }

    public void update() {
        if (!SimConstants.Vision.ENABLE_VISION_SIM) {
            return;
        }
        visionSim.update(poseSupplier.get());
    }
}
