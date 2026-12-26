package frc.robot.Swerve;

import choreo.trajectory.SwerveSample;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Vision.VisionSubsystem;
import frc.robot.subsystems.Vision.VisionSubsystem.PoseAndTimestampAndDev;
import org.littletonrobotics.junction.Logger;

public class Swerve extends SubsystemBase {
    private final SwerveIO io;
    private final SwerveIOInputsAutoLogged inputs = new SwerveIOInputsAutoLogged();
    private final VisionSubsystem vision;

    private final PIDController xController = new PIDController(5, 0.0, 0.0);
    private final PIDController yController = new PIDController(5, 0.0, 0.0);
    private final PIDController headingController = new PIDController(5, 0.0, 0.0);

    private final SwerveDrivePoseEstimator poseEstimator;
    private RobotState robotState;

    private boolean visionEnabled = true;

    public Swerve(VisionSubsystem vision) {
        this(RobotBase.isReal() ? new SwerveIOReal() : new SwerveIOSim(), vision);
    }

    public void setVisionEnabled(boolean enabled) {
    visionEnabled = enabled;
}

    public Swerve(SwerveIO io, VisionSubsystem vision) {
        this.io = io;
        this.vision = vision;

        headingController.enableContinuousInput(-Math.PI, Math.PI);

        io.updateInputs(inputs);
        poseEstimator =
            new SwerveDrivePoseEstimator(
                Constants.Swerve.swerveKinematics,
                getGyroYaw(),
                getModulePositions(),
                new Pose2d(
                        SimConstants.Swerve.START_X_METERS,
                        SimConstants.Swerve.START_Y_METERS,
                        Rotation2d.fromDegrees(SimConstants.Swerve.START_HEADING_DEG)),
                VecBuilder.fill(0.1, 0.1, 0.1),
                VecBuilder.fill(0.45, 0.45, 6));

        resetModulesToAbsolute();
    }

    public void drive(Translation2d translation, double rotation, boolean fieldRelative, boolean isOpenLoop) {
        Rotation2d headingForFieldRelative = getHeading();
        if (Constants.Swerve.flipFieldFrameForRedAlliance
                && DriverStation.getAlliance().isPresent()
                && DriverStation.getAlliance().get() == Alliance.Red) {
            headingForFieldRelative = headingForFieldRelative.rotateBy(new Rotation2d(Math.PI));
        }
        SwerveModuleState[] swerveModuleStates =
            Constants.Swerve.swerveKinematics.toSwerveModuleStates(
                fieldRelative
                    ? ChassisSpeeds.fromFieldRelativeSpeeds(
                            translation.getX(),
                            translation.getY(),
                            rotation,
                            headingForFieldRelative)
                    : new ChassisSpeeds(
                            translation.getX(),
                            translation.getY(),
                            rotation));
        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, Constants.Swerve.maxSpeed);

        Logger.recordOutput("Swerve/FieldRelative", fieldRelative);
        io.setModuleStates(swerveModuleStates, isOpenLoop);
    }

    public void fieldElementRelativeDrive(double radiusMeters, double angleRadians, double circleCenterX, double circleCenterY) {
        Pose2d pose = getPose();

        double circleTargetX = (radiusMeters * Math.cos(angleRadians)) + circleCenterX;
        double circleTargetY = (radiusMeters * Math.sin(angleRadians)) + circleCenterY;

        double xVelocity = xController.calculate(pose.getX(), circleTargetX);
        double yVelocity = yController.calculate(pose.getY(), circleTargetY);

        double angleToCenter = Math.atan2(circleCenterY - pose.getY(), circleCenterX - pose.getX());
        double rotationVelocity = headingController.calculate(pose.getRotation().getRadians(), angleToCenter);

        drive(new Translation2d(xVelocity, yVelocity), rotationVelocity, true, false);
    }

    public void lockedHeadingDrive(Translation2d translation, double angleRadians, double circleCenterX, double circleCenterY) {
        Pose2d pose = getPose();

        double angleToCenter = Math.atan2(circleCenterY - pose.getY(), circleCenterX - pose.getX());
        double rotationVelocity = headingController.calculate(pose.getRotation().getRadians(), angleToCenter);

        drive(translation, rotationVelocity, true, false);
    }

    private void follow(ChassisSpeeds speeds) {
        drive(
            new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond),
            speeds.omegaRadiansPerSecond,
            true,
            false);
    }

    public void followTrajectory(SwerveSample sample) {
    Pose2d pose = getPose();

    ChassisSpeeds speeds = new ChassisSpeeds(
        sample.vx + xController.calculate(pose.getX(), sample.x),
        sample.vy + yController.calculate(pose.getY(), sample.y),
        sample.omega + headingController.calculate(
            pose.getRotation().getRadians(), sample.heading));

    Logger.recordOutput("Swerve/TrajectorySample", sample);

    SwerveModuleState[] swerveModuleStates =
        Constants.Swerve.swerveKinematics.toSwerveModuleStates(
            ChassisSpeeds.fromFieldRelativeSpeeds(speeds, getHeading()));
    SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, Constants.Swerve.maxSpeed);
    io.setModuleStates(swerveModuleStates, false);

    Logger.recordOutput("Swerve/FollowSpeeds", speeds);
    }

    public void resetAutoControllers() {
        xController.reset();
        yController.reset();
        headingController.reset();
    }

    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, Constants.Swerve.maxSpeed);
        io.setModuleStates(desiredStates, false);
    }

    public SwerveModuleState[] getModuleStates() {
        int count = Math.min(4, inputs.driveVelocityMetersPerSec.length);
        SwerveModuleState[] states = new SwerveModuleState[count];
        for (int i = 0; i < count; i++) {
            states[i] = new SwerveModuleState(
                    inputs.driveVelocityMetersPerSec[i],
                    new Rotation2d(inputs.steerPositionRad[i]));
        }
        return states;
    }

    public ChassisSpeeds getChassisSpeeds() {
        return Constants.Swerve.swerveKinematics.toChassisSpeeds(getModuleStates());
    }

    public ChassisSpeeds getFieldRelativeChassisSpeeds() {
        return ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getHeading());
    }

    public SwerveModulePosition[] getModulePositions() {
        int count = Math.min(4, inputs.drivePositionMeters.length);
        SwerveModulePosition[] positions = new SwerveModulePosition[count];
        for (int i = 0; i < count; i++) {
            positions[i] =
                new SwerveModulePosition(
                    inputs.drivePositionMeters[i],
                    new Rotation2d(inputs.steerPositionRad[i]));
        }
        return positions;
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public void setPose(Pose2d pose) {
        poseEstimator.resetPosition(getGyroYaw(), getModulePositions(), pose);
    }

    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    public void setHeading(Rotation2d heading) {
        poseEstimator.resetPosition(
                getGyroYaw(), getModulePositions(), new Pose2d(getPose().getTranslation(), heading));
    }

    public void zeroHeading() {
        poseEstimator.resetPosition(
                getGyroYaw(), getModulePositions(), new Pose2d(getPose().getTranslation(), new Rotation2d()));
    }

    public Rotation2d getGyroYaw() {
        double sign = Constants.Swerve.GYRO_CCW_POSITIVE ? 1.0 : -1.0;
        return Rotation2d.fromRadians(inputs.gyroYawRad * sign);
    }

    public void resetModulesToAbsolute() {
        io.resetModulesToAbsolute();
    }

    public void bindRobotState(RobotState robotState) {
        this.robotState = robotState;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Swerve", inputs);

        poseEstimator.update(getGyroYaw(), getModulePositions());
        Pose2d odometryOnlyPose = poseEstimator.getEstimatedPosition();
        SmartDashboard.putNumberArray(
            "Swerve Pose (Odometry Only)",
            new double[] {
                odometryOnlyPose.getX(),
                odometryOnlyPose.getY(),
                odometryOnlyPose.getRotation().getDegrees()
            });
        Logger.recordOutput("Swerve/OdometryOnlyPose", odometryOnlyPose);

        int appliedVisionMeasurements = 0;
        if (visionEnabled) {
            for (PoseAndTimestampAndDev poseAndTimestamp : vision.getResults()) {
                double stdDev = poseAndTimestamp.getStdDev();
                poseEstimator.addVisionMeasurement(
                poseAndTimestamp.getPose(),
                poseAndTimestamp.getTimestamp(),
                VecBuilder.fill(stdDev, stdDev, 5.0));
            appliedVisionMeasurements++;
        }
    }

    Pose2d fusedPose = poseEstimator.getEstimatedPosition();
    SmartDashboard.putNumberArray(
            "Swerve Pose (Fused)",
            new double[] {
                fusedPose.getX(),
                fusedPose.getY(),
                fusedPose.getRotation().getDegrees()
            });
    SmartDashboard.putNumberArray(
            "Swerve Pose Estimation",
            new double[] {fusedPose.getX(), fusedPose.getY()});
    SmartDashboard.putNumber("Vision Applied Measurements", appliedVisionMeasurements);

    Logger.recordOutput("Swerve/FusedPose", fusedPose);
    Logger.recordOutput("Swerve/VisionEnabled", visionEnabled);
    Logger.recordOutput("Vision/AppliedMeasurementCount", appliedVisionMeasurements);

    if (robotState != null) {
        robotState.updateFromDrive(getPose(), getFieldRelativeChassisSpeeds());
    }

    Logger.recordOutput("Robot Pose2d", getPose());
    Logger.recordOutput("Gyro angle", getGyroYaw().getDegrees());
    Logger.recordOutput("Swerve/PoseHeadingDeg", getHeading().getDegrees());
    Logger.recordOutput("Swerve/GyroHeadingDeg", getGyroYaw().getDegrees());

    int count = Math.min(4, inputs.steerPositionRad.length);
    for (int i = 0; i < count; i++) {
        Logger.recordOutput("Mod " + i + " CANcoder", inputs.cancoderDegrees[i]);
        Logger.recordOutput("Mod " + i + " Angle", Math.toDegrees(inputs.steerPositionRad[i]));
        Logger.recordOutput("Mod " + i + " Velocity", inputs.driveVelocityMetersPerSec[i]);

        SmartDashboard.putNumber("Mod " + i + " CANcoder", inputs.cancoderDegrees[i]);
        SmartDashboard.putNumber("Mod " + i + " Angle", Math.toDegrees(inputs.steerPositionRad[i]));
        SmartDashboard.putNumber("Mod " + i + " Velocity", inputs.driveVelocityMetersPerSec[i]);

        SmartDashboard.putNumberArray(
            "Module " + i,
            new double[] {
                inputs.cancoderDegrees[i],
                Math.toDegrees(inputs.steerPositionRad[i]),
                inputs.driveVelocityMetersPerSec[i]
            });
    }

    SmartDashboard.putNumber("Gyro angle", getGyroYaw().getDegrees());
    }
}
