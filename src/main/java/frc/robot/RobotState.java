package frc.robot;

import java.util.ArrayDeque;
import java.util.Deque;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.Supervisor.Mode;
import frc.robot.util.ShotModel;
import org.littletonrobotics.junction.Logger;

/**
 * Shared, read-only robot state holder. Drive and vision own writes, while the Supervisor and
 * mechanisms read values to make coordinated decisions.
 */
public class RobotState {
    public enum ShuttleOverride { AUTO, FORCE_HUB, FORCE_SHUTTLE }

    /** Turret aiming outputs: robot-frame goal plus velocity feedforward. */
    public static record TurretControlOutput(
            double goalRobotRad,
            double velocityFeedforwardRadPerSec,
            double fieldSetpointRad,
            double robotRelativeSetpointRad,
            double unwrappedGoalRad,
            double desiredVelocityRadPerSec) {}

    private static final double TURRET_MIN_RAD = 0.0;
    private static final double TURRET_MAX_RAD = Units.degreesToRadians(270.0);
    private static final double TURRET_MARGIN_RAD = Units.degreesToRadians(2.0);
    private static final double TWO_PI = 2.0 * Math.PI;

    private final ShotModel shotModel = new ShotModel(Constants.ShotParameters.SHOT_LOOKUP);
    // Tracks last computed turret field set yaw for visualization
    private double lastTurretFieldSetRad = 0.0;
    private double lastTurretGoalFieldRad = 0.0;
    private boolean turretGoalInitialized = false;
    private int lastTurretWrapK = 0;

    private final Deque<TimedState> history = new ArrayDeque<>();

    private Pose2d latestPose = new Pose2d();
    private ChassisSpeeds fieldRelativeVelocity = new ChassisSpeeds();
    private ShuttleOverride shuttleOverride = ShuttleOverride.AUTO;
    private Translation2d activeTarget = Constants.FieldZones.DEFAULT_HUB_TARGET;
    private Mode supervisorMode = Mode.DONOTHING;

    private static class TimedState {
        final double timestamp;
        final Pose2d pose;
        final ChassisSpeeds velocity;

        TimedState(double timestamp, Pose2d pose, ChassisSpeeds velocity) {
            this.timestamp = timestamp;
            this.pose = pose;
            this.velocity = velocity;
        }
    }

    public RobotState() {}

    public void updateFromDrive(Pose2d pose, ChassisSpeeds chassisSpeeds) {
        latestPose = pose;
        fieldRelativeVelocity = chassisSpeeds;

        double now = Timer.getFPGATimestamp();
        history.addLast(new TimedState(now, pose, chassisSpeeds));
        // Keep ~1s of history for latency compensation
        while (!history.isEmpty() && now - history.peekFirst().timestamp > 1.0) {
            history.removeFirst();
        }

        updateTargetForPose(pose);

        ShotModel.ShotSetpoint shot = shotModel.calculate(latestPose, fieldRelativeVelocity, activeTarget);
        Logger.recordOutput("ShotModel/TurretYawDeg", shot.turretYaw().getDegrees());
        Logger.recordOutput("ShotModel/HoodDeg", shot.hoodDegrees());
        Logger.recordOutput("ShotModel/FlywheelRPM", shot.flywheelRpm());
        Logger.recordOutput("ShotModel/RangeMeters", shot.rangeMeters());

        // Ghost line visualization: target vector and turret setpoint vector in field frame
        double ghostLength = 2.0; // meters
        double targetYawRad = Math.atan2(
                activeTarget.getY() - latestPose.getY(),
                activeTarget.getX() - latestPose.getX());

        double turretSetFieldRad = lastTurretFieldSetRad;

        Translation2d targetLineEnd = latestPose.getTranslation().plus(
                new Translation2d(ghostLength, new Rotation2d(targetYawRad)));
        Translation2d turretLineEnd = latestPose.getTranslation().plus(
                new Translation2d(ghostLength, new Rotation2d(turretSetFieldRad)));

        Logger.recordOutput("Debug/GhostPose",
                new Pose2d[] {
                        latestPose,
                        new Pose2d(targetLineEnd, new Rotation2d(targetYawRad)),
                        new Pose2d(turretLineEnd, new Rotation2d(turretSetFieldRad))
                });
        Logger.recordOutput("Debug/GhostAngles",
                new double[] {targetYawRad, turretSetFieldRad});
    }

    private void updateTargetForPose(Pose2d pose) {
        if (shuttleOverride == ShuttleOverride.FORCE_HUB) {
            activeTarget = Constants.FieldZones.DEFAULT_HUB_TARGET;
            return;
        }
        if (shuttleOverride == ShuttleOverride.FORCE_SHUTTLE) {
            activeTarget = Constants.FieldZones.SHUTTLE_TARGET;
            return;
        }

        if (pose.getX() > Constants.FieldZones.NEUTRAL_ZONE_MAX_X_METERS) {
            activeTarget = Constants.FieldZones.DEFAULT_HUB_TARGET;
        } else {
            activeTarget = Constants.FieldZones.SHUTTLE_TARGET;
        }
    }

    public Pose2d getLatestPose() {
        return latestPose;
    }

    public Translation2d getActiveTarget() {
        return activeTarget;
    }

    public ShotModel.ShotSetpoint getShotSetpoint() {
        return shotModel.calculate(latestPose, fieldRelativeVelocity, activeTarget);
    }

    /**
     * Compute turret aiming goal and velocity feedforward following the field-relative spec.
     *
     * <p>The returned goal is robot-relative (turret frame) and unwrapped, clamped to the mechanical
     * limits. Velocity feedforward compensates for robot yaw rate so the turret stays pointed in the
     * field frame while the chassis rotates. Clamping/unwrapping is anchored in field frame so the
     * effective zero follows chassis rotation.
     */
    public TurretControlOutput calculateTurretControl(
            Rotation2d robotHeading,
            double robotAngularRateRadPerSec,
            double turretCurrentRad,
            double turretVelocityRadPerSec,
            double dtSeconds) {
        ShotModel.ShotSetpoint shot = getShotSetpoint();
        double offsetRad = Math.toRadians(Constants.ShotParameters.TURRET_SETPOINT_OFFSET_DEG);
        double headingSign = Constants.ShotParameters.TURRET_HEADING_SIGN;
        double goalFieldRad = shot.turretYaw().getRadians();
        double robotHeadingRad = robotHeading.getRadians() * headingSign;
        double robotOmega = robotAngularRateRadPerSec * headingSign;

        // Robot-frame target bearing, unwrapped to preserve continuity with accumulated heading.
        double robotRelativeSetpoint = goalFieldRad - robotHeadingRad + offsetRad;

        if (!turretGoalInitialized) {
            lastTurretGoalFieldRad = turretCurrentRad - offsetRad + robotHeadingRad;
            turretGoalInitialized = true;
        }

        double min = Math.max(TURRET_MIN_RAD, ShooterConstants.Turret.MIN_ANGLE_RAD) + TURRET_MARGIN_RAD;
        double max = Math.min(TURRET_MAX_RAD, ShooterConstants.Turret.MAX_ANGLE_RAD) - TURRET_MARGIN_RAD;
        boolean foundInRange = false;
        int selectedK = lastTurretWrapK;
        double bestCandidate = robotRelativeSetpoint + selectedK * TWO_PI;
        double bestError = Double.POSITIVE_INFINITY;

        // First, search for candidates inside the legal window. If none exist, fall back to the
        // closest candidate regardless of range, then clamp.
        for (int k = -3; k <= 3; k++) {
            double candidate = robotRelativeSetpoint + k * TWO_PI;
            double err = Math.abs(candidate - turretCurrentRad);
            boolean inRange = candidate >= min && candidate <= max;

            if (inRange) {
                if (!foundInRange || err < bestError - 1e-9 || (Math.abs(err - bestError) < 1e-9 && k == lastTurretWrapK)) {
                    foundInRange = true;
                    bestError = err;
                    bestCandidate = candidate;
                    selectedK = k;
                }
            } else if (!foundInRange && err < bestError) {
                bestError = err;
                bestCandidate = candidate;
                selectedK = k;
            }
        }

        lastTurretWrapK = selectedK;

        double bestRobot = MathUtil.clamp(bestCandidate, min, max);
        double unwrappedField = bestCandidate - offsetRad + robotHeadingRad;
        double bestField = bestRobot - offsetRad + robotHeadingRad;

        double safeDt = dtSeconds > 1e-6 && dtSeconds < 0.5 ? dtSeconds : 0.02;
        double rawFieldVel = (bestField - lastTurretGoalFieldRad) / safeDt;
        double desiredFieldVel = MathUtil.clamp(
                rawFieldVel,
                -ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC,
                ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC);
        double compensatedVel = desiredFieldVel - robotOmega;

        // Field-frame yaw of the commanded setpoint (for visualization)
        double turretSetFieldRad = MathUtil.angleModulus(bestField);
        lastTurretFieldSetRad = turretSetFieldRad;
        lastTurretGoalFieldRad = bestField;

        Logger.recordOutput("Turret/GoalFieldRad", goalFieldRad);
        Logger.recordOutput("Turret/RobotHeadingRad", robotHeadingRad);
        Logger.recordOutput("Turret/RobotRelSetpointRad", robotRelativeSetpoint);
        Logger.recordOutput("Turret/UnwrappedCandidateRad", bestCandidate);
        Logger.recordOutput("Turret/ClampedGoalRad", bestRobot);
        Logger.recordOutput("Turret/SelectedWrapK", selectedK);
        Logger.recordOutput("Turret/DesiredFieldVelRadPerSec", desiredFieldVel);
        Logger.recordOutput("Turret/RobotOmegaRadPerSec", robotOmega);
        Logger.recordOutput("Turret/CompensatedVelRadPerSec", compensatedVel);
        Logger.recordOutput("Turret/MeasPositionRad", turretCurrentRad);
        Logger.recordOutput("Turret/MeasVelocityRadPerSec", turretVelocityRadPerSec);
        Logger.recordOutput("Turret/SetFieldRad", turretSetFieldRad);

        return new TurretControlOutput(
                bestRobot,
                compensatedVel,
                turretSetFieldRad,
                robotRelativeSetpoint,
                unwrappedField,
                desiredFieldVel);
    }

    public void resetTurretGoal(double turretCurrentRad, Rotation2d robotHeading) {
        double offsetRad = Math.toRadians(Constants.ShotParameters.TURRET_SETPOINT_OFFSET_DEG);
        double headingSign = Constants.ShotParameters.TURRET_HEADING_SIGN;
        lastTurretGoalFieldRad = turretCurrentRad - offsetRad + robotHeading.getRadians() * headingSign;
        turretGoalInitialized = true;
        lastTurretWrapK = 0;
    }

    public void setSupervisorMode(Mode mode) {
        supervisorMode = mode;
    }

    public Mode getSupervisorMode() {
        return supervisorMode;
    }

    public double getDistanceToTarget() {
        return activeTarget.getDistance(latestPose.getTranslation());
    }

    public Rotation2d getLastTurretFieldSetpoint() {
        return Rotation2d.fromRadians(lastTurretFieldSetRad);
    }

    public ChassisSpeeds getFieldRelativeVelocity() {
        return fieldRelativeVelocity;
    }

    public Rotation2d getCompensatedTurretAngle() {
        return getShotSetpoint().turretYaw();
    }

    public double getHoodAngleDeg() {
        return getShotSetpoint().hoodDegrees();
    }

    public double getShooterRPM() {
        return getShotSetpoint().flywheelRpm();
    }

    public boolean isInScoringRange() {
        return getDistanceToTarget() <= Constants.ShotParameters.MAX_RANGE_METERS;
    }

    public boolean isInNeutralZone() {
        return latestPose.getX() <= Constants.FieldZones.NEUTRAL_ZONE_MAX_X_METERS;
    }

    /** Returns true when the robot is under the trench run and the hood must be stowed to avoid shearing. */
    public boolean isNearTrench() {
        double x = latestPose.getX();
        return x >= Constants.FieldZones.TRENCH_MIN_X_METERS
                && x <= Constants.FieldZones.TRENCH_MAX_X_METERS;
    }

    public void cycleShuttleOverride() {
        switch (shuttleOverride) {
            case AUTO -> shuttleOverride = ShuttleOverride.FORCE_HUB;
            case FORCE_HUB -> shuttleOverride = ShuttleOverride.FORCE_SHUTTLE;
            case FORCE_SHUTTLE -> shuttleOverride = ShuttleOverride.AUTO;
        }
    }

    public ShuttleOverride getShuttleOverride() {
        return shuttleOverride;
    }

    public void setShuttleOverride(ShuttleOverride override) {
        shuttleOverride = override;
    }
}
