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
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.lib.util.FlippingUtil;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;
import frc.robot.Supervisor.Mode;
import frc.robot.util.ShotModel;
import org.littletonrobotics.junction.Logger;

/**
 * Shared, read-only robot state holder. Drive and vision own writes, while the Supervisor and
 * mechanisms read values to make coordinated decisions.
 */
public class RobotState {
    public enum ShuttleOverride { AUTO, FORCE_HUB, FORCE_SHUTTLE }

    /** Turret aiming outputs: robot-frame goal and related diagnostics. */
    public static record TurretControlOutput(
            double goalRobotRad,
            double fieldSetpointRad,
            double robotRelativeSetpointRad) {}

    private static final double TURRET_MARGIN_RAD = Units.degreesToRadians(2.0);
    private static final double TWO_PI = 2.0 * Math.PI;

    private final ShotModel shotModel = new ShotModel(Constants.ShotParameters.SHOT_LOOKUP);
    // Tracks last computed turret field set yaw for visualization
    private double lastTurretFieldSetRad = 0.0;
    private boolean turretGoalInitialized = false;
    private int lastTurretWrapK = 0;

    private final Deque<TimedState> history = new ArrayDeque<>();

    private Pose2d latestPose = new Pose2d();
    private ChassisSpeeds fieldRelativeVelocity = new ChassisSpeeds();
    private ShuttleOverride shuttleOverride = ShuttleOverride.AUTO;
    private Translation2d activeTarget = Constants.FieldZones.DEFAULT_HUB_TARGET;
    private Mode supervisorMode = Mode.DONOTHING;
    private boolean shuttleActive = false;
    private boolean shuttleBlocked = false;
    private String activeAimTargetName = "HUB";

    // LED priority flags — written by Supervisor and safety commands, read by UpdateLEDState
    private boolean flywheelReady = false;
    private boolean lowBattery = false;
    private boolean motorFault = false;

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

        ShotModel.ShotSetpoint shot = getShotSetpoint();
        Logger.recordOutput("ShotModel/TurretYawDeg", shot.turretYaw().getDegrees());
        Logger.recordOutput("ShotModel/HoodDeg", shot.hoodDegrees());
        Logger.recordOutput("ShotModel/FlywheelRPM", shot.flywheelRpm());
        Logger.recordOutput("ShotModel/RangeMeters", shot.rangeMeters());
        Logger.recordOutput("Turret/ActiveAimPose", new Pose2d(activeTarget, shot.turretYaw()));
        Logger.recordOutput("Turret/AimTarget", activeAimTargetName);
        SmartDashboard.putNumber("Tuning/ShotRangeMeters", shot.rangeMeters());

        // Zone telemetry
        String currentZone = isNearTrench() ? "TRENCH" : isInNeutralZone() ? "NEUTRAL" : "ALLIANCE";
        Logger.recordOutput("FieldZones/CurrentZone", currentZone);
        Logger.recordOutput("FieldZones/InNeutralZone", isInNeutralZone());
        Logger.recordOutput("FieldZones/NearTrench", isNearTrench());
        Logger.recordOutput("FieldZones/ShuttleActive", isShuttleActive());
        Logger.recordOutput("FieldZones/InScoringRange", isInScoringRange());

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

    /** Get the alliance-correct hub target. */
    private Translation2d getAllianceHubTarget() {
        return FlippingUtil.applyForAlliance(Constants.FieldZones.DEFAULT_HUB_TARGET);
    }

    /**
     * Pick the best shuttle target, accounting for hub occlusion.
     * Tries the default target first; if the hub blocks it, tries the alternate.
     * Returns null if both are blocked.
     */
    /** Picks the best unblocked shuttle target. Sets {@link #activeAimTargetName} as a side effect. Returns null if both blocked. */
    private Translation2d pickShuttleTarget(Translation2d robotPos) {
        Translation2d hubCenter = getAllianceHubTarget();
        double occlusionRadius = Constants.FieldZones.HUB_OCCLUSION_RADIUS_METERS;

        Translation2d primary = FlippingUtil.applyForAlliance(Constants.FieldZones.SHUTTLE_DEFAULT);
        Translation2d alt = FlippingUtil.applyForAlliance(Constants.FieldZones.SHUTTLE_ALT);

        if (!isLineBlockedByHub(robotPos, primary, hubCenter, occlusionRadius)) {
            activeAimTargetName = "SHUTTLE_DEFAULT";
            return primary;
        }
        if (!isLineBlockedByHub(robotPos, alt, hubCenter, occlusionRadius)) {
            activeAimTargetName = "SHUTTLE_ALT";
            return alt;
        }
        activeAimTargetName = "HUB"; // both shuttle targets blocked, will fall back to hub
        return null;
    }

    /**
     * Returns true if the line segment from {@code from} to {@code to} passes within
     * {@code radius} of {@code hubCenter} — i.e. the hub blocks the shot.
     *
     * <p>The circle is the hub's cross-sectional footprint used for line-of-sight testing.
     * The resulting blocked zone is NOT circular — for any fixed shuttle target, the set of
     * robot positions where this returns true forms a triangular wedge behind the hub
     * (between the hub and the target), which matches the physical shadow geometry.
     */
    private static boolean isLineBlockedByHub(
            Translation2d from, Translation2d to, Translation2d hubCenter, double radius) {
        // Vector from 'from' to 'to'
        double dx = to.getX() - from.getX();
        double dy = to.getY() - from.getY();
        double segLenSq = dx * dx + dy * dy;
        if (segLenSq < 1e-9) return false;

        // Project hub center onto the line segment
        double fx = hubCenter.getX() - from.getX();
        double fy = hubCenter.getY() - from.getY();
        double t = (fx * dx + fy * dy) / segLenSq;
        t = Math.max(0, Math.min(1, t)); // clamp to segment

        double closestX = from.getX() + t * dx;
        double closestY = from.getY() + t * dy;
        double distSq = (hubCenter.getX() - closestX) * (hubCenter.getX() - closestX)
                + (hubCenter.getY() - closestY) * (hubCenter.getY() - closestY);
        return distSq < radius * radius;
    }

    private void updateTargetForPose(Pose2d pose) {
        // Tuning-mode dashboard override takes highest priority.
        if (TuningManager.isTuningMode()) {
            int override = (int) Math.round(TuningManager.TURRET_TARGET_OVERRIDE.get());
            if (override == 1) {
                activeTarget = getAllianceHubTarget();
                activeAimTargetName = "HUB";
                shuttleActive = false;
                shuttleBlocked = false;
                Logger.recordOutput("RobotState/TargetOverride", "TUNING_HUB");
                return;
            } else if (override == 2) {
                Translation2d shuttle = pickShuttleTarget(pose.getTranslation());
                if (shuttle != null) {
                    activeTarget = shuttle;
                    shuttleActive = true;
                    shuttleBlocked = false;
                } else {
                    shuttleActive = true;
                    shuttleBlocked = true;
                }
                Logger.recordOutput("RobotState/TargetOverride", "TUNING_SHUTTLE");
                return;
            }
        }

        if (shuttleOverride == ShuttleOverride.FORCE_HUB) {
            activeTarget = getAllianceHubTarget();
            activeAimTargetName = "HUB";
            shuttleActive = false;
            shuttleBlocked = false;
            Logger.recordOutput("RobotState/TargetOverride", "FORCE_HUB");
            return;
        }
        if (shuttleOverride == ShuttleOverride.FORCE_SHUTTLE) {
            Translation2d shuttle = pickShuttleTarget(pose.getTranslation());
            if (shuttle != null) {
                activeTarget = shuttle;
                shuttleActive = true;
                shuttleBlocked = false;
            } else {
                shuttleActive = true;
                shuttleBlocked = true;
            }
            Logger.recordOutput("RobotState/TargetOverride", "FORCE_SHUTTLE");
            return;
        }

        // Auto mode: use field position to decide hub vs shuttle.
        // Alliance zone (aim hub): blue x <= threshold, red x >= FIELD_LENGTH - threshold.
        // Neutral zone (aim shuttle): blue x > threshold, red x < FIELD_LENGTH - threshold.
        double neutralZoneThreshold = Constants.FieldZones.NEUTRAL_ZONE_MAX_X_METERS;
        boolean inAllianceZone;
        if (FlippingUtil.isRedAlliance()) {
            inAllianceZone = pose.getX() >= (FieldLayout.FIELD_LENGTH - neutralZoneThreshold);
        } else {
            inAllianceZone = pose.getX() <= neutralZoneThreshold;
        }

        if (inAllianceZone) {
            activeTarget = getAllianceHubTarget();
            activeAimTargetName = "HUB";
            shuttleActive = false;
            shuttleBlocked = false;
            Logger.recordOutput("RobotState/TargetOverride", "AUTO_HUB");
        } else {
            Translation2d shuttle = pickShuttleTarget(pose.getTranslation());
            if (shuttle != null) {
                activeTarget = shuttle;
                shuttleActive = true;
                shuttleBlocked = false;
                Logger.recordOutput("RobotState/TargetOverride", "AUTO_SHUTTLE");
            } else {
                // Both shuttle targets blocked by hub — fall back to hub
                activeTarget = getAllianceHubTarget();
                shuttleActive = true;
                shuttleBlocked = true;
                Logger.recordOutput("RobotState/TargetOverride", "AUTO_SHUTTLE_BLOCKED");
            }
        }
    }

    public Pose2d getLatestPose() {
        return latestPose;
    }

    public Translation2d getActiveTarget() {
        return activeTarget;
    }

    public ShotModel.ShotSetpoint getShotSetpoint() {
        return shotModel.calculate(latestPose, activeTarget);
    }

    /**
     * Compute turret aiming goal from interpolation-table yaw only.
     *
     * <p>No chassis-velocity or angular-rate compensation is applied.
     */
    public TurretControlOutput calculateTurretControl(
            Rotation2d robotHeading,
            double turretCurrentRad) {
        ShotModel.ShotSetpoint shot = getShotSetpoint();
        Rotation2d goalField = shot.turretYaw();
        double goalFieldRad = goalField.getRadians();
        double robotHeadingRad = robotHeading.getRadians();

        // Convert field-relative goal to robot-relative. This gives a wrapped result in (-pi, pi].
        Rotation2d robotRelative = goalField.relativeTo(robotHeading);
        double robotRelativeWrapped = robotRelative.getRadians();

        if (!turretGoalInitialized) {
            turretGoalInitialized = true;
            lastTurretWrapK = 0;
        }

        double min = ShooterConstants.Turret.MIN_ANGLE_RAD + TURRET_MARGIN_RAD;
        double max = ShooterConstants.Turret.MAX_ANGLE_RAD - TURRET_MARGIN_RAD;
        boolean foundInRange = false;
        int selectedK = lastTurretWrapK;
        double bestCandidate = robotRelativeWrapped + selectedK * TWO_PI;
        double bestError = Double.POSITIVE_INFINITY;

        // Pick the nearest unwrapped candidate that is still within turret limits.
        for (int k = -3; k <= 3; k++) {
            double candidate = robotRelativeWrapped + k * TWO_PI;
            double err = Math.abs(candidate - turretCurrentRad);
            boolean inRange = candidate >= min && candidate <= max;

            if (inRange) {
                if (!foundInRange || err < bestError - 1e-9
                        || (Math.abs(err - bestError) < 1e-9 && k == lastTurretWrapK)) {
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
        double bestField = bestRobot + robotHeadingRad;

        // Field-frame yaw of the commanded setpoint (for visualization)
        double turretSetFieldRad = MathUtil.angleModulus(bestField);
        lastTurretFieldSetRad = turretSetFieldRad;

        Logger.recordOutput("Turret/GoalFieldRad", goalFieldRad);
        Logger.recordOutput("Turret/RobotHeadingRad", robotHeadingRad);
        Logger.recordOutput("Turret/RobotRelWrappedRad", robotRelativeWrapped);
        Logger.recordOutput("Turret/UnwrappedCandidateRad", bestCandidate);
        Logger.recordOutput("Turret/ClampedGoalRad", bestRobot);
        Logger.recordOutput("Turret/SelectedWrapK", selectedK);
        Logger.recordOutput("Turret/SetFieldRad", turretSetFieldRad);

        return new TurretControlOutput(
                bestRobot,
                turretSetFieldRad,
                robotRelativeWrapped);
    }

    public void resetTurretGoal(double turretCurrentRad, Rotation2d robotHeading) {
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
        if (shuttleActive && !shuttleBlocked) {
            return Constants.FieldZones.SHUTTLE_HOOD_DEGREES;
        }
        return getShotSetpoint().hoodDegrees();
    }

    public double getShooterRPM() {
        if (shuttleActive && !shuttleBlocked) {
            return Constants.FieldZones.SHUTTLE_RPM;
        }
        return getShotSetpoint().flywheelRpm();
    }

    /** True when shuttling and both targets are blocked by the hub. */
    public boolean isShuttleBlocked() {
        return shuttleActive && shuttleBlocked;
    }

    /** True when the robot is in shuttle mode (not aiming at hub). */
    public boolean isShuttleActive() {
        return shuttleActive;
    }

    public boolean isInScoringRange() {
        return getDistanceToTarget() <= Constants.ShotParameters.MAX_RANGE_METERS;
    }

    public boolean isInNeutralZone() {
        double threshold = Constants.FieldZones.NEUTRAL_ZONE_MAX_X_METERS;
        if (FlippingUtil.isRedAlliance()) {
            // Red alliance zone is the right side (high X); neutral is the left/center portion
            return latestPose.getX() < (FieldLayout.FIELD_LENGTH - threshold);
        }
        // Blue alliance zone is the left side (low X); neutral is the center/right portion
        return latestPose.getX() > threshold;
    }

    /** Returns true when the robot is under the trench run and the hood must be stowed to avoid shearing. */
    public boolean isNearTrench() {
        double x = latestPose.getX();
        double trenchMinX = Constants.FieldZones.TRENCH_MIN_X_METERS;
        double trenchMaxX = Constants.FieldZones.TRENCH_MAX_X_METERS;
        if (FlippingUtil.isRedAlliance()) {
            trenchMinX = FlippingUtil.flipX(Constants.FieldZones.TRENCH_MAX_X_METERS);
            trenchMaxX = FlippingUtil.flipX(Constants.FieldZones.TRENCH_MIN_X_METERS);
        }
        return x >= trenchMinX && x <= trenchMaxX;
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

    public void setFlywheelReady(boolean ready) { flywheelReady = ready; }
    public boolean isFlywheelReady() { return flywheelReady; }

    public void setLowBattery(boolean low) { lowBattery = low; }
    public boolean isLowBattery() { return lowBattery; }

    public void setMotorFault(boolean fault) { motorFault = fault; }
    public boolean isMotorFault() { return motorFault; }
}
