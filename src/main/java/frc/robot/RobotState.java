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
import frc.robot.util.VectorAdditionShootOnTheFly;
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

    private static final double TURRET_MARGIN_RAD = Units.degreesToRadians(2.0);
    /** Base anticipation distance: start wrapping when this close to a soft limit. */
    private static final double WRAP_ANTICIPATION_RAD = Units.degreesToRadians(30.0);
    /** Minimum robot angular rate (rad/s) to consider the goal as "moving toward a limit". */
    private static final double WRAP_OMEGA_THRESHOLD = 0.1;
    /** Seconds of rotation to look ahead when scaling the anticipation window. */
    private static final double ANTICIPATION_TIME_HORIZON_SEC = 1.0;
    /** Cap on the dynamic anticipation window to prevent premature wraps at low speeds. */
    private static final double MAX_ANTICIPATION_RAD = Units.degreesToRadians(90.0);
    private static final double TWO_PI = 2.0 * Math.PI;

    private final ShotModel shotModel = new ShotModel(Constants.ShotParameters.SHOT_LOOKUP);
    private final VectorAdditionShootOnTheFly vectorAdditionShootOnTheFly =
            new VectorAdditionShootOnTheFly();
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
        ShotModel.ShotSetpoint baseShot = shotModel.calculate(latestPose, fieldRelativeVelocity, activeTarget);

        boolean useVectorAddition =
                TuningManager.SHOOT_USE_VECTOR_ADDITION_COMPENSATION.get() > 0.5;
        Logger.recordOutput("ShotModel/VectorAdditionEnabled", useVectorAddition);
        if (!useVectorAddition) {
            Logger.recordOutput("ShotModel/VectorAdditionStatus", "DISABLED");
            Logger.recordOutput("ShotModel/VectorAdditionApplied", false);
            return baseShot;
        }

        VectorAdditionShootOnTheFly.Solution solution = vectorAdditionShootOnTheFly.solve(
                latestPose,
                fieldRelativeVelocity,
                activeTarget,
                Math.toRadians(baseShot.hoodDegrees()),
                baseShot.flywheelRpm());

        Logger.recordOutput("ShotModel/VectorAdditionStatus", solution.status().name());
        Logger.recordOutput("ShotModel/VectorAdditionApplied", solution.solved());
        Logger.recordOutput("ShotModel/VectorAdditionYawDeg", solution.shooterYawField().getDegrees());
        Logger.recordOutput("ShotModel/VectorAdditionFlywheelRPM", solution.shooterRpm());
        Logger.recordOutput("ShotModel/VectorAdditionYawDeltaDeg",
                solution.shooterYawField().minus(baseShot.turretYaw()).getDegrees());
        Logger.recordOutput("ShotModel/VectorAdditionRpmDelta",
                solution.shooterRpm() - baseShot.flywheelRpm());

        if (!solution.solved()) {
            return baseShot;
        }

        return new ShotModel.ShotSetpoint(
                solution.shooterYawField(),
                baseShot.hoodDegrees(),
                solution.shooterRpm(),
                baseShot.flightTimeSeconds(),
                baseShot.rangeMeters());
    }

    /**
     * Compute turret aiming goal and velocity feedforward.
     *
     * <p>Uses {@code Rotation2d.relativeTo()} for the field→robot frame conversion (type-safe,
     * handles wrapping), then unwraps via a k×2π candidate search to map into the turret's
     * accumulating encoder space. Velocity feedforward compensates for robot yaw rate so the turret
     * stays pointed in the field frame while the chassis rotates.
     */
    public TurretControlOutput calculateTurretControl(
            Rotation2d robotHeading,
            double robotAngularRateRadPerSec,
            double turretCurrentRad,
            double turretVelocityRadPerSec,
            double dtSeconds) {
        ShotModel.ShotSetpoint shot = getShotSetpoint();
        Rotation2d goalField = shot.turretYaw();
        double goalFieldRad = goalField.getRadians();
        double robotHeadingRad = robotHeading.getRadians();

        // Convert field-relative goal to robot-relative using Rotation2d.relativeTo().
        // This gives a correctly wrapped result in (-π, π].
        Rotation2d robotRelative = goalField.relativeTo(robotHeading);
        double robotRelativeWrapped = robotRelative.getRadians();

        if (!turretGoalInitialized) {
            lastTurretGoalFieldRad = turretCurrentRad + robotHeadingRad;
            turretGoalInitialized = true;
        }

        double min = ShooterConstants.Turret.MIN_ANGLE_RAD + TURRET_MARGIN_RAD;
        double max = ShooterConstants.Turret.MAX_ANGLE_RAD - TURRET_MARGIN_RAD;
        boolean foundInRange = false;
        int selectedK = lastTurretWrapK;
        double bestCandidate = robotRelativeWrapped + selectedK * TWO_PI;
        double bestError = Double.POSITIVE_INFINITY;

        // Unwrap: search for the k×2π offset that places the candidate closest to the current
        // turret position while staying within the mechanical soft limits if possible.
        for (int k = -3; k <= 3; k++) {
            double candidate = robotRelativeWrapped + k * TWO_PI;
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

        // Anticipatory wrap: if the goal is near a soft limit and the robot's rotation
        // will push it past the limit soon, preemptively switch to the candidate on the
        // other side. The anticipation window scales with rotation speed — faster rotation
        // triggers the wrap earlier so the turret has more time to complete the slew.
        //
        // Only trigger when the turret is near its current goal (not mid-wrap already).
        boolean preemptiveWrap = false;
        double dynamicAnticipation = Math.min(
                WRAP_ANTICIPATION_RAD
                        + Math.abs(robotAngularRateRadPerSec) * ANTICIPATION_TIME_HORIZON_SEC,
                MAX_ANTICIPATION_RAD);
        boolean turretNearGoal = Math.abs(bestCandidate - turretCurrentRad) < dynamicAnticipation;
        if (foundInRange && turretNearGoal) {
            // Robot rotating CCW (+ω) makes the robot-relative goal decrease (move toward min).
            // Robot rotating CW (−ω) makes the robot-relative goal increase (move toward max).
            double distToMin = bestCandidate - min;
            double distToMax = max - bestCandidate;
            boolean approachingMin = robotAngularRateRadPerSec > WRAP_OMEGA_THRESHOLD
                    && distToMin < dynamicAnticipation && distToMin > 0;
            boolean approachingMax = robotAngularRateRadPerSec < -WRAP_OMEGA_THRESHOLD
                    && distToMax < dynamicAnticipation && distToMax > 0;

            if (approachingMin || approachingMax) {
                // Find the best alternative in-range candidate (different k)
                for (int k = -3; k <= 3; k++) {
                    if (k == selectedK) continue;
                    double candidate = robotRelativeWrapped + k * TWO_PI;
                    if (candidate >= min && candidate <= max) {
                        bestCandidate = candidate;
                        selectedK = k;
                        preemptiveWrap = true;
                        break; // there's at most one other in-range candidate
                    }
                }
            }
        }

        // Predictive wrap: if a wrap was triggered (preemptive or reactive) and the slew
        // distance is large (>180°), predict where the goal will be when the turret arrives
        // and aim there instead. This avoids arriving on the other side only to find the
        // goal has shifted 100°+ during the slew.
        double slewDistance = Math.abs(bestCandidate - turretCurrentRad);
        boolean wrapPredicted = false;
        if (slewDistance > Math.PI) {
            double slewTime = estimateSlewTime(slewDistance);
            double predictedHeadingRad = robotHeadingRad + robotAngularRateRadPerSec * slewTime;
            Rotation2d predictedRelative = goalField.relativeTo(
                    Rotation2d.fromRadians(predictedHeadingRad));
            double predictedWrapped = predictedRelative.getRadians();

            // Re-run k×2π search with the predicted angle, looking for a candidate
            // on the destination side (far from current turret position).
            for (int k = -3; k <= 3; k++) {
                double candidate = predictedWrapped + k * TWO_PI;
                if (candidate < min || candidate > max) continue;
                // Accept if it's on the far side (the wrap destination)
                if (Math.abs(candidate - turretCurrentRad) > Math.PI) {
                    bestCandidate = candidate;
                    selectedK = k;
                    wrapPredicted = true;
                    break;
                }
            }
        }

        lastTurretWrapK = selectedK;

        double bestRobot = MathUtil.clamp(bestCandidate, min, max);
        double unwrappedField = bestCandidate + robotHeadingRad;
        double bestField = bestRobot + robotHeadingRad;

        double safeDt = dtSeconds > 1e-6 && dtSeconds < 0.5 ? dtSeconds : 0.02;
        double rawFieldVel = (bestField - lastTurretGoalFieldRad) / safeDt;
        double desiredFieldVel = MathUtil.clamp(
                rawFieldVel,
                -ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC,
                ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC);
        // Robot rotates CCW at +ω → turret must rotate CW at -ω relative to robot to hold field heading.
        double compensatedVel = desiredFieldVel - robotAngularRateRadPerSec;

        // Field-frame yaw of the commanded setpoint (for visualization)
        double turretSetFieldRad = MathUtil.angleModulus(bestField);
        lastTurretFieldSetRad = turretSetFieldRad;
        lastTurretGoalFieldRad = bestField;

        Logger.recordOutput("Turret/GoalFieldRad", goalFieldRad);
        Logger.recordOutput("Turret/RobotHeadingRad", robotHeadingRad);
        Logger.recordOutput("Turret/RobotRelWrappedRad", robotRelativeWrapped);
        Logger.recordOutput("Turret/UnwrappedCandidateRad", bestCandidate);
        Logger.recordOutput("Turret/ClampedGoalRad", bestRobot);
        Logger.recordOutput("Turret/SelectedWrapK", selectedK);
        Logger.recordOutput("Turret/PreemptiveWrap", preemptiveWrap);
        Logger.recordOutput("Turret/WrapPredicted", wrapPredicted);
        Logger.recordOutput("Turret/DynamicAnticipationDeg", Math.toDegrees(dynamicAnticipation));
        Logger.recordOutput("Turret/DesiredFieldVelRadPerSec", desiredFieldVel);
        Logger.recordOutput("Turret/RobotOmegaRadPerSec", robotAngularRateRadPerSec);
        Logger.recordOutput("Turret/CompensatedVelRadPerSec", compensatedVel);
        Logger.recordOutput("Turret/MeasPositionRad", turretCurrentRad);
        Logger.recordOutput("Turret/MeasVelocityRadPerSec", turretVelocityRadPerSec);
        Logger.recordOutput("Turret/SetFieldRad", turretSetFieldRad);

        return new TurretControlOutput(
                bestRobot,
                compensatedVel,
                turretSetFieldRad,
                robotRelativeWrapped,
                unwrappedField,
                desiredFieldVel);
    }

    /**
     * Estimate the time for a trapezoidal profile to cover the given distance.
     * Uses the turret's configured max velocity and acceleration.
     */
    private static double estimateSlewTime(double distanceRad) {
        double v = ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC;
        double a = ShooterConstants.Turret.TURRET_MAX_ACCELERATION_RAD_PER_SEC_SQ;
        double dCruise = v * v / a; // distance at which the profile transitions from triangle to trapezoid
        if (distanceRad > dCruise) {
            return distanceRad / v + v / a; // trapezoidal: cruise phase + accel/decel
        } else {
            return 2.0 * Math.sqrt(distanceRad / a); // triangle: all accel + decel
        }
    }

    public void resetTurretGoal(double turretCurrentRad, Rotation2d robotHeading) {
        lastTurretGoalFieldRad = turretCurrentRad + robotHeading.getRadians();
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
