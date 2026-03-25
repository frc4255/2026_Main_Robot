package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * Shot model that combines physics-based projectile calculations with a hood angle calibration
 * table, plus velocity-compensated lead for shoot-on-the-move.
 *
 * <p>Only the hood angle is looked up per distance (the design intent for trajectory arc shape).
 * Flywheel RPM and flight time are derived analytically from standard projectile kinematics:
 *
 * <pre>
 *   θ     = hood angle (launch angle above horizontal)
 *   Δh    = target height above shooter exit
 *   d     = horizontal distance to target
 *   g     = 9.81 m/s²
 *
 *   term  = 2·cos²(θ)·(d·tan(θ) − Δh)
 *   v₀    = d · √(g / term)
 *   RPM   = (v₀ / (π · wheel_diameter)) · 60 / efficiency
 *   t     = d / (v₀ · cos(θ))
 * </pre>
 *
 * <p>The single empirical constant {@code FLYWHEEL_EFFICIENCY} absorbs ball compression and
 * energy-transfer losses. Tune it once at a known distance; the physics handles all other ranges.
 */
public class ShotModel {
    /** Immutable shot setpoint container. */
    public record ShotSetpoint(
            Rotation2d turretYaw,
            double hoodDegrees,
            double flywheelRpm,
            double flightTimeSeconds,
            double rangeMeters) {}

    private static final double G = 9.81; // m/s²

    private final InterpolatingTable hoodTable = new InterpolatingTable();

    public ShotModel(Constants.ShotParameters.Entry[] entries) {
        seed(entries);
    }

    private void seed(Constants.ShotParameters.Entry[] entries) {
        for (Constants.ShotParameters.Entry entry : entries) {
            hoodTable.put(entry.distanceMeters(), entry.hoodDegrees());
        }
    }

    /** Number of lead-compensation iterations. Two passes converge well for FRC speeds. */
    private static final int LEAD_ITERATIONS = 2;

    /**
     * Calculate shot setpoints with velocity-compensated lead.
     *
     * <p>The turret yaw is adjusted so the ball arrives where the target will be relative to
     * where the robot will be after flight time. Flywheel RPM is further adjusted for the radial
     * velocity component (closing/opening speed) so exit velocity compensates for robot motion
     * toward or away from the target.
     */
    public ShotSetpoint calculate(
            Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Translation2d targetPosition) {
        Translation2d d0 = targetPosition.minus(robotPose.getTranslation());
        double range = d0.getNorm();

        // Bootstrap flight time for iteration 0
        double tFlight = 0.1;

        // Iteratively refine the virtual target using robot velocity and flight time
        Translation2d compensatedRelative = d0;
        for (int i = 0; i < LEAD_ITERATIONS; i++) {
            Translation2d leadOffset = new Translation2d(
                    fieldRelativeSpeeds.vxMetersPerSecond * tFlight,
                    fieldRelativeSpeeds.vyMetersPerSecond * tFlight);
            compensatedRelative = d0.minus(leadOffset);
            double compensatedRange = compensatedRelative.getNorm();
            double hoodDegBoot = hoodTable.get(compensatedRange);
            double[] physics = computePhysics(compensatedRange, hoodDegBoot);
            tFlight = physics[1];
        }

        double compensatedRange = compensatedRelative.getNorm();
        double hoodDeg = hoodTable.get(compensatedRange);
        double[] physics = computePhysics(compensatedRange, hoodDeg);
        double v0Field = physics[0];
        double tFinal = physics[1];

        // Velocity composition: the ball inherits the robot's velocity when launched.
        // The physics model computes v0Field — the field-relative exit speed needed.
        // The flywheel only needs to provide the difference: v0Robot = v0Field - v_robot·r̂
        // where r̂ is the unit vector along the launch direction (toward the compensated target).
        double v0Robot = v0Field;
        if (compensatedRange > 0.1) {
            double launchX = compensatedRelative.getX() / compensatedRange;
            double launchY = compensatedRelative.getY() / compensatedRange;
            double radialRobotSpeed = fieldRelativeSpeeds.vxMetersPerSecond * launchX
                    + fieldRelativeSpeeds.vyMetersPerSecond * launchY;
            v0Robot = Math.max(0, v0Field - radialRobotSpeed);
        }
        double flywheelRpm = computeRPM(v0Robot);

        double yawFieldRad = Math.atan2(compensatedRelative.getY(), compensatedRelative.getX());
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad);

        Logger.recordOutput("ShotModel/HoodDeg", hoodDeg);
        Logger.recordOutput("ShotModel/FlywheelRPM", flywheelRpm);
        Logger.recordOutput("ShotModel/FlightTimeSec", tFinal);
        Logger.recordOutput("ShotModel/ExitVelocityFieldMPS", v0Field);
        Logger.recordOutput("ShotModel/ExitVelocityRobotMPS", v0Robot);
        Logger.recordOutput("ShotModel/CompensatedRangeM", compensatedRange);

        return new ShotSetpoint(yaw, hoodDeg, flywheelRpm, tFinal, compensatedRange);
    }

    /**
     * Compute exit velocity and flight time from range and hood angle using no-drag projectile
     * kinematics.
     *
     * @return double[] where [0] = v0 (m/s), [1] = flightTime (s)
     */
    private double[] computePhysics(double rangeM, double hoodDeg) {
        double theta = Math.toRadians(hoodDeg);
        double cosTheta = Math.cos(theta);
        double deltaH = Constants.ShotParameters.HUB_HEIGHT_ABOVE_SHOOTER_METERS;

        // term = 2·cos²(θ)·(d·tan(θ) − Δh)
        double term = 2.0 * cosTheta * cosTheta * (rangeM * Math.tan(theta) - deltaH);

        boolean guardActive = term <= 0;
        if (guardActive) {
            // Hood angle is not sufficient to clear the height at this range.
            // Clamp to prevent NaN/infinity; the hood table must be recalibrated.
            term = 1e-6;
        }
        Logger.recordOutput("ShotModel/PhysicsGuardActive", guardActive);

        double v0 = rangeM * Math.sqrt(G / term);
        double flightTime = (cosTheta > 1e-6) ? rangeM / (v0 * cosTheta) : 0.1;

        return new double[]{v0, flightTime};
    }

    /**
     * Convert exit velocity to flywheel RPM using the configured wheel diameter and efficiency.
     */
    private double computeRPM(double v0) {
        double wheelDiameter = Constants.ShotParameters.FLYWHEEL_WHEEL_DIAMETER_METERS;
        double efficiency = Constants.ShotParameters.FLYWHEEL_EFFICIENCY;
        // RPM = (v0 / (π · d)) · 60 / η
        double rpm = (v0 / (Math.PI * wheelDiameter)) * 60.0 / efficiency;
        return Math.max(0, rpm);
    }
}
