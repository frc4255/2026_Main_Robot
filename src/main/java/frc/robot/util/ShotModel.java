package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;

/**
 * Shot model that combines a simple physics-based lead with distance-based calibration tables.
 * Given the robot pose, field-relative velocity, and target position, it outputs turret yaw,
 * hood angle, flywheel RPM, and flight time estimates. Tables provide the calibration while the
 * velocity lead keeps the turret on target while driving.
 */
public class ShotModel {
    /** Immutable shot setpoint container. */
    public record ShotSetpoint(
            Rotation2d turretYaw,
            double hoodDegrees,
            double flywheelRpm,
            double flightTimeSeconds,
            double rangeMeters) {}

    private final InterpolatingTable hoodTable = new InterpolatingTable();
    private final InterpolatingTable rpmTable = new InterpolatingTable();
    private final InterpolatingTable flightTimeTable = new InterpolatingTable();
    private final InterpolatingTable yawBiasTable = new InterpolatingTable();

    private final double defaultFlightTimeSeconds;

    public ShotModel(Constants.ShotParameters.Entry[] entries) {
        this(entries, 0.05);
    }

    public ShotModel(Constants.ShotParameters.Entry[] entries, double defaultFlightTimeSeconds) {
        this.defaultFlightTimeSeconds = defaultFlightTimeSeconds;
        seed(entries);
    }

    private void seed(Constants.ShotParameters.Entry[] entries) {
        for (Constants.ShotParameters.Entry entry : entries) {
            hoodTable.put(entry.distanceMeters(), entry.hoodDegrees());
            rpmTable.put(entry.distanceMeters(), entry.flywheelRPM());

            double flightTime = entry.flightTimeSeconds();
            if (flightTime <= 0.0) {
                double speed = Constants.ShotParameters.PROJECTILE_SPEED_MPS;
                flightTime = speed > 0.0 ? entry.distanceMeters() / speed : defaultFlightTimeSeconds;
            }
            flightTimeTable.put(entry.distanceMeters(), flightTime);
            yawBiasTable.put(entry.distanceMeters(), entry.yawBiasDegrees());
        }
    }

    /** Number of lead-compensation iterations. Two passes converge well for FRC speeds. */
    private static final int LEAD_ITERATIONS = 2;

    /**
     * Calculate shot setpoints with velocity-compensated lead.
     *
     * <p>The turret yaw is adjusted so that the ball arrives where the target will be relative to
     * where the robot will be after the flight time. Flywheel RPM is further adjusted for the
     * radial velocity component (closing/opening speed) so exit velocity compensates for robot
     * motion toward or away from the target.
     */
    public ShotSetpoint calculate(
            Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Translation2d targetPosition) {
        Translation2d d0 = targetPosition.minus(robotPose.getTranslation());
        double range = d0.getNorm();

        // Start with the static (no-lead) flight time estimate
        double tFlight = sampleFlightTime(range);

        // Iteratively refine the virtual target using robot velocity and flight time
        Translation2d compensatedRelative = d0;
        for (int i = 0; i < LEAD_ITERATIONS; i++) {
            // Offset = where the robot will move during flight time (we need to aim further)
            Translation2d leadOffset = new Translation2d(
                    fieldRelativeSpeeds.vxMetersPerSecond * tFlight,
                    fieldRelativeSpeeds.vyMetersPerSecond * tFlight);
            // Virtual target: the relative vector we need to shoot along
            // (target stays fixed, robot moves by leadOffset, so we aim at d0 + leadOffset)
            compensatedRelative = d0.plus(leadOffset);
            double compensatedRange = compensatedRelative.getNorm();
            // Re-sample flight time at the compensated range for next iteration
            tFlight = sampleFlightTime(compensatedRange);
        }

        double compensatedRange = compensatedRelative.getNorm();
        double hoodDeg = hoodTable.get(compensatedRange);
        double flywheelRpm = rpmTable.get(compensatedRange);

        // Adjust flywheel RPM for radial velocity (closing speed reduces needed RPM, opening
        // speed increases it). The radial component is the dot product of velocity with the
        // unit vector toward the target.
        if (range > 0.1) {
            double ux = d0.getX() / range;
            double uy = d0.getY() / range;
            double radialVelocity = fieldRelativeSpeeds.vxMetersPerSecond * ux
                    + fieldRelativeSpeeds.vyMetersPerSecond * uy;
            // Convert radial velocity to RPM adjustment. Positive radialVelocity means robot
            // is moving toward target → ball needs less speed. Scale factor is empirical.
            double rpmAdjustment = -radialVelocity * 60.0; // rough: 1 m/s ≈ 60 RPM change
            flywheelRpm = Math.max(0, flywheelRpm + rpmAdjustment);
        }

        double yawFieldRad = Math.atan2(compensatedRelative.getY(), compensatedRelative.getX());
        double yawBiasDeg = yawBiasTable.isEmpty() ? 0.0 : yawBiasTable.get(compensatedRange);
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad)
                .plus(Rotation2d.fromDegrees(yawBiasDeg));

        return new ShotSetpoint(yaw, hoodDeg, flywheelRpm, tFlight, compensatedRange);
    }

    private double sampleFlightTime(double rangeMeters) {
        if (flightTimeTable.isEmpty()) {
            return defaultFlightTimeSeconds;
        }
        return Math.max(flightTimeTable.get(rangeMeters), 0.0);
    }
}
