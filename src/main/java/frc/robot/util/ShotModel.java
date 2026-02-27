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

    /**
     * Calculate shot setpoints ignoring chassis velocity (pure point-at-target).
     * Velocity lead and iterations can be added later; this keeps things simple and predictable.
     */
    public ShotSetpoint calculate(
            Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Translation2d targetPosition) {
        Translation2d d0 = targetPosition.minus(robotPose.getTranslation());
        double range = d0.getNorm();

        double hoodDeg = hoodTable.get(range);
        double flywheelRpm = rpmTable.get(range);
        double tFlight = sampleFlightTime(range);

        double yawFieldRad = Math.atan2(d0.getY(), d0.getX());
        double yawBiasDeg = yawBiasTable.isEmpty() ? 0.0 : yawBiasTable.get(range);
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad)
                .plus(Rotation2d.fromDegrees(yawBiasDeg));

        return new ShotSetpoint(yaw, hoodDeg, flywheelRpm, tFlight, range);
    }

    private double sampleFlightTime(double rangeMeters) {
        if (flightTimeTable.isEmpty()) {
            return defaultFlightTimeSeconds;
        }
        return Math.max(flightTimeTable.get(rangeMeters), 0.0);
    }
}
