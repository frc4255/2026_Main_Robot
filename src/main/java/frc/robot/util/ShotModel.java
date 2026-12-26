package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * Empirical shot model using interpolation tables for hood angle and flywheel RPM.
 *
 * <p>Setpoints are pure interpolation lookups based on raw distance to target.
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
    private final double wheelDiameter;

    public ShotModel(Constants.ShotParameters.Entry[] entries) {
        this.wheelDiameter = Constants.ShotParameters.FLYWHEEL_WHEEL_DIAMETER_METERS;
        seed(entries);
    }

    private void seed(Constants.ShotParameters.Entry[] entries) {
        for (Constants.ShotParameters.Entry entry : entries) {
            hoodTable.put(entry.distanceMeters(), entry.hoodDegrees());
            rpmTable.put(entry.distanceMeters(), entry.flywheelRpm());
        }
    }

    /**
     * Calculate shot setpoints from interpolation tables using the raw shooter-to-target range.
     */
    public ShotSetpoint calculate(Pose2d robotPose, Translation2d targetPosition) {
        Translation2d relative = targetPosition.minus(robotPose.getTranslation());
        double rangeMeters = relative.getNorm();
        double hoodDeg = hoodTable.get(rangeMeters);
        double flywheelRpm = rpmTable.get(rangeMeters);
        double tFinal = estimateFlightTime(rangeMeters, flywheelRpm, hoodDeg);
        double yawFieldRad = Math.atan2(relative.getY(), relative.getX());
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad);

        Logger.recordOutput("ShotModel/HoodDeg", hoodDeg);
        Logger.recordOutput("ShotModel/FlywheelRPM", flywheelRpm);
        Logger.recordOutput("ShotModel/FlightTimeSec", tFinal);
        Logger.recordOutput("ShotModel/ExitVelocityMPS", rpmToVelocity(flywheelRpm));
        Logger.recordOutput("ShotModel/RangeM", rangeMeters);
        Logger.recordOutput("ShotModel/YawFieldDeg", Math.toDegrees(yawFieldRad));

        return new ShotSetpoint(yaw, hoodDeg, flywheelRpm, tFinal, rangeMeters);
    }

    /**
     * Estimate flight time from range, RPM, and hood angle.
     * Uses horizontal component of exit velocity: t = d / (v0 * cos(theta)).
     */
    private double estimateFlightTime(double rangeM, double rpm, double hoodDeg) {
        double v0 = rpmToVelocity(rpm);
        double cosTheta = Math.cos(Math.toRadians(hoodDeg));
        if (v0 < 1e-6 || cosTheta < 1e-6) {
            return 0.1;
        }
        return rangeM / (v0 * cosTheta);
    }

    /** Convert flywheel RPM to ball exit velocity (m/s). */
    private double rpmToVelocity(double rpm) {
        return rpm * Math.PI * wheelDiameter / 60.0;
    }
}
