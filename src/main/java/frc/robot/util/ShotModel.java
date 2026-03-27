package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/**
 * Empirical shot model using dual interpolation tables for hood angle and flywheel RPM.
 *
 * <p>Both values are looked up per distance from calibration tables seeded from
 * {@link Constants.ShotParameters#SHOT_LOOKUP} and live-tunable via the dashboard.
 *
 * <p>Velocity-compensated lead is applied to support shoot-on-the-move.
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

    /** Number of lead-compensation iterations. Two passes converge well for FRC speeds. */
    private static final int LEAD_ITERATIONS = 2;

    /**
     * Calculate shot setpoints with velocity-compensated lead.
     *
     * <p>The turret yaw is adjusted so the ball arrives where the target will be relative to
     * where the robot will be after flight time. The table RPM at the compensated range is used
     * directly — the lead offset already accounts for the ball inheriting the robot's velocity.
     */
    public ShotSetpoint calculate(
            Pose2d robotPose, ChassisSpeeds fieldRelativeSpeeds, Translation2d targetPosition) {
        Translation2d d0 = targetPosition.minus(robotPose.getTranslation());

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
            double rpmBoot = rpmTable.get(compensatedRange);
            double hoodBoot = hoodTable.get(compensatedRange);
            tFlight = estimateFlightTime(compensatedRange, rpmBoot, hoodBoot);
        }

        double compensatedRange = compensatedRelative.getNorm();
        double hoodDeg = hoodTable.get(compensatedRange);
        double rpmBase = rpmTable.get(compensatedRange);
        double v0Field = rpmToVelocity(rpmBase);
        double tFinal = estimateFlightTime(compensatedRange, rpmBase, hoodDeg);

        // No separate velocity composition needed — the lead compensation already shifts the
        // aim point and lookup distance to account for the ball inheriting the robot's velocity.
        // The table RPM at compensatedRange is the correct flywheel setpoint.
        double flywheelRpm = rpmBase;

        double yawFieldRad = Math.atan2(compensatedRelative.getY(), compensatedRelative.getX());
        double rawYawFieldRad = Math.atan2(d0.getY(), d0.getX());
        double velocityCompYawRad = Math.atan2(
                Math.sin(yawFieldRad - rawYawFieldRad),
                Math.cos(yawFieldRad - rawYawFieldRad));
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad);

        Logger.recordOutput("ShotModel/HoodDeg", hoodDeg);
        Logger.recordOutput("ShotModel/FlywheelRPM", flywheelRpm);
        Logger.recordOutput("ShotModel/FlightTimeSec", tFinal);
        Logger.recordOutput("ShotModel/ExitVelocityMPS", v0Field);
        Logger.recordOutput("ShotModel/CompensatedRangeM", compensatedRange);
        Logger.recordOutput("ShotModel/RawRangeM", d0.getNorm());
        Logger.recordOutput("ShotModel/RobotVxMPS", fieldRelativeSpeeds.vxMetersPerSecond);
        Logger.recordOutput("ShotModel/RobotVyMPS", fieldRelativeSpeeds.vyMetersPerSecond);
        Logger.recordOutput("ShotModel/RobotFieldVxMPS", fieldRelativeSpeeds.vxMetersPerSecond);
        Logger.recordOutput("ShotModel/RobotFieldVyMPS", fieldRelativeSpeeds.vyMetersPerSecond);
        Logger.recordOutput("ShotModel/LeadOffsetM",
                d0.getNorm() - compensatedRange);
        Logger.recordOutput("ShotModel/RawYawFieldDeg", Math.toDegrees(rawYawFieldRad));
        Logger.recordOutput("ShotModel/YawFieldDeg", Math.toDegrees(yawFieldRad));
        Logger.recordOutput("ShotModel/VelocityCompYawDeg", Math.toDegrees(velocityCompYawRad));
        Logger.recordOutput("ShotModel/VelocityCompYawRad", velocityCompYawRad);

        return new ShotSetpoint(yaw, hoodDeg, flywheelRpm, tFinal, compensatedRange);
    }

    /**
     * Estimate flight time from range, RPM, and hood angle.
     * Uses horizontal component of exit velocity: t = d / (v0 * cos(θ)).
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

    /** Convert ball exit velocity (m/s) to flywheel RPM. */
    private double velocityToRpm(double v0) {
        return v0 / (Math.PI * wheelDiameter) * 60.0;
    }
}
