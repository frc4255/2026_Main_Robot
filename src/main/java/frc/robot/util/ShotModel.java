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
 * <p>Velocity-compensated lead and velocity composition are preserved to support
 * shoot-on-the-move.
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
     * Rebuild both tables from tunable values. Called when dashboard values change.
     * TreeMap.put overwrites existing keys, so this safely updates in place.
     */
    public void rebuildTables(double[] distances, double[] hoodDegrees, double[] rpms) {
        for (int i = 0; i < distances.length; i++) {
            hoodTable.put(distances[i], hoodDegrees[i]);
            rpmTable.put(distances[i], rpms[i]);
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

        // Velocity composition: the ball inherits the robot's velocity when launched.
        // The table RPM represents the field-relative exit speed needed.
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
        double flywheelRpm = velocityToRpm(v0Robot);

        double yawFieldRad = Math.atan2(compensatedRelative.getY(), compensatedRelative.getX());
        Rotation2d yaw = Rotation2d.fromRadians(yawFieldRad);

        Logger.recordOutput("ShotModel/HoodDeg", hoodDeg);
        Logger.recordOutput("ShotModel/FlywheelRPM", flywheelRpm);
        Logger.recordOutput("ShotModel/FlightTimeSec", tFinal);
        Logger.recordOutput("ShotModel/ExitVelocityFieldMPS", v0Field);
        Logger.recordOutput("ShotModel/ExitVelocityRobotMPS", v0Robot);
        Logger.recordOutput("ShotModel/CompensatedRangeM", compensatedRange);
        Logger.recordOutput("ShotModel/BaseTableRPM", rpmBase);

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
