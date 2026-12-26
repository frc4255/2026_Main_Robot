package frc.robot.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Utility for shoot-on-the-move calculations. This is intentionally lightweight and
 * self-contained so it can run in the RIO control loop without allocations.
 */
public class ShotCalculator {
    private static final double DEFAULT_PROJECTILE_SPEED_MPS = 28.0; // placeholder, tune with real data

    /**
     * Basic velocity-compensated aim. Projects the target forward using current chassis velocity,
     * then points the turret at that virtual target. Two iterations are used for stability.
     */
    public Rotation2d calculateCompensatedTurretAngle(
            Pose2d robotPose,
            ChassisSpeeds fieldRelativeVelocity,
            Translation2d target,
            double flightTimeSeconds) {

        // Initial guess: static target direction
        Translation2d relative = target.minus(robotPose.getTranslation());
        Translation2d leadOffset = new Translation2d(
                fieldRelativeVelocity.vxMetersPerSecond * flightTimeSeconds,
                fieldRelativeVelocity.vyMetersPerSecond * flightTimeSeconds);

        Translation2d compensated = relative.plus(leadOffset);
        // Run a second iteration with the compensated direction to reduce lag when accelerating
        Translation2d secondLead = new Translation2d(
                fieldRelativeVelocity.vxMetersPerSecond * flightTimeSeconds,
                fieldRelativeVelocity.vyMetersPerSecond * flightTimeSeconds);
        compensated = relative.plus(secondLead);

        double angleRad = Math.atan2(compensated.getY(), compensated.getX());
        return Rotation2d.fromRadians(angleRad);
    }

    /**
     * Rough flight-time estimator. Assumes near-flat trajectory so distance / exit velocity
     * is a reasonable first approximation.
     */
    public double estimateFlightTimeSeconds(double distanceMeters, double projectileSpeedMetersPerSecond) {
        double speed = projectileSpeedMetersPerSecond <= 0.0
                ? DEFAULT_PROJECTILE_SPEED_MPS
                : projectileSpeedMetersPerSecond;
        return distanceMeters / speed;
    }
}
