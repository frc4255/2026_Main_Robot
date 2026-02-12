package frc.robot.Swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.sim.SimConstants;

public class SwerveIOSim implements SwerveIO {
    private final SwerveModuleState[] states = new SwerveModuleState[4];
    private final SwerveModulePosition[] positions = new SwerveModulePosition[4];
    private double gyroYawRad = Math.toRadians(SimConstants.Swerve.START_HEADING_DEG);
    private double lastTimestamp = Timer.getFPGATimestamp();

    public SwerveIOSim() {
        for (int i = 0; i < 4; i++) {
            double startAngle = SimConstants.Swerve.MODULE_START_ANGLE_RAD.length > i
                    ? SimConstants.Swerve.MODULE_START_ANGLE_RAD[i] : 0.0;
            double startDistance = SimConstants.Swerve.MODULE_START_DISTANCE_METERS.length > i
                    ? SimConstants.Swerve.MODULE_START_DISTANCE_METERS[i] : 0.0;
            states[i] = new SwerveModuleState(0.0, new Rotation2d(startAngle));
            positions[i] = new SwerveModulePosition(startDistance, new Rotation2d(startAngle));
        }
    }

    @Override
    public void updateInputs(SwerveIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        ChassisSpeeds chassisSpeeds = Constants.Swerve.swerveKinematics.toChassisSpeeds(states);
        gyroYawRad += chassisSpeeds.omegaRadiansPerSecond * dt;

        for (int i = 0; i < 4; i++) {
            positions[i] = new SwerveModulePosition(
                    positions[i].distanceMeters + states[i].speedMetersPerSecond * dt,
                    states[i].angle);

            inputs.drivePositionMeters[i] = positions[i].distanceMeters;
            inputs.steerPositionRad[i] = positions[i].angle.getRadians();
            inputs.driveVelocityMetersPerSec[i] = states[i].speedMetersPerSecond;
            inputs.steerVelocityRadPerSec[i] = 0.0;
            inputs.driveAppliedVolts[i] = 0.0;
            inputs.driveCurrentAmps[i] = 0.0;
            inputs.steerAppliedVolts[i] = 0.0;
            inputs.steerCurrentAmps[i] = 0.0;
            inputs.cancoderDegrees[i] = Math.toDegrees(inputs.steerPositionRad[i]);
        }

        inputs.gyroYawRad = gyroYawRad;
    }

    @Override
    public void setModuleStates(SwerveModuleState[] desiredStates, boolean isOpenLoop) {
        for (int i = 0; i < 4; i++) {
            states[i] = desiredStates[i];
        }
    }

    @Override
    public void resetModulesToAbsolute() {
        for (int i = 0; i < 4; i++) {
            positions[i] = new SwerveModulePosition();
        }
        gyroYawRad = 0.0;
    }

    @Override
    public void setGyroYaw(Rotation2d yaw) {
        gyroYawRad = yaw.getRadians();
    }
}
