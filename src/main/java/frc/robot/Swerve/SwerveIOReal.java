package frc.robot.Swerve;

import com.ctre.phoenix6.configs.MountPoseConfigs;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.SwerveModule;

public class SwerveIOReal implements SwerveIO {
    private final Pigeon2 gyro =
            new Pigeon2(Constants.Swerve.pigeonID, Constants.CANBUS);

    private final SwerveModule[] modules = new SwerveModule[] {
        new SwerveModule(0, Constants.Swerve.Mod0.constants),
        new SwerveModule(1, Constants.Swerve.Mod1.constants),
        new SwerveModule(2, Constants.Swerve.Mod2.constants),
        new SwerveModule(3, Constants.Swerve.Mod3.constants)
    };

    public SwerveIOReal() {
        gyro.getConfigurator()
            .apply(new Pigeon2Configuration().withMountPose(new MountPoseConfigs().withMountPoseYaw(180)));
        gyro.setYaw(0);
        Timer.delay(1.0);
    }

    @Override
    public void updateInputs(SwerveIOInputs inputs) {
        double yawDeg = gyro.getYaw().getValueAsDouble();
        if (!Double.isFinite(yawDeg)) {
            yawDeg = 0.0;
        }
        inputs.gyroYawRad = Math.toRadians(yawDeg);

        for (int i = 0; i < modules.length; i++) {
            SwerveModule module = modules[i];
            inputs.drivePositionMeters[i] = module.getDrivePositionMeters();
            inputs.steerPositionRad[i] = module.getAnglePositionRad();
            inputs.driveVelocityMetersPerSec[i] = module.getState().speedMetersPerSecond;
            inputs.steerVelocityRadPerSec[i] = module.getSteerVelocityRadPerSec();
            inputs.driveAppliedVolts[i] = module.getDriveAppliedVolts();
            inputs.driveCurrentAmps[i] = module.getDriveCurrentAmps();
            inputs.steerAppliedVolts[i] = module.getSteerAppliedVolts();
            inputs.steerCurrentAmps[i] = module.getSteerCurrentAmps();
            inputs.cancoderDegrees[i] = module.getCANcoder().getDegrees();
        }
    }

    @Override
    public void setModuleStates(SwerveModuleState[] desiredStates, boolean isOpenLoop) {
        for (SwerveModule module : modules) {
            module.setDesiredState(desiredStates[module.moduleNumber], isOpenLoop);
        }
    }

    @Override
    public void resetModulesToAbsolute() {
        for (SwerveModule module : modules) {
            module.resetToAbsolute();
        }
    }

    @Override
    public void setGyroYaw(Rotation2d yaw) {
        gyro.setYaw(yaw.getDegrees());
    }
}
