package frc.robot.Swerve;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import org.littletonrobotics.junction.AutoLog;

public interface SwerveIO {
    @AutoLog
    class SwerveIOInputs {
        public double gyroYawRad;
        public double[] drivePositionMeters = new double[4];
        public double[] steerPositionRad = new double[4];
        public double[] driveVelocityMetersPerSec = new double[4];
        public double[] steerVelocityRadPerSec = new double[4];
        public double[] driveAppliedVolts = new double[4];
        public double[] driveCurrentAmps = new double[4];
        public double[] steerAppliedVolts = new double[4];
        public double[] steerCurrentAmps = new double[4];
        public double[] cancoderDegrees = new double[4];
    }

    default void updateInputs(SwerveIOInputs inputs) {}

    default void setModuleStates(SwerveModuleState[] desiredStates, boolean isOpenLoop) {}

    default void resetModulesToAbsolute() {}

    default void setGyroYaw(Rotation2d yaw) {}
}
