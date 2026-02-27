package frc.robot.Swerve;

import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class SwerveIOInputsAutoLogged extends SwerveIO.SwerveIOInputs implements LoggableInputs {
    @Override
    public void toLog(LogTable table) {
        table.put("gyroYawRad", gyroYawRad);
        table.put("drivePositionMeters", drivePositionMeters);
        table.put("steerPositionRad", steerPositionRad);
        table.put("driveVelocityMetersPerSec", driveVelocityMetersPerSec);
        table.put("steerVelocityRadPerSec", steerVelocityRadPerSec);
        table.put("driveAppliedVolts", driveAppliedVolts);
        table.put("driveCurrentAmps", driveCurrentAmps);
        table.put("steerAppliedVolts", steerAppliedVolts);
        table.put("steerCurrentAmps", steerCurrentAmps);
        table.put("cancoderDegrees", cancoderDegrees);
    }

    @Override
    public void fromLog(LogTable table) {
        gyroYawRad = table.get("gyroYawRad", gyroYawRad);
        drivePositionMeters = table.get("drivePositionMeters", drivePositionMeters);
        steerPositionRad = table.get("steerPositionRad", steerPositionRad);
        driveVelocityMetersPerSec = table.get("driveVelocityMetersPerSec", driveVelocityMetersPerSec);
        steerVelocityRadPerSec = table.get("steerVelocityRadPerSec", steerVelocityRadPerSec);
        driveAppliedVolts = table.get("driveAppliedVolts", driveAppliedVolts);
        driveCurrentAmps = table.get("driveCurrentAmps", driveCurrentAmps);
        steerAppliedVolts = table.get("steerAppliedVolts", steerAppliedVolts);
        steerCurrentAmps = table.get("steerCurrentAmps", steerCurrentAmps);
        cancoderDegrees = table.get("cancoderDegrees", cancoderDegrees);
    }
}
