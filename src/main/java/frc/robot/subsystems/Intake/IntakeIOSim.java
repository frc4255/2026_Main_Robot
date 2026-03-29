package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.Constants;
import frc.robot.sim.SimConstants;

/**
 * Simple physics-ish sim: extension modeled as a first-order system with damping;
 * roller modeled as a capped acceleration. Units are meters and meters/sec.
 */
public class IntakeIOSim implements IntakeIO {
    private double extensionPositionMeters = SimConstants.IntakeSim.START_EXTENSION_METERS;
    private double extensionVelocityMetersPerSec = 0.0;
    private double extensionAppliedVolts = 0.0;

    private double rollerVelRotPerSec = 0.0;
    private double rollerAppliedVolts = 0.0;

    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(IntakeInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        // Extension dynamics
        double extensionAccel =
                (extensionAppliedVolts / RobotController.getBatteryVoltage())
                                * SimConstants.IntakeSim.EXTENSION_MAX_ACCEL_M_PER_SEC2
                        - extensionVelocityMetersPerSec * SimConstants.IntakeSim.EXTENSION_DAMPING;
        extensionVelocityMetersPerSec += extensionAccel * dt;
        extensionVelocityMetersPerSec = MathUtil.clamp(
                extensionVelocityMetersPerSec,
                -SimConstants.IntakeSim.EXTENSION_MAX_VEL_M_PER_SEC,
                SimConstants.IntakeSim.EXTENSION_MAX_VEL_M_PER_SEC);
        extensionPositionMeters += extensionVelocityMetersPerSec * dt;
        extensionPositionMeters = MathUtil.clamp(
                extensionPositionMeters,
                SimConstants.IntakeSim.MIN_EXTENSION_METERS,
                SimConstants.IntakeSim.MAX_EXTENSION_METERS);
        double extensionPositionRotations =
                extensionPositionMeters / Constants.Intake.RACK_METERS_PER_PINION_ROTATION;
        double extensionVelocityRotPerSec =
                extensionVelocityMetersPerSec / Constants.Intake.RACK_METERS_PER_PINION_ROTATION;
        double extensionAbsolutePositionRotations = extensionPositionRotations % 1.0;
        if (extensionAbsolutePositionRotations < 0.0) {
            extensionAbsolutePositionRotations += 1.0;
        }

        // Roller dynamics
        double rollerAccel = (rollerAppliedVolts / RobotController.getBatteryVoltage()) * SimConstants.IntakeSim.ROLLER_MAX_ACCEL_ROT_PER_SEC2
                - rollerVelRotPerSec * SimConstants.IntakeSim.ROLLER_DAMPING;
        rollerVelRotPerSec += rollerAccel * dt;
        rollerVelRotPerSec = MathUtil.clamp(rollerVelRotPerSec, -SimConstants.IntakeSim.ROLLER_MAX_VEL_ROT_PER_SEC, SimConstants.IntakeSim.ROLLER_MAX_VEL_ROT_PER_SEC);

        inputs.extensionPositionRotations = extensionPositionRotations;
        inputs.extensionVelocityRotPerSec = extensionVelocityRotPerSec;
        inputs.extensionAbsolutePositionRotations = extensionAbsolutePositionRotations;
        inputs.extensionPositionMeters = extensionPositionMeters;
        inputs.extensionVelocityMetersPerSec = extensionVelocityMetersPerSec;
        inputs.extensionAppliedVolts = extensionAppliedVolts;
        inputs.extensionCurrentAmps = Math.abs(extensionAppliedVolts) / RobotController.getBatteryVoltage() * 40.0;

        inputs.rollerVelocityRotPerSec = rollerVelRotPerSec;
        inputs.rollerAppliedVolts = rollerAppliedVolts;
        inputs.rollerCurrentAmps = Math.abs(rollerAppliedVolts) / RobotController.getBatteryVoltage() * 30.0;
    }

    @Override
    public void setExtensionVoltage(double volts) {
        extensionAppliedVolts =
                MathUtil.clamp(volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void setRollerPercent(double percent) {
        setRollerVoltage(MathUtil.clamp(percent, -1.0, 1.0) * RobotController.getBatteryVoltage());
    }

    @Override
    public void setRollerVoltage(double volts) {
        rollerAppliedVolts =
                MathUtil.clamp(volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void stopExtension() {
        extensionAppliedVolts = 0.0;
    }

    @Override
    public void stopRoller() {
        rollerAppliedVolts = 0.0;
    }

    @Override
    public void resetExtensionPositionMeters(double positionMeters) {
        extensionPositionMeters = MathUtil.clamp(
                positionMeters,
                SimConstants.IntakeSim.MIN_EXTENSION_METERS,
                SimConstants.IntakeSim.MAX_EXTENSION_METERS);
        extensionVelocityMetersPerSec = 0.0;
    }
}
