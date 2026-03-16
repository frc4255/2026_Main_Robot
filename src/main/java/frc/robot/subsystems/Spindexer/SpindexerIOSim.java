package frc.robot.subsystems.Spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sim.SimConstants;

/**
 * Simple sim: spindexer rotation and roller modeled with capped acceleration and damping.
 */
public class SpindexerIOSim implements SpindexerIO {
    private double spindexerVelocityRadPerSec = SimConstants.SpindexerSim.START_VELOCITY_RAD_PER_SEC;
    private double spindexerPositionRotations = 0.0;
    private double spindexerAppliedVolts = 0.0;

    private double rollerVel = 0.0;
    private double rollerAppliedVolts = 0.0;

    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(SpindexerInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        double spindexerAccelRadPerSecSq =
                (spindexerAppliedVolts / RobotController.getBatteryVoltage())
                                * SimConstants.SpindexerSim.SPINDEXER_MAX_ACCEL_RAD_PER_SEC2
                        - spindexerVelocityRadPerSec * SimConstants.SpindexerSim.SPINDEXER_DAMPING;
        spindexerVelocityRadPerSec += spindexerAccelRadPerSecSq * dt;
        spindexerVelocityRadPerSec = MathUtil.clamp(
                spindexerVelocityRadPerSec,
                -SimConstants.SpindexerSim.SPINDEXER_MAX_VEL_RAD_PER_SEC,
                SimConstants.SpindexerSim.SPINDEXER_MAX_VEL_RAD_PER_SEC);
        spindexerPositionRotations += (spindexerVelocityRadPerSec * dt) / (2.0 * Math.PI);

        double rollerAccel = (rollerAppliedVolts / RobotController.getBatteryVoltage()) * SimConstants.SpindexerSim.ROLLER_MAX_ACCEL_ROT_PER_SEC2
                - rollerVel * SimConstants.SpindexerSim.ROLLER_DAMPING;
        rollerVel += rollerAccel * dt;
        rollerVel = MathUtil.clamp(rollerVel, -SimConstants.SpindexerSim.ROLLER_MAX_VEL_ROT_PER_SEC, SimConstants.SpindexerSim.ROLLER_MAX_VEL_ROT_PER_SEC);

        inputs.spindexerPositionRotations = spindexerPositionRotations;
        inputs.spindexerVelocityRadPerSec = spindexerVelocityRadPerSec;
        inputs.spindexerAppliedVolts = spindexerAppliedVolts;
        inputs.spindexerCurrentAmps = Math.abs(spindexerAppliedVolts) / RobotController.getBatteryVoltage() * 30.0;

        inputs.rollerVelocityRotPerSec = rollerVel;
        inputs.rollerAppliedVolts = rollerAppliedVolts;
        inputs.rollerCurrentAmps = Math.abs(rollerAppliedVolts) / RobotController.getBatteryVoltage() * 25.0;
    }

    @Override
    public void setSpindexerVoltage(double volts) {
        spindexerAppliedVolts = MathUtil.clamp(volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void setRollerPercent(double percent) {
        rollerAppliedVolts = MathUtil.clamp(percent, -1.0, 1.0) * RobotController.getBatteryVoltage();
    }

    @Override
    public void stopSpindexer() {
        spindexerAppliedVolts = 0.0;
    }

    @Override
    public void stopRoller() {
        rollerAppliedVolts = 0.0;
    }
}
