package frc.robot.subsystems.Spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

/**
 * Simple sim: both roller and turret modeled with capped acceleration and damping.
 */
public class SpindexerIOSim implements SpindexerIO {
    private static final double SPINDEXER_MAX_VEL_ROT_PER_SEC = 20.0;
    private static final double SPINDEXER_MAX_ACCEL_ROT_PER_SEC2 = 200.0;
    private static final double SPINDEXER_DAMPING = 1.0;

    private static final double ROLLER_MAX_VEL_ROT_PER_SEC = 80.0;
    private static final double ROLLER_MAX_ACCEL_ROT_PER_SEC2 = 800.0;
    private static final double ROLLER_DAMPING = 1.2;

    private double spindexerVel = 0.0;
    private double spindexerAppliedVolts = 0.0;

    private double rollerVel = 0.0;
    private double rollerAppliedVolts = 0.0;

    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(SpindexerInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }
        lastTimestamp = now;

        double spindexerAccel = (spindexerAppliedVolts / RobotController.getBatteryVoltage()) * SPINDEXER_MAX_ACCEL_ROT_PER_SEC2
                - spindexerVel * SPINDEXER_DAMPING;
        spindexerVel += spindexerAccel * dt;
        spindexerVel = MathUtil.clamp(spindexerVel, -SPINDEXER_MAX_VEL_ROT_PER_SEC, SPINDEXER_MAX_VEL_ROT_PER_SEC);

        double rollerAccel = (rollerAppliedVolts / RobotController.getBatteryVoltage()) * ROLLER_MAX_ACCEL_ROT_PER_SEC2
                - rollerVel * ROLLER_DAMPING;
        rollerVel += rollerAccel * dt;
        rollerVel = MathUtil.clamp(rollerVel, -ROLLER_MAX_VEL_ROT_PER_SEC, ROLLER_MAX_VEL_ROT_PER_SEC);

        inputs.spindexerVelocityRotPerSec = spindexerVel;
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
