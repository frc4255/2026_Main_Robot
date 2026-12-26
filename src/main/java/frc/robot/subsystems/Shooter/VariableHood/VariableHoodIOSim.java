package frc.robot.subsystems.Shooter.VariableHood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sim.SimConstants;

/**
 * Lightweight sim modeled similarly to the flywheel sim: a first-order
 * acceleration model with clamped velocity and soft angle limits.
 */
public class VariableHoodIOSim implements VariableHoodIO {
    private static final double TWO_PI = 2.0 * Math.PI;

    private double positionRad = SimConstants.HoodSim.START_ANGLE_RAD;
    private double velocityRadPerSec = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(VariableHoodInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / RobotController.getBatteryVoltage()) * SimConstants.HoodSim.MAX_ACCELERATION_RAD_PER_SEC_SQ
                - velocityRadPerSec * SimConstants.HoodSim.DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
                velocityRadPerSec,
                -SimConstants.HoodSim.MAX_VELOCITY_RAD_PER_SEC,
                SimConstants.HoodSim.MAX_VELOCITY_RAD_PER_SEC
        );

        positionRad += velocityRadPerSec * dt;
        // Soft limits on hood angle
        if (positionRad < SimConstants.HoodSim.MIN_ANGLE_RAD) {
            positionRad = SimConstants.HoodSim.MIN_ANGLE_RAD;
            velocityRadPerSec = Math.max(0.0, velocityRadPerSec);
        } else if (positionRad > SimConstants.HoodSim.MAX_ANGLE_RAD) {
            positionRad = SimConstants.HoodSim.MAX_ANGLE_RAD;
            velocityRadPerSec = Math.min(0.0, velocityRadPerSec);
        }

        inputs.positionRotations = positionRad / TWO_PI;
        inputs.velocityRotationsPerSec = velocityRadPerSec / TWO_PI;
        inputs.accelerationRotationsPerSecSq = acceleration / TWO_PI;
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(appliedVolts) / RobotController.getBatteryVoltage() * 60.0;
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void runOpenLoop(double percent) {
        appliedVolts = MathUtil.clamp(percent, -1.0, 1.0) * RobotController.getBatteryVoltage();
    }

    @Override
    public void stop() {
        appliedVolts = 0.0;
    }

    @Override
    public void resetPositionRotations(double positionRotations) {
        positionRad = MathUtil.clamp(positionRotations * TWO_PI, SimConstants.HoodSim.MIN_ANGLE_RAD, SimConstants.HoodSim.MAX_ANGLE_RAD);
        velocityRadPerSec = 0.0;
    }
}
