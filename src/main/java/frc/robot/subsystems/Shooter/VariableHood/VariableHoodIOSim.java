package frc.robot.subsystems.Shooter.VariableHood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;

/**
 * Lightweight sim modeled similarly to the flywheel sim: a first-order
 * acceleration model with clamped velocity and soft angle limits. Values are
 * placeholders—tune for the Kraken-driven hood.
 */
public class VariableHoodIOSim implements VariableHoodIO {
    // Rough limits; adjust for your mechanism
    private static final double MAX_VELOCITY_RAD_PER_SEC = Math.toRadians(180.0);
    private static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = Math.toRadians(720.0);
    private static final double DAMPING_COEFFICIENT = 1.2;
    private static final double MIN_ANGLE_RAD = Math.toRadians(0.0);
    private static final double MAX_ANGLE_RAD = Math.toRadians(80.0);

    private double positionRad = Math.toRadians(10.0);
    private double velocityRadPerSec = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(VariableHoodInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / RobotController.getBatteryVoltage()) * MAX_ACCELERATION_RAD_PER_SEC_SQ
                - velocityRadPerSec * DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
                velocityRadPerSec,
                -MAX_VELOCITY_RAD_PER_SEC,
                MAX_VELOCITY_RAD_PER_SEC
        );

        positionRad += velocityRadPerSec * dt;
        // Soft limits on hood angle
        if (positionRad < MIN_ANGLE_RAD) {
            positionRad = MIN_ANGLE_RAD;
            velocityRadPerSec = Math.max(0.0, velocityRadPerSec);
        } else if (positionRad > MAX_ANGLE_RAD) {
            positionRad = MAX_ANGLE_RAD;
            velocityRadPerSec = Math.min(0.0, velocityRadPerSec);
        }

        inputs.positionRad = positionRad;
        inputs.velocityRadPerSec = velocityRadPerSec;
        inputs.accelerationRadPerSecSq = acceleration;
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
    public void resetPositionRadians(double positionRadians) {
        positionRad = MathUtil.clamp(positionRadians, MIN_ANGLE_RAD, MAX_ANGLE_RAD);
        velocityRadPerSec = 0.0;
    }
}
