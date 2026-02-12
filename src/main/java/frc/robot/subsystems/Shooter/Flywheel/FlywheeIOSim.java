package frc.robot.subsystems.Shooter.Flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sim.SimConstants;

public class FlywheeIOSim implements FlywheelIO {
    private static final double TWO_PI = 2.0 * Math.PI;

    private double velocityRadPerSec = SimConstants.FlywheelSim.START_VELOCITY_RAD_PER_SEC;
    private double positionRotations = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / 12.0) * SimConstants.FlywheelSim.MAX_ACCELERATION_RAD_PER_SEC_SQ
            - velocityRadPerSec * SimConstants.FlywheelSim.DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
            velocityRadPerSec,
            -SimConstants.FlywheelSim.MAX_VELOCITY_RAD_PER_SEC,
            SimConstants.FlywheelSim.MAX_VELOCITY_RAD_PER_SEC
        );

        positionRotations += (velocityRadPerSec / TWO_PI) * dt;

        inputs.velocityRadPerSec = velocityRadPerSec;
        inputs.accelerationRadPerSecSq = acceleration;
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(appliedVolts) / 12.0 * 50.0;
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = MathUtil.clamp(volts, -12.0, 12.0);
    }

    @Override
    public void runOpenLoop(double percent) {
        appliedVolts = MathUtil.clamp(percent, -1.0, 1.0) * 12.0;
    }

    @Override
    public void stop() {
        appliedVolts = 0.0;
    }

    @Override
    public void resetPositionRotations(double positionRotations) {
        this.positionRotations = positionRotations;
    }
}
