package frc.robot.subsystems.Shooter.Flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;

public class FlywheeIOSim implements FlywheelIO {
    private static final double MAX_VELOCITY_RAD_PER_SEC = rpmToRadPerSec(7000.0); // TODO tune this
    private static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = rpmToRadPerSec(20000.0); // TODO tune this
    private static final double DAMPING_COEFFICIENT = 1.5; //TODO tune this 
    private static final double TWO_PI = 2.0 * Math.PI;

    private static double rpmToRadPerSec(double rpm) {
        return rpm * TWO_PI / 60.0;
    }

    private double velocityRadPerSec = 0.0;
    private double positionRotations = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = 0.02;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / 12.0) * MAX_ACCELERATION_RAD_PER_SEC_SQ
            - velocityRadPerSec * DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
            velocityRadPerSec,
            -MAX_VELOCITY_RAD_PER_SEC,
            MAX_VELOCITY_RAD_PER_SEC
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
