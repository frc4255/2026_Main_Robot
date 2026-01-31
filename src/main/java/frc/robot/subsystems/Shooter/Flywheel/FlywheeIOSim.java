package frc.robot.subsystems.Shooter.Flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;

public class FlywheeIOSim implements FlywheelIO {
    private static final double MAX_VELOCITY_RPM = 7000.0; // TODO tune this
    private static final double MAX_ACCELERATION_RPM_PER_SEC = 20000.0; // TODO tune this
    private static final double DAMPING_COEFFICIENT = 1.5; //TODO tune this 

    private double velocityRpm = 0.0;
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

        double acceleration = (appliedVolts / 12.0) * MAX_ACCELERATION_RPM_PER_SEC
            - velocityRpm * DAMPING_COEFFICIENT;

        velocityRpm += acceleration * dt;
        velocityRpm = MathUtil.clamp(
            velocityRpm,
            -MAX_VELOCITY_RPM,
            MAX_VELOCITY_RPM
        );

        positionRotations += (velocityRpm / 60.0) * dt;

        inputs.velocityRpm = velocityRpm;
        inputs.accelerationRpmPerSec = acceleration;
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
