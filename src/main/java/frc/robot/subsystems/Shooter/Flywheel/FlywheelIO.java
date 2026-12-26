package frc.robot.subsystems.Shooter.Flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {
    @AutoLog
    public static class FlywheelIOInputs {
        public double velocityRadPerSec;
        public double accelerationRadPerSecSq;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(FlywheelIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void runOpenLoop(double percent) {}

    default void stop() {}

    default void resetPositionRotations(double positionRotations) {}
}
