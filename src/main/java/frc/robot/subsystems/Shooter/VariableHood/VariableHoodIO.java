package frc.robot.subsystems.Shooter.VariableHood;

import org.littletonrobotics.junction.AutoLog;

public interface VariableHoodIO {
    @AutoLog
    public static class VariableHoodInputs {
        public double positionRotations;
        public double velocityRotationsPerSec;
        public double accelerationRotationsPerSecSq;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(VariableHoodInputs inputs) {}

    default void setVoltage(double volts) {}

    default void runOpenLoop(double percent) {}

    default void stop() {}

    default void resetPositionRotations(double positionRotations) {}
}
