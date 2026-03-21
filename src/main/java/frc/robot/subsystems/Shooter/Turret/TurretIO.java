package frc.robot.subsystems.Shooter.Turret;

import org.littletonrobotics.junction.AutoLog;

public interface TurretIO {
    @AutoLog
    public static class TurretIOInputs {
        public double positionRad;
        public double velocityRadPerSec;
        public double accelerationRadPerSecSq;
        public double appliedVolts;
        public double currentAmps;
        public double motorPositionRotations;
    }

    default void updateInputs(TurretIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void runOpenLoop(double percent) {}

    default void stop() {}

    default void resetPositionRadians(double positionRadians) {}
}
