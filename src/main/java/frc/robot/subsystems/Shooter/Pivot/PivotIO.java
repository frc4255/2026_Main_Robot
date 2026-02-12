package frc.robot.subsystems.Shooter.Pivot;

import org.littletonrobotics.junction.AutoLog;

public interface PivotIO {
    @AutoLog
    public static class PivotIOInputs {
        public double positionRad;
        public double velocityRadPerSec;
        public double accelerationRadPerSecSq;
        public double appliedVolts;
        public double currentAmps;
        public double encoder0AbsoluteRot;
        public double encoder1AbsoluteRot;
    }

    default void updateInputs(PivotIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void runOpenLoop(double percent) {}

    default void stop() {}

    default void resetPositionRadians(double positionRadians) {}
}
