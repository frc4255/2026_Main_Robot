package frc.robot.subsystems.Shooter.Pivot;

import org.littletonrobotics.junction.AutoLog;

public interface PivotIO {
    @AutoLog
    public static class PivotIOInputs {
        public double positionRadians;
        public double velocityRpmPerSec;
        public double accelerationRpmPerSec;
        public double appliedVolts;
        public double currentAmps;
    }

    default void updateInputs(PivotIOInputs inputs) {}

    default void setVoltage(double volts) {}

    default void runOpenLoop(double percent) {}

    default void stop() {}

    default void resetPositionRadians(double positionRadians) {}
}
