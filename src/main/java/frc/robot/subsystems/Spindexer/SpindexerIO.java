package frc.robot.subsystems.Spindexer;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {
    @AutoLog
    class SpindexerInputs {
        public double spindexerPositionRotations;
        public double spindexerVelocityRadPerSec;
        public double spindexerAppliedVolts;
        public double spindexerCurrentAmps;

        public double rollerVelocityRotPerSec;
        public double rollerAppliedVolts;
        public double rollerCurrentAmps;
    }

    default void updateInputs(SpindexerInputs inputs) {}

    default void setSpindexerVoltage(double volts) {}

    default void setRollerPercent(double percent) {}

    default void stopSpindexer() {}

    default void stopRoller() {}
}
