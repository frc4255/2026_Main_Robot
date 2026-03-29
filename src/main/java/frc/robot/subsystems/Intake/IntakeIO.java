package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
    @AutoLog
    class IntakeInputs {
        public double extensionPositionRotations;
        public double extensionVelocityRotPerSec;
        public double extensionAbsolutePositionRotations;
        public double extensionPositionMeters;
        public double extensionVelocityMetersPerSec;
        public double extensionAppliedVolts;
        public double extensionCurrentAmps;

        public double rollerVelocityRotPerSec;
        public double rollerAppliedVolts;
        public double rollerCurrentAmps;
    }

    default void updateInputs(IntakeInputs inputs) {}

    default void setExtensionVoltage(double volts) {}

    default void setRollerVoltage(double volts) {}

    default void setRollerPercent(double percent) {}

    default void stopExtension() {}

    default void stopRoller() {}

    default void resetExtensionPositionMeters(double positionMeters) {}
}
