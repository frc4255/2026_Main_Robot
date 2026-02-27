package frc.robot.subsystems.Intake;

import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {
    @AutoLog
    class IntakeInputs {
        public double pivotPositionRot;
        public double pivotVelocityRotPerSec;
        public double pivotAppliedVolts;
        public double pivotCurrentAmps;

        public double rollerVelocityRotPerSec;
        public double rollerAppliedVolts;
        public double rollerCurrentAmps;
    }

    default void updateInputs(IntakeInputs inputs) {}

    default void setPivotVoltage(double volts) {}

    default void setRollerPercent(double percent) {}

    default void stopPivot() {}

    default void stopRoller() {}

    default void resetPivotPositionRotations(double rotations) {}
}
