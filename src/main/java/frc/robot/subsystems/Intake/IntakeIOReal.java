package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
    private final TalonFX rollerMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_0);
    private final TalonFX pivotMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_1);

    private final VoltageOut pivotVoltage = new VoltageOut(0.0);
    private final DutyCycleOut rollerPercent = new DutyCycleOut(0.0);

    public IntakeIOReal() {
        rollerMotor.setNeutralMode(NeutralModeValue.Coast);
        pivotMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    @Override
    public void updateInputs(IntakeInputs inputs) {
        inputs.pivotPositionRot = pivotMotor.getPosition().getValueAsDouble();
        inputs.pivotVelocityRotPerSec = pivotMotor.getVelocity().getValueAsDouble();
        inputs.pivotAppliedVolts = pivotMotor.getMotorVoltage().getValueAsDouble();
        inputs.pivotCurrentAmps = pivotMotor.getStatorCurrent().getValueAsDouble();

        inputs.rollerVelocityRotPerSec = rollerMotor.getVelocity().getValueAsDouble();
        inputs.rollerAppliedVolts = rollerMotor.getMotorVoltage().getValueAsDouble();
        inputs.rollerCurrentAmps = rollerMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setPivotVoltage(double volts) {
        pivotMotor.setControl(pivotVoltage.withOutput(volts));
    }

    @Override
    public void setRollerPercent(double percent) {
        rollerPercent.Output = percent;
        rollerMotor.setControl(rollerPercent);
    }

    @Override
    public void stopPivot() {
        pivotMotor.stopMotor();
    }

    @Override
    public void stopRoller() {
        rollerMotor.stopMotor();
    }

    @Override
    public void resetPivotPositionRotations(double rotations) {
        pivotMotor.setPosition(rotations);
    }
}
