package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.lib.math.Conversions;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
    private final TalonFX rollerMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_1);
    private final TalonFX extensionMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_0);

    private final VoltageOut extensionVoltage = new VoltageOut(0.0);
    private final DutyCycleOut rollerPercent = new DutyCycleOut(0.0);

    public IntakeIOReal() {
        rollerMotor.setNeutralMode(NeutralModeValue.Coast);
        extensionMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    @Override
    public void updateInputs(IntakeInputs inputs) {
        inputs.extensionPositionMeters =
                motorRotationsToRackMeters(extensionMotor.getPosition().getValueAsDouble());
        inputs.extensionVelocityMetersPerSec =
                motorRotationsPerSecondToRackMetersPerSecond(extensionMotor.getVelocity().getValueAsDouble());
        inputs.extensionAppliedVolts = extensionMotor.getMotorVoltage().getValueAsDouble();
        inputs.extensionCurrentAmps = extensionMotor.getStatorCurrent().getValueAsDouble();

        inputs.rollerVelocityRotPerSec = rollerMotor.getVelocity().getValueAsDouble();
        inputs.rollerAppliedVolts = rollerMotor.getMotorVoltage().getValueAsDouble();
        inputs.rollerCurrentAmps = rollerMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setExtensionVoltage(double volts) {
        extensionMotor.setControl(extensionVoltage.withOutput(volts));
    }

    @Override
    public void setRollerPercent(double percent) {
        rollerPercent.Output = percent;
        rollerMotor.setControl(rollerPercent);
    }

    @Override
    public void stopExtension() {
        extensionMotor.stopMotor();
    }

    @Override
    public void stopRoller() {
        rollerMotor.stopMotor();
    }

    @Override
    public void resetExtensionPositionMeters(double positionMeters) {
        extensionMotor.setPosition(rackMetersToMotorRotations(positionMeters));
    }

    private double motorRotationsToRackMeters(double motorRotations) {
        return Conversions.rotationsToMeters(motorRotations, Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
    }

    private double motorRotationsPerSecondToRackMetersPerSecond(double motorRotationsPerSecond) {
        return Conversions.RPSToMPS(
                motorRotationsPerSecond, Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
    }

    private double rackMetersToMotorRotations(double rackMeters) {
        return Conversions.metersToRotations(rackMeters, Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
    }
}
