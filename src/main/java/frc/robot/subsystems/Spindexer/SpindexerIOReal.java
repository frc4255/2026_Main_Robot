package frc.robot.subsystems.Spindexer;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.util.Units;
import frc.robot.Constants;

public class SpindexerIOReal implements SpindexerIO {
    private final TalonFX rollerMotor = new TalonFX(Constants.Spindexer.SPINDEXER_MOTOR_ID_1);
    private final TalonFX spindexerMotor = new TalonFX(Constants.Spindexer.SPINDEXER_MOTOR_ID_0);

    private final VoltageOut spindexerVoltage = new VoltageOut(0.0);
    private final DutyCycleOut rollerPercent = new DutyCycleOut(0.0);

    public SpindexerIOReal() {
        rollerMotor.setNeutralMode(NeutralModeValue.Coast);
        spindexerMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    @Override
    public void updateInputs(SpindexerInputs inputs) {
        inputs.spindexerPositionRotations = spindexerMotor.getPosition().getValueAsDouble();
        inputs.spindexerVelocityRadPerSec =
                Units.rotationsToRadians(spindexerMotor.getVelocity().getValueAsDouble());
        inputs.spindexerAppliedVolts = spindexerMotor.getMotorVoltage().getValueAsDouble();
        inputs.spindexerCurrentAmps = spindexerMotor.getStatorCurrent().getValueAsDouble();

        inputs.rollerVelocityRotPerSec = rollerMotor.getVelocity().getValueAsDouble();
        inputs.rollerAppliedVolts = rollerMotor.getMotorVoltage().getValueAsDouble();
        inputs.rollerCurrentAmps = rollerMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setSpindexerVoltage(double volts) {
        spindexerMotor.setControl(spindexerVoltage.withOutput(volts));
    }

    @Override
    public void setRollerPercent(double percent) {
        rollerPercent.Output = percent;
        rollerMotor.setControl(rollerPercent);
    }

    @Override
    public void stopSpindexer() {
        spindexerMotor.stopMotor();
    }

    @Override
    public void stopRoller() {
        rollerMotor.stopMotor();
    }
}
