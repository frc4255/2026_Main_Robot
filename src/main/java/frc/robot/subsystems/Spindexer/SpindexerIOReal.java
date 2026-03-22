package frc.robot.subsystems.Spindexer;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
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
        TalonFXConfiguration spindexerConfig = new TalonFXConfiguration();
        spindexerConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = Constants.Spindexer.SPINDEXER_OPEN_LOOP_RAMP_SECONDS;
        spindexerConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = Constants.Spindexer.SPINDEXER_OPEN_LOOP_RAMP_SECONDS;
        spindexerConfig.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod =
                Constants.Spindexer.SPINDEXER_CLOSED_LOOP_RAMP_SECONDS;
        spindexerConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
                Constants.Spindexer.SPINDEXER_CLOSED_LOOP_RAMP_SECONDS;
        spindexerMotor.getConfigurator().apply(spindexerConfig);

        rollerMotor.setNeutralMode(NeutralModeValue.Coast);
        spindexerMotor.setNeutralMode(NeutralModeValue.Brake);
    }

    @Override
    public void updateInputs(SpindexerInputs inputs) {
        double motorPositionRotations = spindexerMotor.getPosition().getValueAsDouble();
        double motorVelocityRotPerSec = spindexerMotor.getVelocity().getValueAsDouble();
        double reduction = Math.max(Constants.Spindexer.SPINDEXER_GEAR_RATIO, 1e-9);

        inputs.spindexerPositionRotations = motorPositionRotations / reduction;
        inputs.spindexerVelocityRadPerSec =
                Units.rotationsToRadians(motorVelocityRotPerSec / reduction);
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
