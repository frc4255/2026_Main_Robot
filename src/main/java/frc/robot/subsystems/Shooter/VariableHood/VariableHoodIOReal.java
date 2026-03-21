package frc.robot.subsystems.Shooter.VariableHood;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.subsystems.Shooter.ShooterConstants;

public class VariableHoodIOReal implements VariableHoodIO {
    private final TalonFX m_VariableHoodMotor = new TalonFX(ShooterConstants.VariableHood.VARIABLE_HOOD_MOTOR_ID, ShooterConstants.CANBUS);
    private static final double HOOD_GEAR_RATIO = ShooterConstants.VariableHood.HOOD_GEAR_RATIO;
    // Hardware currently reports hood-up in the negative direction.
    // Convert to software convention: hood-up is positive rotations/voltage.
    private static final double HOOD_DIRECTION_SIGN = -1.0;
  
    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    public VariableHoodIOReal() {
        m_VariableHoodMotor.setNeutralMode(NeutralModeValue.Coast);

        m_VariableHoodMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(VariableHoodInputs inputs) {
        inputs.positionRotations =
                (m_VariableHoodMotor.getPosition().getValueAsDouble() / HOOD_GEAR_RATIO) * HOOD_DIRECTION_SIGN;
        inputs.velocityRotationsPerSec =
                (m_VariableHoodMotor.getVelocity().getValueAsDouble() / HOOD_GEAR_RATIO) * HOOD_DIRECTION_SIGN;
        inputs.accelerationRotationsPerSecSq =
            (m_VariableHoodMotor.getAcceleration().getValueAsDouble() / HOOD_GEAR_RATIO) * HOOD_DIRECTION_SIGN;
        inputs.appliedVolts = m_VariableHoodMotor.getMotorVoltage().getValueAsDouble() * HOOD_DIRECTION_SIGN;
        inputs.currentAmps = m_VariableHoodMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        m_VariableHoodMotor.setControl(voltageRequest.withOutput(volts * HOOD_DIRECTION_SIGN));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = percent * HOOD_DIRECTION_SIGN;
        m_VariableHoodMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        m_VariableHoodMotor.stopMotor();
    }

    @Override
    public void resetPositionRotations(double positionRotations) {
        m_VariableHoodMotor.setPosition(positionRotations * HOOD_GEAR_RATIO * HOOD_DIRECTION_SIGN);
    }
}
