package frc.robot.subsystems.Shooter.VariableHood;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.subsystems.Shooter.ShooterConstants;

public class VariableHoodIOReal implements VariableHoodIO {
    private static final double ROTATIONS_TO_RADIANS = 2.0 * Math.PI;
    private static final double RADIANS_TO_ROTATIONS = 1.0 / ROTATIONS_TO_RADIANS;

    private final TalonFX m_VariableHoodMotor = new TalonFX(ShooterConstants.VariableHood.VARIABLE_HOOD_MOTOR_ID, ShooterConstants.CANBUS);
  
    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    public VariableHoodIOReal() {
        m_VariableHoodMotor.setNeutralMode(NeutralModeValue.Coast);

        m_VariableHoodMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(VariableHoodInputs inputs) {
        inputs.positionRad = m_VariableHoodMotor.getPosition().getValueAsDouble() * ROTATIONS_TO_RADIANS;
        inputs.velocityRadPerSec = m_VariableHoodMotor.getVelocity().getValueAsDouble() * ROTATIONS_TO_RADIANS;
        inputs.accelerationRadPerSecSq =
            m_VariableHoodMotor.getAcceleration().getValueAsDouble() * ROTATIONS_TO_RADIANS;
        inputs.appliedVolts = m_VariableHoodMotor.getMotorVoltage().getValueAsDouble();
        inputs.currentAmps = m_VariableHoodMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        m_VariableHoodMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = percent;
        m_VariableHoodMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        m_VariableHoodMotor.stopMotor();
    }

    @Override
    public void resetPositionRadians(double positionRadians) {
        m_VariableHoodMotor.setPosition(positionRadians * RADIANS_TO_ROTATIONS);
    }
}
