package frc.robot.subsystems.Shooter.Flywheel;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.subsystems.Shooter.ShooterConstants;

public class FlywheeIOReal implements FlywheelIO {
    private final TalonFX m_FlywheelMotor = new TalonFX(ShooterConstants.FlyWheel.FLYWHEEL_MOTOR_ID, ShooterConstants.CANBUS);
  
    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    public FlywheeIOReal() {
        m_FlywheelMotor.setNeutralMode(NeutralModeValue.Coast);

        m_FlywheelMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        inputs.velocityRadPerSec = m_FlywheelMotor.getVelocity().getValueAsDouble() * 2.0 * Math.PI;
        inputs.accelerationRadPerSecSq =
            m_FlywheelMotor.getAcceleration().getValueAsDouble() * 2.0 * Math.PI;
        inputs.appliedVolts = m_FlywheelMotor.getMotorVoltage().getValueAsDouble();
        inputs.currentAmps = m_FlywheelMotor.getStatorCurrent().getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        m_FlywheelMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = percent;
        m_FlywheelMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        m_FlywheelMotor.stopMotor();
    }

    @Override
    public void resetPositionRotations(double positionRotations) {
        m_FlywheelMotor.setPosition(positionRotations);
    }
}
