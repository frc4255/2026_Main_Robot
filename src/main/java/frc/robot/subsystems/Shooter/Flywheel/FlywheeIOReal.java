package frc.robot.subsystems.Shooter.Flywheel;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import frc.robot.Constants;
import frc.robot.subsystems.Shooter.ShooterConstants;

public class FlywheeIOReal implements FlywheelIO {
    private static final double ROTATIONS_TO_VELOCITY = 0; //TODO determine using gear ratio and conversions //Tangential velocity measured in m/s 

    private final TalonFX m_FlywheelMotor = new TalonFX(ShooterConstants.FlyWheel.FLYWHEEL_MOTOR_ID, ShooterConstants.CANBUS);
  
    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    public FlywheeIOReal() {
        m_FlywheelMotor.setNeutralMode(NeutralModeValue.Coast);

        m_FlywheelMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        inputs.velocityMetersPerSecond = m_FlywheelMotor.getVelocity().getValueAsDouble() * ROTATIONS_TO_VELOCITY;
        inputs.accelerationMetersPerSecondSq = m_FlywheelMotor.getAcceleration().getValueAsDouble() * ROTATIONS_TO_VELOCITY;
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
    public void resetVelocity(double velocity) {
        m_FlywheelMotor.setPosition(velocity);
    }
}