package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.math.Conversions;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
    private final TalonFX rollerMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_1);
    private final TalonFX extensionMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_0);

    private final VoltageOut extensionVoltage = new VoltageOut(0.0);
    private final VoltageOut rollerVoltage = new VoltageOut(0.0);

    public IntakeIOReal() {
        TalonFXConfiguration extensionConfig = new TalonFXConfiguration();
        extensionConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = Constants.Intake.EXTENSION_OPEN_LOOP_RAMP_SECONDS;
        extensionConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = Constants.Intake.EXTENSION_OPEN_LOOP_RAMP_SECONDS;
        extensionConfig.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod =
                Constants.Intake.EXTENSION_CLOSED_LOOP_RAMP_SECONDS;
        extensionConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
                Constants.Intake.EXTENSION_CLOSED_LOOP_RAMP_SECONDS;
        extensionMotor.getConfigurator().apply(extensionConfig);

        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        // Explicitly force no roller ramping.
        rollerConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = 0.0;
        rollerConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.0;
        rollerMotor.getConfigurator().apply(rollerConfig);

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
        double clampedPercent = Math.max(-1.0, Math.min(1.0, percent));
        rollerMotor.setControl(rollerVoltage.withOutput(clampedPercent * RobotController.getBatteryVoltage()));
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
