package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.wpilibj.RobotController;
import frc.lib.math.Conversions;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {
    private final TalonFX rollerMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_1);
    private final TalonFX extensionMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_0);
    private final CANcoder extensionEncoder = new CANcoder(Constants.Intake.INTAKE_ENCODER_ID, Constants.CANBUS);

    private final VoltageOut extensionVoltage = new VoltageOut(0.0);
    private final VoltageOut rollerVoltage = new VoltageOut(0.0);

    public IntakeIOReal() {
        CANcoderConfiguration extensionEncoderConfig = new CANcoderConfiguration();
        extensionEncoderConfig.MagnetSensor.SensorDirection = Constants.Intake.EXTENSION_ENCODER_SENSOR_DIRECTION;
        extensionEncoder.getConfigurator().apply(extensionEncoderConfig);

        TalonFXConfiguration extensionConfig = new TalonFXConfiguration();
        extensionConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = Constants.Intake.EXTENSION_VOLTAGE_RAMP_SECONDS;
        extensionConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
                Constants.Intake.EXTENSION_VOLTAGE_RAMP_SECONDS;
        extensionMotor.getConfigurator().apply(extensionConfig);

        TalonFXConfiguration rollerConfig = new TalonFXConfiguration();
        // Explicitly force no roller ramping.
        rollerConfig.OpenLoopRamps.VoltageOpenLoopRampPeriod = 0.0;
        rollerConfig.ClosedLoopRamps.VoltageClosedLoopRampPeriod = 0.0;
        rollerMotor.getConfigurator().apply(rollerConfig);

        rollerMotor.setNeutralMode(NeutralModeValue.Coast);
        extensionMotor.setNeutralMode(NeutralModeValue.Coast);
        if (Constants.Intake.RESET_EXTENSION_ENCODER_ON_BOOT) {
            extensionEncoder.setPosition(0.0);
        }
    }

    @Override
    public void updateInputs(IntakeInputs inputs) {
        double extensionPositionRotations = extensionEncoder.getPosition().getValueAsDouble();
        double extensionVelocityRotPerSec = extensionEncoder.getVelocity().getValueAsDouble();
        inputs.extensionPositionRotations = extensionPositionRotations;
        inputs.extensionVelocityRotPerSec = extensionVelocityRotPerSec;
        inputs.extensionAbsolutePositionRotations = extensionEncoder.getAbsolutePosition().getValueAsDouble();
        inputs.extensionPositionMeters = pinionRotationsToRackMeters(extensionPositionRotations);
        inputs.extensionVelocityMetersPerSec =
                pinionRotationsPerSecondToRackMetersPerSecond(extensionVelocityRotPerSec);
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
    public void setRollerVoltage(double volts) {
        double clampedVolts = Math.max(-RobotController.getBatteryVoltage(),
                Math.min(RobotController.getBatteryVoltage(), volts));
        rollerMotor.setControl(rollerVoltage.withOutput(clampedVolts));
    }

    @Override
    public void setRollerPercent(double percent) {
        double clampedPercent = Math.max(-1.0, Math.min(1.0, percent));
        setRollerVoltage(clampedPercent * RobotController.getBatteryVoltage());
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
        extensionEncoder.setPosition(rackMetersToPinionRotations(positionMeters));
    }

    private double pinionRotationsToRackMeters(double pinionRotations) {
        return Conversions.rotationsToMeters(pinionRotations, Constants.Intake.RACK_METERS_PER_PINION_ROTATION);
    }

    private double pinionRotationsPerSecondToRackMetersPerSecond(double pinionRotationsPerSecond) {
        return Conversions.RPSToMPS(
                pinionRotationsPerSecond, Constants.Intake.RACK_METERS_PER_PINION_ROTATION);
    }

    private double rackMetersToPinionRotations(double rackMeters) {
        return Conversions.metersToRotations(rackMeters, Constants.Intake.RACK_METERS_PER_PINION_ROTATION);
    }
}
