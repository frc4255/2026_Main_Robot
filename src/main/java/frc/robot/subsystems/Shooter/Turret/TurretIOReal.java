package frc.robot.subsystems.Shooter.Turret;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Shooter.ShooterConstants;

/**
 * Real hardware implementation for the turret pivot using only the TalonFX integrated encoder.
 *
 * <p><b>Startup requirement:</b> The TalonFX integrated encoder is relative — it tracks position
 * from wherever the motor shaft was when {@code setPosition()} was last called. The constructor
 * calls {@code turretMotor.setPosition(0.0)}, which defines the turret's current physical position
 * as zero. <b>The turret MUST be manually positioned at its mechanical zero (forward-facing) before
 * the robot is powered on.</b> Failure to do so will cause all auto-aim setpoints to be offset
 * by the startup error.
 */
public class TurretIOReal implements TurretIO {
    private static final double TWO_PI = 2.0 * Math.PI;

    private final TalonFX turretMotor =
            new TalonFX(ShooterConstants.Turret.TURRET_MOTOR_ID, ShooterConstants.CANBUS);

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    private double lastPositionRad = 0.0;
    private double lastVelocityRadPerSec = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    public TurretIOReal() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = ShooterConstants.Turret.TURRET_OPEN_LOOP_RAMP_SECONDS;
        config.OpenLoopRamps.VoltageOpenLoopRampPeriod = ShooterConstants.Turret.TURRET_OPEN_LOOP_RAMP_SECONDS;
        config.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod =
                ShooterConstants.Turret.TURRET_CLOSED_LOOP_RAMP_SECONDS;
        config.ClosedLoopRamps.VoltageClosedLoopRampPeriod =
                ShooterConstants.Turret.TURRET_CLOSED_LOOP_RAMP_SECONDS;
        turretMotor.getConfigurator().apply(config);

        turretMotor.setNeutralMode(NeutralModeValue.Coast);
        // Zero the encoder at startup. The turret must be at its mechanical zero position
        // (forward-facing) when the robot is powered on — see class Javadoc.
        turretMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.25) {
            dt = 0.02; // fall back to nominal loop time
        }
        lastTimestamp = now;

        double motorRotations = turretMotor.getPosition().getValueAsDouble();
        double measuredPositionRad = (motorRotations / ShooterConstants.Turret.TURRET_MOTOR_GEAR_RATIO) * TWO_PI;

        if (ShooterConstants.Turret.MAX_ANGLE_RAD > ShooterConstants.Turret.MIN_ANGLE_RAD) {
            measuredPositionRad = MathUtil.clamp(
                    measuredPositionRad,
                    ShooterConstants.Turret.MIN_ANGLE_RAD,
                    ShooterConstants.Turret.MAX_ANGLE_RAD);
        }

        double velocityRadPerSec = lastVelocityRadPerSec;
        double accelerationRadPerSecSq = inputs.accelerationRadPerSecSq;
        if (dt > 1e-4) {
            velocityRadPerSec = (measuredPositionRad - lastPositionRad) / dt;
            accelerationRadPerSecSq = (velocityRadPerSec - lastVelocityRadPerSec) / dt;
        }

        inputs.positionRad = measuredPositionRad;
        inputs.velocityRadPerSec = velocityRadPerSec;
        inputs.accelerationRadPerSecSq = accelerationRadPerSecSq;
        inputs.appliedVolts = turretMotor.getMotorVoltage().getValueAsDouble();
        inputs.currentAmps = turretMotor.getStatorCurrent().getValueAsDouble();
        inputs.motorPositionRotations = motorRotations;

        lastPositionRad = measuredPositionRad;
        lastVelocityRadPerSec = velocityRadPerSec;
    }

    @Override
    public void setVoltage(double volts) {
        turretMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = percent;
        turretMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        turretMotor.stopMotor();
    }

    @Override
    public void resetPositionRadians(double positionRadians) {
        double targetRotations = (positionRadians / TWO_PI) * ShooterConstants.Turret.TURRET_ENCODER_GEAR_RATIO;
        turretMotor.setPosition(targetRotations);
        lastPositionRad = positionRadians;
        lastVelocityRadPerSec = 0.0;
    }
}
