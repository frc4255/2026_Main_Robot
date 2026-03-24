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
 * <p><b>Convention:</b> The raw encoder is CW-positive, but all software values are converted to
 * WPILib's CCW-positive convention. A 180° mount offset is applied so software 0° = forward-facing
 * (the encoder physically reads 0 when facing backward).
 *
 * <p><b>Startup requirement:</b> The constructor zeros the encoder, which assumes the turret is
 * physically at its backward-facing rest position (encoder zero). The mount offset then maps this
 * to the correct software angle. If the turret is NOT at its rest position on startup, call
 * {@code resetPositionRadians()} with the actual angle.
 */
public class TurretIOReal implements TurretIO {
    private static final double TWO_PI = 2.0 * Math.PI;
    /** Mount offset: encoder reads 0 when facing backward, software 0 = forward. */
    private static final double MOUNT_OFFSET_RAD = ShooterConstants.Turret.TURRET_MOUNT_OFFSET_RAD;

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
        // Negate for CCW-positive (WPILib convention) and subtract mount offset
        // (encoder 0° = backward, software 0° = forward).
        double measuredPositionRad =
                -(motorRotations / ShooterConstants.Turret.TURRET_MOTOR_GEAR_RATIO) * TWO_PI
                - MOUNT_OFFSET_RAD;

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
        // Negate: positive software volts = CCW rotation, but motor CW = positive encoder,
        // so we invert the command to match the negated encoder convention.
        turretMotor.setControl(voltageRequest.withOutput(-volts));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = -percent; // Negate to match CCW-positive convention
        turretMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        turretMotor.stopMotor();
    }

    @Override
    public void resetPositionRadians(double positionRadians) {
        // Reverse the conversion applied in updateInputs:
        //   software = -(motor / gearRatio) * 2π - mountOffset
        //   motor = -(software + mountOffset) / 2π * gearRatio
        double targetRotations = -(positionRadians + MOUNT_OFFSET_RAD) / TWO_PI
                * ShooterConstants.Turret.TURRET_MOTOR_GEAR_RATIO;
        turretMotor.setPosition(targetRotations);
        lastPositionRad = positionRadians;
        lastVelocityRadPerSec = 0.0;
    }
}
