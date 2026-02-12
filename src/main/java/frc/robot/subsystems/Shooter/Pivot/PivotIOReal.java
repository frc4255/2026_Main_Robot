package frc.robot.subsystems.Shooter.Pivot;

import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Shooter.ShooterConstants;

public class PivotIOReal implements PivotIO {
    private static final double TWO_PI = 2.0 * Math.PI;

    private final TalonFX pivotMotor =
            new TalonFX(ShooterConstants.Pivot.PIVOT_MOTOR_ID, ShooterConstants.CANBUS);
    private final CANcoder encoder0 =
            new CANcoder(ShooterConstants.Pivot.ENCODER_ID_0, ShooterConstants.CANBUS);
    private final CANcoder encoder1 =
            new CANcoder(ShooterConstants.Pivot.ENCODER_ID_1, ShooterConstants.CANBUS);

    private final VoltageOut voltageRequest = new VoltageOut(0.0);
    private final DutyCycleOut dutyCycleRequest = new DutyCycleOut(0.0);

    private double positionOffsetRad = 0.0;
    private double lastPositionRad = 0.0;
    private double lastVelocityRadPerSec = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    public PivotIOReal() {
        pivotMotor.setNeutralMode(NeutralModeValue.Coast);
        pivotMotor.setPosition(0.0);
    }

    @Override
    public void updateInputs(PivotIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.25) {
            dt = 0.02; // fall back to nominal loop time
        }
        lastTimestamp = now;

        double rawEncoder0Rot = encoder0.getAbsolutePosition().getValueAsDouble();
        double rawEncoder1Rot = encoder1.getAbsolutePosition().getValueAsDouble();

        double absoluteAngleRad = resolveTurretAngleRad(rawEncoder0Rot, rawEncoder1Rot);
        double measuredPositionRad;
        if (ShooterConstants.Pivot.MAX_ANGLE_RAD <= ShooterConstants.Pivot.MIN_ANGLE_RAD) {
            measuredPositionRad = absoluteAngleRad - positionOffsetRad;
        } else {
            measuredPositionRad = MathUtil.clamp(
                    absoluteAngleRad - positionOffsetRad,
                    ShooterConstants.Pivot.MIN_ANGLE_RAD,
                    ShooterConstants.Pivot.MAX_ANGLE_RAD);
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
        inputs.appliedVolts = pivotMotor.getMotorVoltage().getValueAsDouble();
        inputs.currentAmps = pivotMotor.getStatorCurrent().getValueAsDouble();
        inputs.encoder0AbsoluteRot = rawEncoder0Rot;
        inputs.encoder1AbsoluteRot = rawEncoder1Rot;

        lastPositionRad = measuredPositionRad;
        lastVelocityRadPerSec = velocityRadPerSec;
    }

    @Override
    public void setVoltage(double volts) {
        pivotMotor.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void runOpenLoop(double percent) {
        dutyCycleRequest.Output = percent;
        pivotMotor.setControl(dutyCycleRequest);
    }

    @Override
    public void stop() {
        pivotMotor.stopMotor();
    }

    @Override
    public void resetPositionRadians(double positionRadians) {
        double currentAngleRad = resolveTurretAngleRad(
                encoder0.getAbsolutePosition().getValueAsDouble(),
                encoder1.getAbsolutePosition().getValueAsDouble());
        positionOffsetRad = currentAngleRad - positionRadians;
        lastPositionRad = positionRadians;
        lastVelocityRadPerSec = 0.0;
    }

    private double resolveTurretAngleRad(double encoder0Rot, double encoder1Rot) {
        double ratio0 = Math.max(ShooterConstants.Pivot.ENCODER0_GEAR_RATIO, 1e-6);
        double ratio1 = Math.max(ShooterConstants.Pivot.ENCODER1_GEAR_RATIO, 1e-6);

        double minAngle = ShooterConstants.Pivot.MIN_ANGLE_RAD;
        double maxAngle = ShooterConstants.Pivot.MAX_ANGLE_RAD;
        if (maxAngle <= minAngle) {
            minAngle = -Math.PI;
            maxAngle = Math.PI;
        }
        double minRot = minAngle / TWO_PI;
        double maxRot = maxAngle / TWO_PI;

        int minTurns0 = (int) Math.floor(minRot * ratio0 - encoder0Rot);
        int maxTurns0 = (int) Math.ceil(maxRot * ratio0 - encoder0Rot);

        double bestRotations = minRot;
        double bestError = Double.POSITIVE_INFINITY;

        for (int turn = minTurns0; turn <= maxTurns0; turn++) {
            double candidateRotations = (encoder0Rot + turn) / ratio0;
            if (candidateRotations < minRot - 1e-9 || candidateRotations > maxRot + 1e-9) {
                continue;
            }

            double expectedEncoder1 = MathUtil.inputModulus(candidateRotations * ratio1, 0.0, 1.0);
            double wrappedError = Math.abs(MathUtil.inputModulus(
                    encoder1Rot - expectedEncoder1, -0.5, 0.5));

            if (wrappedError < bestError) {
                bestError = wrappedError;
                bestRotations = candidateRotations;
            }
        }

        return bestRotations * TWO_PI;
    }
}
