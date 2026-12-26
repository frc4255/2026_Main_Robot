package frc.robot.subsystems.Shooter.Turret;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.sim.SimConstants;

public class TurretIOSim implements TurretIO {
    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double DAMPING_COEFFICIENT = 1.0;

    private double positionRad = SimConstants.TurretSim.START_ANGLE_RAD;
    private double velocityRadPerSec = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(TurretIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / RobotController.getBatteryVoltage())
                * SimConstants.TurretSim.MAX_ACCELERATION_RAD_PER_SEC_SQ
                - velocityRadPerSec * SimConstants.TurretSim.DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
                velocityRadPerSec,
                -SimConstants.TurretSim.MAX_VELOCITY_RAD_PER_SEC,
                SimConstants.TurretSim.MAX_VELOCITY_RAD_PER_SEC);

        positionRad += velocityRadPerSec * dt;
        positionRad = MathUtil.clamp(positionRad, ShooterConstants.Turret.MIN_ANGLE_RAD,
                ShooterConstants.Turret.MAX_ANGLE_RAD);

        inputs.positionRad = positionRad;
        inputs.velocityRadPerSec = velocityRadPerSec;
        inputs.accelerationRadPerSecSq = acceleration;
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(appliedVolts) / RobotController.getBatteryVoltage() * 60.0;
        // Mirrors what turretMotor.getPosition() returns on real hardware: cumulative rotations
        // since last setPosition(), with no 0-1 wrapping.
        // Reverse of TurretIOReal's conversion: software = -(motor/gear)*2π - mountOffset
        // => motor = -(software + mountOffset) / 2π * gear
        inputs.motorPositionRotations = -(positionRad + ShooterConstants.Turret.TURRET_MOUNT_OFFSET_RAD)
                / TWO_PI * ShooterConstants.Turret.TURRET_MOTOR_GEAR_RATIO;
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = MathUtil.clamp(
                volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void runOpenLoop(double percent) {
        appliedVolts = MathUtil.clamp(percent, -1.0, 1.0) * RobotController.getBatteryVoltage();
    }

    @Override
    public void stop() {
        appliedVolts = 0.0;
    }

    @Override
    public void resetPositionRadians(double positionRadians) {
        positionRad = MathUtil.clamp(
                positionRadians, ShooterConstants.Turret.MIN_ANGLE_RAD, ShooterConstants.Turret.MAX_ANGLE_RAD);
        velocityRadPerSec = 0.0;
    }
}
