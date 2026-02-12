package frc.robot.subsystems.Shooter.Pivot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.sim.SimConstants;

public class PivotIOSim implements PivotIO {
    private static final double TWO_PI = 2.0 * Math.PI;
    private static final double DAMPING_COEFFICIENT = 1.0;

    private double positionRad = SimConstants.PivotSim.START_ANGLE_RAD;
    private double velocityRadPerSec = 0.0;
    private double appliedVolts = 0.0;
    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(PivotIOInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        double acceleration = (appliedVolts / RobotController.getBatteryVoltage())
                * SimConstants.PivotSim.MAX_ACCELERATION_RAD_PER_SEC_SQ
                - velocityRadPerSec * SimConstants.PivotSim.DAMPING_COEFFICIENT;

        velocityRadPerSec += acceleration * dt;
        velocityRadPerSec = MathUtil.clamp(
                velocityRadPerSec,
                -SimConstants.PivotSim.MAX_VELOCITY_RAD_PER_SEC,
                SimConstants.PivotSim.MAX_VELOCITY_RAD_PER_SEC);

        positionRad += velocityRadPerSec * dt;
        positionRad = MathUtil.clamp(positionRad, ShooterConstants.Pivot.MIN_ANGLE_RAD,
                ShooterConstants.Pivot.MAX_ANGLE_RAD);

        inputs.positionRad = positionRad;
        inputs.velocityRadPerSec = velocityRadPerSec;
        inputs.accelerationRadPerSecSq = acceleration;
        inputs.appliedVolts = appliedVolts;
        inputs.currentAmps = Math.abs(appliedVolts) / RobotController.getBatteryVoltage() * 60.0;
        inputs.encoder0AbsoluteRot = MathUtil.inputModulus(
                (positionRad / TWO_PI) * ShooterConstants.Pivot.ENCODER0_GEAR_RATIO, 0.0, 1.0);
        inputs.encoder1AbsoluteRot = MathUtil.inputModulus(
                (positionRad / TWO_PI) * ShooterConstants.Pivot.ENCODER1_GEAR_RATIO, 0.0, 1.0);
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
                positionRadians, ShooterConstants.Pivot.MIN_ANGLE_RAD, ShooterConstants.Pivot.MAX_ANGLE_RAD);
        velocityRadPerSec = 0.0;
    }
}
