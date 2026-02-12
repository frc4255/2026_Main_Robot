package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.sim.SimConstants;

/**
 * Simple physics-ish sim: pivot modeled as a first-order system with damping;
 * roller modeled as a capped acceleration. Units are rotations and rotations/sec.
 */
public class IntakeIOSim implements IntakeIO {
    private double pivotPosRot = SimConstants.IntakeSim.START_PIVOT_ROT;
    private double pivotVelRotPerSec = 0.0;
    private double pivotAppliedVolts = 0.0;

    private double rollerVelRotPerSec = 0.0;
    private double rollerAppliedVolts = 0.0;

    private double lastTimestamp = Timer.getFPGATimestamp();

    @Override
    public void updateInputs(IntakeInputs inputs) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestamp = now;

        // Pivot dynamics
        double pivotAccel = (pivotAppliedVolts / RobotController.getBatteryVoltage()) * SimConstants.IntakeSim.PIVOT_MAX_ACCEL_ROT_PER_SEC2
                - pivotVelRotPerSec * SimConstants.IntakeSim.PIVOT_DAMPING;
        pivotVelRotPerSec += pivotAccel * dt;
        pivotVelRotPerSec = MathUtil.clamp(pivotVelRotPerSec, -SimConstants.IntakeSim.PIVOT_MAX_VEL_ROT_PER_SEC, SimConstants.IntakeSim.PIVOT_MAX_VEL_ROT_PER_SEC);
        pivotPosRot += pivotVelRotPerSec * dt;
        pivotPosRot = MathUtil.clamp(pivotPosRot, SimConstants.IntakeSim.MIN_PIVOT_ROT, SimConstants.IntakeSim.MAX_PIVOT_ROT);

        // Roller dynamics
        double rollerAccel = (rollerAppliedVolts / RobotController.getBatteryVoltage()) * SimConstants.IntakeSim.ROLLER_MAX_ACCEL_ROT_PER_SEC2
                - rollerVelRotPerSec * SimConstants.IntakeSim.ROLLER_DAMPING;
        rollerVelRotPerSec += rollerAccel * dt;
        rollerVelRotPerSec = MathUtil.clamp(rollerVelRotPerSec, -SimConstants.IntakeSim.ROLLER_MAX_VEL_ROT_PER_SEC, SimConstants.IntakeSim.ROLLER_MAX_VEL_ROT_PER_SEC);

        inputs.pivotPositionRot = pivotPosRot;
        inputs.pivotVelocityRotPerSec = pivotVelRotPerSec;
        inputs.pivotAppliedVolts = pivotAppliedVolts;
        inputs.pivotCurrentAmps = Math.abs(pivotAppliedVolts) / RobotController.getBatteryVoltage() * 40.0;

        inputs.rollerVelocityRotPerSec = rollerVelRotPerSec;
        inputs.rollerAppliedVolts = rollerAppliedVolts;
        inputs.rollerCurrentAmps = Math.abs(rollerAppliedVolts) / RobotController.getBatteryVoltage() * 30.0;
    }

    @Override
    public void setPivotVoltage(double volts) {
        pivotAppliedVolts = MathUtil.clamp(volts, -RobotController.getBatteryVoltage(), RobotController.getBatteryVoltage());
    }

    @Override
    public void setRollerPercent(double percent) {
        rollerAppliedVolts = MathUtil.clamp(percent, -1.0, 1.0) * RobotController.getBatteryVoltage();
    }

    @Override
    public void stopPivot() {
        pivotAppliedVolts = 0.0;
    }

    @Override
    public void stopRoller() {
        rollerAppliedVolts = 0.0;
    }

    @Override
    public void resetPivotPositionRotations(double rotations) {
        pivotPosRot = MathUtil.clamp(rotations, SimConstants.IntakeSim.MIN_PIVOT_ROT, SimConstants.IntakeSim.MAX_PIVOT_ROT);
        pivotVelRotPerSec = 0.0;
    }
}
