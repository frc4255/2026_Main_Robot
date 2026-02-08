package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private final ProfiledPIDController pivotPID;
    private final ArmFeedforward pivotFF;

    private static final double deployPosition = 1.0; // rotations TODO tune
    private static final double stowPosition = 0.0;   // rotations TODO tune

    private double pivotGoalRot;

    public Intake() {
        this(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());
    }

    public Intake(IntakeIO io) {
        this.io = io;

        pivotPID = new ProfiledPIDController(
                Constants.Intake.INTAKE_kP,
                Constants.Intake.INTAKE_kI,
                Constants.Intake.INTAKE_kD,
                new TrapezoidProfile.Constraints(
                        Constants.Intake.INTAKE_MAX_VELOCITY,
                        Constants.Intake.INTAKE_MAX_ACCELERATION));
        pivotPID.setTolerance(Constants.Intake.POSITION_TOLERANCE);

        pivotFF = new ArmFeedforward(
                Constants.Intake.INTAKE_kS,
                Constants.Intake.INTAKE_kV,
                Constants.Intake.INTAKE_kA,
                Constants.Intake.INTAKE_kG);

        pivotGoalRot = inputs.pivotPositionRot;
        pivotPID.reset(pivotGoalRot);
    }

    public void intakeFuel() {
        io.setRollerPercent(Constants.Intake.INTAKE_SPEED);
    }

    public void outtakeFuel() {
        io.setRollerPercent(-Constants.Intake.INTAKE_SPEED);
    }

    public void stopRoller() {
        io.stopRoller();
    }

    public void deploy() {
        setPivotGoal(deployPosition);
    }

    public void stow() {
        setPivotGoal(stowPosition);
    }

    public void setPivotGoal(double positionRot) {
        pivotGoalRot = positionRot;
        pivotPID.setGoal(positionRot);
    }

    public boolean atPivotGoal() {
        return pivotPID.atGoal();
    }

    public double getPivotPosition() {
        return inputs.pivotPositionRot;
    }

    public double getRollerCurrent() {
        return inputs.rollerCurrentAmps;
    }

    public double getPivotCurrent() {
        return inputs.pivotCurrentAmps;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);

        double pidOutput = pivotPID.calculate(getPivotPosition());
        double ffOutput = pivotFF.calculate(
                pivotPID.getSetpoint().position,
                pivotPID.getSetpoint().velocity);

        double volts = MathUtil.clamp(pidOutput + ffOutput, -12.0, 12.0);
        io.setPivotVoltage(volts);

        Logger.recordOutput("Intake/PivotPosition", getPivotPosition());
        Logger.recordOutput("Intake/PivotGoal", pivotGoalRot);
        Logger.recordOutput("Intake/PivotOutputVolts", volts);
        Logger.recordOutput("Intake/RollerCurrent", getRollerCurrent());
        Logger.recordOutput("Intake/PivotCurrent", getPivotCurrent());
    }
}
