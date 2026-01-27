package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

import org.littletonrobotics.junction.Logger;


public class Intake extends SubsystemBase {
    
private final TalonFX rollerMotor;
private final TalonFX pivotMotor;

private final ProfiledPIDController pivotPID;
private final ArmFeedforward pivotFF;

private final static double deployPosition = 1.0; //TODO TUNE
private final static double stowPosition = 0.0; //TODO TUNE

private double pivotGoal;

    public Intake() {
    rollerMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_0);
    pivotMotor = new TalonFX(Constants.Intake.INTAKE_MOTOR_ID_1);

    pivotPID = new ProfiledPIDController(Constants.Intake.INTAKE_kP, Constants.Intake.INTAKE_kI, Constants.Intake.INTAKE_kD, 
    new TrapezoidProfile.Constraints(Constants.Intake.INTAKE_MAX_VELOCITY, Constants.Intake.INTAKE_MAX_ACCELERATION));

    pivotPID.setTolerance(Constants.Intake.POSITION_TOLERANCE);

    pivotFF = new ArmFeedforward(Constants.Intake.INTAKE_kS, Constants.Intake.INTAKE_kV, Constants.Intake.INTAKE_kA, Constants.Intake.INTAKE_kG);
    
    pivotGoal = getPivotPosition();
    pivotPID.reset(pivotGoal);
    }

    public void intakeFuel() {
        rollerMotor.set(Constants.Intake.INTAKE_SPEED);
    }

    public void outtakeFuel() {
        rollerMotor.set(-Constants.Intake.INTAKE_SPEED);
    }

    public void stopRoller() {
        rollerMotor.set(0.0);
    }

    public void deploy() {
        setPivotGoal(deployPosition);
    }

    public void stow() {
        setPivotGoal(stowPosition);
    }

     public void setPivotGoal(double position) {
        pivotGoal = position;
        pivotPID.setGoal(position);
    }

    public boolean atPivotGoal() {
        return pivotPID.atGoal();
    }

    public double getPivotPosition() {
        return pivotMotor.getPosition().getValueAsDouble();
    }


    public double getRollerCurrent() {
        return rollerMotor.getTorqueCurrent().getValueAsDouble();
    }

    public double getPivotCurrent() {
        return pivotMotor.getTorqueCurrent().getValueAsDouble();
    }

    @Override
    public void periodic() {
        double pidOutput = pivotPID.calculate(getPivotPosition());

        double ffOutput = pivotFF.calculate(
            pivotPID.getSetpoint().position,
            pivotPID.getSetpoint().velocity
        );

        double output = pidOutput + ffOutput;

        pivotMotor.set(output);

        Logger.recordOutput("Intake/PivotPosition", getPivotPosition());
        Logger.recordOutput("Intake/PivotGoal", pivotGoal);
        Logger.recordOutput("Intake/PivotOutput", output);

        Logger.recordOutput("Intake/RollerCurrent", getRollerCurrent());
        Logger.recordOutput("Intake/PivotCurrent", getPivotCurrent());
    }



}

