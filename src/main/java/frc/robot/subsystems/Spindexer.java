package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import org.littletonrobotics.junction.Logger;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;


public class Spindexer extends SubsystemBase {

    private final TalonFX m_rollerMotor;
    private final TalonFX m_spindexerMotor;

    private final CurrentLimitsConfigs rollerCurrentLimit;
    private final CurrentLimitsConfigs spindexerCurrentLimit;

    private final ProfiledPIDController spindexerVelocityPID;
    private double spindexerVelocityGoal;


    
    public Spindexer() {

        rollerCurrentLimit = new CurrentLimitsConfigs();
        spindexerCurrentLimit = new CurrentLimitsConfigs();

        rollerCurrentLimit.StatorCurrentLimit = Constants.Spindexer.ROLLER_CURRENT_LIMIT;
        rollerCurrentLimit.StatorCurrentLimitEnable = true;
        rollerCurrentLimit.SupplyCurrentLimit = Constants.Spindexer.ROLLER_STATOR;
        rollerCurrentLimit.SupplyCurrentLimitEnable = true;

        spindexerCurrentLimit.StatorCurrentLimit = Constants.Spindexer.SPINDEXER_CURRENT_LIMIT;
        spindexerCurrentLimit.StatorCurrentLimitEnable = true;
        spindexerCurrentLimit.SupplyCurrentLimit = Constants.Spindexer.SPINDEXER_STATOR;
        spindexerCurrentLimit.SupplyCurrentLimitEnable = true;

        m_rollerMotor = new TalonFX(Constants.Spindexer.SPINDEXER_MOTOR_ID_0); 
        m_spindexerMotor = new TalonFX(Constants.Spindexer.SPINDEXER_MOTOR_ID_1);

        m_rollerMotor.getConfigurator().apply(rollerCurrentLimit);
        m_spindexerMotor.getConfigurator().apply(spindexerCurrentLimit);

        spindexerVelocityPID = new ProfiledPIDController(
        Constants.Spindexer.SPINDEXER_kP, Constants.Spindexer.SPINDEXER_kI, Constants.Spindexer.SPINDEXER_kD,
        new TrapezoidProfile.Constraints(Constants.Spindexer.SPINDEXER_MAX_VELOCITY, Constants.Spindexer.SPINDEXER_MAX_ACCELERATION)
        );

        spindexerVelocityPID.setTolerance(Constants.Spindexer.SPINDEXER_VELOCITY_TOLERANCE);
        spindexerVelocityGoal = 0.0;
        spindexerVelocityPID.reset(getSpindexerVelocity());
    }

    public void runRoller() {
       m_rollerMotor.set(Constants.Spindexer.ROLLER_SPEED);
   }


   public void stopRoller() {
       m_rollerMotor.set(0.0);
   }


   public void setSpindexerVelocity(double velocity) {
       spindexerVelocityGoal = velocity;
       spindexerVelocityPID.setGoal(velocity);
   }


   public void runSpindexer() {
       setSpindexerVelocity(Constants.Spindexer.SPINDEXER_VELOCITY);
       runRoller();
   }


   public void runSpindexerReverse() {
       setSpindexerVelocity(-Constants.Spindexer.SPINDEXER_VELOCITY);
   }


   public void stopSpindexer() {
       setSpindexerVelocity(0.0);
       stopRoller();
   }


   public boolean spindexerAtGoal() {
       return spindexerVelocityPID.atGoal();
   }


   public double getSpindexerVelocity() {
       return m_spindexerMotor.getVelocity().getValueAsDouble();
   }


   @Override
   public void periodic() {


       double pidOutput = spindexerVelocityPID.calculate(getSpindexerVelocity());
       m_spindexerMotor.set(pidOutput);


       Logger.recordOutput("Spindexer/SpindexerVelocity", getSpindexerVelocity());
       Logger.recordOutput("Spindexer/SpindexerVelocityGoal", spindexerVelocityGoal);
       Logger.recordOutput("Spindexer/RollerRotateOutput", pidOutput);


       Logger.recordOutput(
           "Spindexer/RollerSpinCurrent",
           m_rollerMotor.getStatorCurrent().getValueAsDouble()
       );
       Logger.recordOutput(
           "Spindexer/RotateCurrent",
           m_rollerMotor.getStatorCurrent().getValueAsDouble()
       );
   }


  
}





