package frc.robot.subsystems.Shooter.Flywheel;

import java.util.function.Supplier;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.motorcontrol.Talon;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.util.Calculator;
import frc.lib.util.FlippingUtil;
import frc.robot.Constants;
import frc.robot.FieldLayout;
import frc.robot.StateManager;
import frc.robot.StateManager.RobotStateMachine;
import frc.robot.subsystems.Shooter.ShooterConstants;

import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase{

    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

    PIDController m_PIDController =
        new PIDController(ShooterConstants.FlyWheel.FLYWHEEL_P, 0, 0);

    SimpleMotorFeedforward m_FeedforwardController =
        new SimpleMotorFeedforward(0, 0.00174, 0);

    private final TalonFX m_FlyWheelMotor = new TalonFX(ShooterConstants.FlyWheel.FLYWHEEL_MOTOR_ID);

    private final TalonFXConfiguration m_FlywheelConfiguration = new TalonFXConfiguration();
    
    private VoltageOut m_Request = new VoltageOut(0.0);

    private boolean activated = false;
    private boolean shooting = false;

    private double flyWheelSpeedRequest = 0;

    private Supplier<RobotStateMachine> stateMachineSupplier;
    private Supplier<Pose2d> poseSupplier;

    public Flywheel(Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this.stateMachineSupplier = stateMachineSupplier;
        this.poseSupplier = poseSupplier;

        m_FlyWheelMotor.setNeutralMode(NeutralModeValue.Coast);

        m_PIDController.setTolerance(200); //TODO Tune this
    }

    public double getFlywheelRPM() {
        return (m_FlyWheelMotor.getVelocity().getValueAsDouble() * 60) / 0.8;
    }

    public void start() {
        activated = true;
    }

    public void shoot() {
        shooting = true;
        activated = true;

    }

    public void Idle() {
        shooting = false;
    }

    public void stop() {
        activated = false;
    }

    public void speedRequest(double speedRequest) {
        flyWheelSpeedRequest = speedRequest;
    }

    public boolean isReady() {
        return m_PIDController.atSetpoint();
    }

    private void updateInputs() {
        inputs.velocityMetersPerSecond = m_FlyWheelMotor.getVelocity().getValueAsDouble();
        inputs.accelerationMetersPerSecondSq = m_FlyWheelMotor.getAcceleration().getValueAsDouble();
        inputs.appliedVolts = m_FlyWheelMotor.getMotorVoltage().getValueAsDouble();
        inputs.currentAmps = m_FlyWheelMotor.getStatorCurrent().getValueAsDouble();
        Logger.processInputs("Flywheel", inputs);
    }

    private void setFlywheelSpeed(double speedRequest) {
        m_FlyWheelMotor.setControl(m_Request.withOutput(
            m_PIDController.calculate(getFlywheelRPM(), speedRequest) +
                m_FeedforwardController.calculate(speedRequest)
        ));
    }

    @Override
    public void periodic() {
        updateInputs();

        if (!activated) {
            m_FlyWheelMotor.setControl(m_Request.withOutput(0));
            return;
        }

        switch (stateMachineSupplier.get()) {
            case NORMAL:

                if (Calculator.getdistanceFromFieldElement(poseSupplier, FieldLayout.Hub.HUB_CENTER) >= 5) {

                    setFlywheelSpeed( 4000);
                    break;
                }
                
                if (!shooting) {
                    m_FlyWheelMotor.setControl(m_Request.withOutput(0));
                    break;
                }

                setFlywheelSpeed(500);
                break;
            case SHUTTLE:
                if (!shooting) {
                    m_FlyWheelMotor.setControl(m_Request.withOutput(0));
                    break;
                }

                setFlywheelSpeed(6500);
                break;



            case SHOOTING:
                if (Calculator.getdistanceFromFieldElement(poseSupplier, FieldLayout.Hub.HUB_CENTER) <= 5
                    && (poseSupplier.get().getX() <= FieldLayout.ALLIANCE_LINE 
                        && poseSupplier.get().getX() >= FlippingUtil.flipX(
                                FieldLayout.ALLIANCE_LINE))) { //TODO Tune value for 5

                    setFlywheelSpeed(flyWheelSpeedRequest);
                    break;
                                }

                break;
            case DEFENSE: //The shooter shouldn't be powered when Defending 
                break;
        }
    }
}
