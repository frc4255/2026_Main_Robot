package frc.robot.subsystems.Shooter;

import java.util.function.Supplier;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.StateManager;

public class Flywheel extends SubsystemBase{

    PIDController m_PIDController =
        new PIDController(ShooterConstants.FlyWheel.FLYWHEEL_P, 0, 0);

    SimpleMotorFeedforward m_FeedforwardController =
        new SimpleMotorFeedforward(0, 0.00174, 0);

    private final TalonFX m_FlyWheelMotor = new TalonFX(ShooterConstants.FlyWheel.FLYWHEEL_MOTOR_ID);

    private VoltageOut m_Request = new VoltageOut(0.0);

    private boolean activated = false;
    private boolean shooting = false;

    private Supplier<RobotStateMachine> stateMachineSupplier;
    private Supplier<Pose2d> poseSupplier;

    public Flywheel(Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this.stateMachineSupplier = stateMachineSupplier;
        this.poseSupplier = poseSupplier;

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

    public boolean isReady() {
        return m_PIDController.atSetpoint();
    }
    private void setFlywheelSpeed(double speedRequest) {
        m_FlyWheelMotor.setControl(m_Request.withOutput(
            m_PIDController.calculate(getFlywheelRPM(), speedRequest) +
                m_FeedforwardController.calculate(speedRequest)
        ));
    }

    @Override
    public void periodic() {

        if (!activated) {
            m_FlyWheelMotor.stopMotor();
            return;
        }

        switch (stateMachineSupplier.get()) {
            case NORMAL:

                if (Utils.getDistance(poseSupplier) <= 5) {
                    setFlywheelSpeeds(4000, 4000);
                    break;
                }
                
                if (!shooting) {
                    m_LeftFlywheelMotor.stopMotor();
                    m_RightFlywheelMotor.stopMotor();
                    break;
                }

                setFlywheelSpeeds(6500, 6500);
                break;
            case SHUTTLE:
                if (!shooting) {
                    m_LeftFlywheelMotor.stopMotor();
                    m_RightFlywheelMotor.stopMotor();
                    break;
                }

                setFlywheelSpeeds(6500, 6500);
                break;
            case A10BRRRRR:
                setFlywheelSpeeds(3000, 3000);
                break;
            case AMP: //The shooter should never ramp up when AMPing
                break;
        }
    }
}