package frc.robot.subsystems.Shooter.Flywheel;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.util.Calculator;
import frc.lib.util.FlippingUtil;
import frc.robot.FieldLayout;
import frc.robot.StateManager.RobotStateMachine;
import frc.robot.subsystems.Shooter.ShooterConstants;

import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase{

    private final FlywheelIO io;

    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

    PIDController m_PIDController =
        new PIDController(ShooterConstants.FlyWheel.FLYWHEEL_kP, 0, 0);

    SimpleMotorFeedforward m_FeedforwardController =
        new SimpleMotorFeedforward(ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kS, 
                                    ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kV, 
                                    ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kA);

    private boolean activated = false;
    private boolean shooting = false;

    private double flyWheelSpeedRequest = 0;

    private Supplier<RobotStateMachine> stateMachineSupplier;
    private Supplier<Pose2d> poseSupplier;

    public Flywheel(Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new FlywheeIOReal() : new FlywheeIOSim(), stateMachineSupplier, poseSupplier);
    }

    public Flywheel(FlywheelIO io, Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.stateMachineSupplier = stateMachineSupplier;
        this.poseSupplier = poseSupplier;

        m_PIDController.setTolerance(200); //TODO Tune this
    }

    public double getFlywheelRPM() {
        return inputs.velocityRpm;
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
        io.updateInputs(inputs);
        Logger.processInputs("Flywheel", inputs);
    }

    private void setFlywheelSpeed(double speedRequest) {
        double outputVolts =
            m_PIDController.calculate(getFlywheelRPM(), speedRequest)
                + m_FeedforwardController.calculate(speedRequest);
        io.setVoltage(MathUtil.clamp(outputVolts, -12.0, 12.0));
    }

    @Override
    public void periodic() {
        updateInputs();

        if (!activated) {
            io.stop();
            return;
        }

        switch (stateMachineSupplier.get()) {
            case NORMAL:
                if (!shooting) {
                    setFlywheelSpeed(4000);
                    break;
                }

                setFlywheelSpeed(flyWheelSpeedRequest);
                break;
            case SHUTTLE:
                if (!shooting) {
                    io.stop();
                    break;
                }

                setFlywheelSpeed(6500);
                break;



            case SHOOTING:
                double poseX = poseSupplier.get().getX();
                boolean correctSideOfHub = false;
                if (DriverStation.getAlliance().isPresent()) {
                    Alliance alliance = DriverStation.getAlliance().get();
                    if (alliance == Alliance.Blue) {
                        correctSideOfHub = poseX <= FieldLayout.ALLIANCE_LINE;
                    } else if (alliance == Alliance.Red) {
                        correctSideOfHub = poseX >= FlippingUtil.flipX(FieldLayout.ALLIANCE_LINE);
                    }
                }

                if (Calculator.getdistanceFromFieldElement(poseSupplier, FieldLayout.Hub.HUB_CENTER) <= 5
                    && correctSideOfHub) { //TODO Tune distance and alliance line logic

                    setFlywheelSpeed(flyWheelSpeedRequest);
                                }
                else {
                    io.stop();
                }
                
                break;


            case DEFENSE: //The shooter shouldn't be powered when Defending 
                io.stop();
                break;
        }
    }
}
