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
import frc.robot.TestModeUtil;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Shooter.ShooterConstants;

import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase{

    private static final double TWO_PI = 2.0 * Math.PI;

    private static double rpmToRadPerSec(double rpm) {
        return rpm * TWO_PI / 60.0;
    }

    private static double perRpmToPerRadPerSec(double gainPerRpm) {
        return gainPerRpm * 60.0 / TWO_PI;
    }

    private final FlywheelIO io;

    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

    private final PIDController m_PIDController;

    private final SimpleMotorFeedforward m_FeedforwardController;

    private boolean activated = false;
    private boolean shooting = false;

    private double flyWheelSpeedRequestRadPerSec = 0;

    private Supplier<RobotStateMachine> stateMachineSupplier;
    private Supplier<Pose2d> poseSupplier;

    public Flywheel(Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new FlywheeIOReal() : new FlywheeIOSim(), stateMachineSupplier, poseSupplier);
    }

    public Flywheel(FlywheelIO io, Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.stateMachineSupplier = stateMachineSupplier;
        this.poseSupplier = poseSupplier;

        boolean isReal = RobotBase.isReal();
        double kP = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_kP
                : SimConstants.Tuning.Flywheel.FLYWHEEL_kP;
        double kS = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kS
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kS;
        double kV = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kV
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kV;
        double kA = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kA
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kA;

        m_PIDController = new PIDController(perRpmToPerRadPerSec(kP), 0, 0);
        m_FeedforwardController = new SimpleMotorFeedforward(
                kS,
                perRpmToPerRadPerSec(kV),
                perRpmToPerRadPerSec(kA));

        m_PIDController.setTolerance(rpmToRadPerSec(200)); //TODO Tune this
    }

    public double getFlywheelRadPerSec() {
        return inputs.velocityRadPerSec;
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
        shooting = false;
        flyWheelSpeedRequestRadPerSec = 0.0;
    }

    /** Gradually roll down after shooting without instantly disabling the loop. */
    public void coastDown() {
        activated = true;
        shooting = false;
        flyWheelSpeedRequestRadPerSec = 0.0;
    }

    public void speedRequest(double speedRequest) {
        flyWheelSpeedRequestRadPerSec = rpmToRadPerSec(speedRequest);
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
            m_PIDController.calculate(getFlywheelRadPerSec(), speedRequest)
                + m_FeedforwardController.calculate(speedRequest);
        io.setVoltage(MathUtil.clamp(outputVolts, -12.0, 12.0));
    }

    @Override
    public void periodic() {
        updateInputs();

        if (TestModeUtil.isRealTest()) {
            stop();
            return;
        }

        if (!activated) {
            io.stop();
            return;
        }

        switch (stateMachineSupplier.get()) {
            case NORMAL:
                if (!shooting) {
                    setFlywheelSpeed(rpmToRadPerSec(4000));
                    break;
                }

                setFlywheelSpeed(flyWheelSpeedRequestRadPerSec);
                break;
            case SHUTTLE:
                if (!shooting) {
                    io.stop();
                    break;
                }

                setFlywheelSpeed(rpmToRadPerSec(6500));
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

                    setFlywheelSpeed(flyWheelSpeedRequestRadPerSec);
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
