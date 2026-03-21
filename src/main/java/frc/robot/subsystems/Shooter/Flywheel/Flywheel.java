package frc.robot.subsystems.Shooter.Flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;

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

    private double flyWheelSpeedRequestRadPerSec = 0;

    public Flywheel() {
        this(RobotBase.isReal() ? new FlywheeIOReal() : new FlywheeIOSim());
    }

    public Flywheel(FlywheelIO io) {
        this.io = io;

        boolean isReal = RobotBase.isReal();
        double kP = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_kP
                : SimConstants.Tuning.Flywheel.FLYWHEEL_kP;
        double kD = isReal ? ShooterConstants.FlyWheel.FLYWHEEL_kD : 0.0;
        double kS = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kS
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kS;
        double kV = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kV
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kV;
        double kA = isReal
                ? ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kA
                : SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kA;

        m_PIDController = new PIDController(perRpmToPerRadPerSec(kP), 0, perRpmToPerRadPerSec(kD));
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
        activated = true;
    }

    public void Idle() {
        // no-op: speed is managed by the Supervisor via speedRequest()
    }

    public void stop() {
        activated = false;
        flyWheelSpeedRequestRadPerSec = 0.0;
    }

    /** Gradually roll down after shooting without instantly disabling the loop. */
    public void coastDown() {
        activated = true;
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

    /** Pull live PID gains from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newKP = perRpmToPerRadPerSec(TuningManager.FLYWHEEL_kP.get());
        double newKD = perRpmToPerRadPerSec(TuningManager.FLYWHEEL_kD.get());
        if (Math.abs(newKP - m_PIDController.getP()) > 1e-9
                || Math.abs(newKD - m_PIDController.getD()) > 1e-9) {
            m_PIDController.setPID(newKP, 0, newKD);
        }
    }

    @Override
    public void periodic() {
        updateInputs();
        updateGainsFromDashboard();

        if (TestModeUtil.isRealTest()) {
            stop();
            return;
        }

        // Tuning mode: dashboard RPM overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testRPM = TuningManager.FLYWHEEL_TEST_RPM.get();
            if (testRPM > 0) {
                activated = true;
                setFlywheelSpeed(rpmToRadPerSec(testRPM));
            } else {
                io.stop();
            }
            Logger.recordOutput("Flywheel/TuningMode", true);
            Logger.recordOutput("Flywheel/TestRPM", testRPM);
            return;
        }
        Logger.recordOutput("Flywheel/TuningMode", false);

        if (!activated) {
            io.stop();
            return;
        }

        setFlywheelSpeed(flyWheelSpeedRequestRadPerSec);

        Logger.recordOutput("Flywheel/SetpointRadPerSec", flyWheelSpeedRequestRadPerSec);
        Logger.recordOutput("Flywheel/MeasuredRadPerSec", getFlywheelRadPerSec());
        Logger.recordOutput("Flywheel/ErrorRadPerSec",
                flyWheelSpeedRequestRadPerSec - getFlywheelRadPerSec());
        Logger.recordOutput("Flywheel/AtSetpoint", isReady());
    }
}
