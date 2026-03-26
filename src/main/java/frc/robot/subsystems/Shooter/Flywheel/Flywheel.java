package frc.robot.subsystems.Shooter.Flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;

import org.littletonrobotics.junction.Logger;

public class Flywheel extends SubsystemBase{

    private static final double TWO_PI = 2.0 * Math.PI;

    private static double rpmToRadPerSec(double rpm) {
        return rpm * TWO_PI / 60.0;
    }

    private static double radPerSecToRpm(double radPerSec) {
        return radPerSec * 60.0 / TWO_PI;
    }

    private static double perRpmToPerRadPerSec(double gainPerRpm) {
        return gainPerRpm * 60.0 / TWO_PI;
    }

    private final FlywheelIO io;

    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();

    private final PIDController m_PIDController;

    private boolean activated = false;

    private double flyWheelSpeedRequestRadPerSec = 0;

    public Flywheel() {
        this(RobotBase.isReal() ? new FlywheeIOReal() : new FlywheeIOSim());
    }

    public Flywheel(FlywheelIO io) {
        this.io = io;

        // Seed PID with TuningManager defaults (sim-aware via realOrSim).
        // updateGainsFromDashboard() keeps these in sync every loop.
        double kP = TuningManager.FLYWHEEL_kP.get();
        double kD = TuningManager.FLYWHEEL_kD.get();

        m_PIDController = new PIDController(perRpmToPerRadPerSec(kP), 0, perRpmToPerRadPerSec(kD));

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
        return flyWheelSpeedRequestRadPerSec > 0 && m_PIDController.atSetpoint();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Flywheel", inputs);
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward so kS/kV changes
     * from the dashboard (or TuningController) take effect immediately.
     */
    private double computeFeedforward(double velocityRadPerSec) {
        double kS = TuningManager.FLYWHEEL_kS.get();
        double kV = perRpmToPerRadPerSec(TuningManager.FLYWHEEL_kV.get());
        return kS * Math.signum(velocityRadPerSec) + kV * velocityRadPerSec;
    }

    private void setFlywheelSpeed(double speedRequest) {
        double outputVolts =
            m_PIDController.calculate(getFlywheelRadPerSec(), speedRequest)
                + computeFeedforward(speedRequest);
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

        // Tuning mode: dashboard RPM overrides supervisor (unless UseShotModel is active)
        if (TuningManager.isTuningMode()) {
            boolean useShotModel = TuningManager.FLYWHEEL_USE_SHOT_MODEL.get() > 0.5;
            Logger.recordOutput("Flywheel/TuningMode", true);
            Logger.recordOutput("Flywheel/UseShotModel", useShotModel);

            if (useShotModel) {
                // Fall through to normal supervisor control so the ShotModel-calculated RPM
                // drives the flywheel while the operator sweeps hood angle.
                activated = true;
            } else {
                double testRPM = TuningManager.FLYWHEEL_TEST_RPM.get();
                Logger.recordOutput("Flywheel/TestRPM", testRPM);
                if (testRPM > 0) {
                    activated = true;
                    setFlywheelSpeed(rpmToRadPerSec(testRPM));
                } else {
                    io.stop();
                }
                logFlywheelState(rpmToRadPerSec(testRPM));
                return;
            }
        }
        Logger.recordOutput("Flywheel/TuningMode", false);

        if (!activated) {
            io.stop();
            return;
        }

        setFlywheelSpeed(flyWheelSpeedRequestRadPerSec);
        logFlywheelState(flyWheelSpeedRequestRadPerSec);
    }

    private void logFlywheelState(double setpointRadPerSec) {
        double measuredRadPerSec = getFlywheelRadPerSec();
        double errorRadPerSec = setpointRadPerSec - measuredRadPerSec;

        Logger.recordOutput("Flywheel/SetpointRPM", radPerSecToRpm(setpointRadPerSec));
        Logger.recordOutput("Flywheel/MeasuredRPM", radPerSecToRpm(measuredRadPerSec));
        Logger.recordOutput("Flywheel/ErrorRPM", radPerSecToRpm(errorRadPerSec));
        Logger.recordOutput("Flywheel/AtSetpoint", isReady());
    }
}
