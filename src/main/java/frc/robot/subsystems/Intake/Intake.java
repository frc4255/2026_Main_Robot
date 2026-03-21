package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private final ProfiledPIDController extensionPID;

    private double extensionGoalMeters;
    private double agitateStartTime = Timer.getFPGATimestamp();

    public Intake() {
        this(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());
    }

    public Intake(IntakeIO io) {
        this.io = io;

        extensionPID = new ProfiledPIDController(
                Constants.Intake.EXTENSION_kP,
                Constants.Intake.EXTENSION_kI,
                Constants.Intake.EXTENSION_kD,
                new TrapezoidProfile.Constraints(
                        Constants.Intake.EXTENSION_MAX_VELOCITY_METERS_PER_SEC,
                        Constants.Intake.EXTENSION_MAX_ACCELERATION_METERS_PER_SEC_SQ));
        extensionPID.setTolerance(Constants.Intake.POSITION_TOLERANCE_METERS);

        io.updateInputs(inputs);
        extensionGoalMeters = inputs.extensionPositionMeters;
        extensionPID.reset(extensionGoalMeters);
    }

    public void setExtensionPosition(double request){
        io.resetExtensionPositionMeters(request);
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

    public void stopExtension() {
        io.stopExtension();
    }

    public void deploy() {
        setExtensionGoal(Constants.Intake.DEPLOY_POSITION_METERS);
    }

    public void extendFull() {
        deploy();
    }

    public void stow() {
        setExtensionGoal(Constants.Intake.STOW_POSITION_METERS);
    }

    public void retract() {
        stow();
    }

    public boolean isExtended() {
        return getExtensionMeters() >= Constants.Intake.DEPLOY_POSITION_METERS
                - Constants.Intake.POSITION_TOLERANCE_METERS;
    }

    public void setExtensionGoal(double positionMeters) {
        extensionGoalMeters = positionMeters;
        extensionPID.setGoal(positionMeters);
    }

    public void resetExtensionPositionMeters(double positionMeters) {
        extensionGoalMeters = positionMeters;
        extensionPID.reset(positionMeters);
        extensionPID.setGoal(positionMeters);
        io.resetExtensionPositionMeters(positionMeters);
    }

    public void zeroExtensionPosition() {
        resetExtensionPositionMeters(0.0);
    }

    public boolean atExtensionGoal() {
        return extensionPID.atGoal();
    }

    public double getExtensionMeters() {
        return inputs.extensionPositionMeters;
    }

    public double getRollerCurrent() {
        return inputs.rollerCurrentAmps;
    }

    public double getExtensionCurrent() {
        return inputs.extensionCurrentAmps;
    }

    /** Oscillate the intake to agitate balls while feeding the shooter. */
    public void agitate() {
        double elapsed = Timer.getFPGATimestamp() - agitateStartTime;
        double offset = Math.sin((2 * Math.PI / Constants.Intake.AGITATE_PERIOD_SEC) * elapsed)
                * Constants.Intake.AGITATE_AMPLITUDE_METERS;
        setExtensionGoal(Constants.Intake.DEPLOY_POSITION_METERS + offset);
        intakeFuel();
    }

    /** Pull live PID gains from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newP = TuningManager.INTAKE_EXT_kP.get();
        double newI = TuningManager.INTAKE_EXT_kI.get();
        double newD = TuningManager.INTAKE_EXT_kD.get();
        if (Math.abs(newP - extensionPID.getP()) > 1e-9
                || Math.abs(newI - extensionPID.getI()) > 1e-9
                || Math.abs(newD - extensionPID.getD()) > 1e-9) {
            extensionPID.setPID(newP, newI, newD);
        }
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward.
     */
    private double computeFeedforward(double velocity) {
        double kS = TuningManager.INTAKE_EXT_kS.get();
        double kV = TuningManager.INTAKE_EXT_kV.get();
        return kS * Math.signum(velocity) + kV * velocity;
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            stopExtension();
            stopRoller();
            return;
        }

        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        updateGainsFromDashboard();

        // Tuning mode: dashboard position overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testPos = TuningManager.INTAKE_TEST_POSITION_METERS.get();
            if (!Double.isNaN(testPos)) {
                setExtensionGoal(testPos);
            }
            Logger.recordOutput("Intake/TuningMode", true);
        } else {
            Logger.recordOutput("Intake/TuningMode", false);
        }

        double pidOutput = extensionPID.calculate(getExtensionMeters());
        double ffOutput = computeFeedforward(extensionPID.getSetpoint().velocity);

        double volts = MathUtil.clamp(pidOutput + ffOutput, -12.0, 12.0);
        io.setExtensionVoltage(volts);

        Logger.recordOutput("Intake/ExtensionPositionMeters", getExtensionMeters());
        Logger.recordOutput("Intake/ExtensionGoalMeters", extensionGoalMeters);
        Logger.recordOutput("Intake/ExtensionOutputVolts", volts);
        Logger.recordOutput("Intake/PIDVolts", pidOutput);
        Logger.recordOutput("Intake/FFVolts", ffOutput);
        Logger.recordOutput("Intake/RollerCurrent", getRollerCurrent());
        Logger.recordOutput("Intake/ExtensionCurrentAmps", getExtensionCurrent());
    }
}
