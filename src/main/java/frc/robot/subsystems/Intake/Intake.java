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
    private double previousExtensionSetpointVelocityMetersPerSec = 0.0;
    private double previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();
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
        previousExtensionSetpointVelocityMetersPerSec = extensionPID.getSetpoint().velocity;
        previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();
    }

    public void setExtensionPosition(double request){
        io.resetExtensionPositionMeters(request);
    }

    public void intakeFuel() {
        io.setRollerVoltage(TuningManager.INTAKE_ROLLER_VOLTAGE.get());
    }

    public void outtakeFuel() {
        io.setRollerVoltage(-TuningManager.INTAKE_ROLLER_VOLTAGE.get());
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

        double newMaxVelocity = Math.max(1e-4, TuningManager.INTAKE_EXT_MAX_VELOCITY_MPS.get());
        double newMaxAcceleration = Math.max(1e-4, TuningManager.INTAKE_EXT_MAX_ACCELERATION_MPS2.get());
        TrapezoidProfile.Constraints currentConstraints = extensionPID.getConstraints();
        if (Math.abs(newMaxVelocity - currentConstraints.maxVelocity) > 1e-9
                || Math.abs(newMaxAcceleration - currentConstraints.maxAcceleration) > 1e-9) {
            extensionPID.setConstraints(new TrapezoidProfile.Constraints(newMaxVelocity, newMaxAcceleration));
        }

        double newPositionTolerance = Math.max(1e-6, TuningManager.INTAKE_EXT_POSITION_TOLERANCE_M.get());
        if (Math.abs(newPositionTolerance - extensionPID.getPositionTolerance()) > 1e-9) {
            extensionPID.setTolerance(newPositionTolerance);
        }
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward.
     */
    private double computeExtensionFeedforward(double velocityMetersPerSec, double accelerationMetersPerSecSq) {
        // Tune kV/kA in motor RPS units so values are in the same range as other mechanisms.
        double velocityMotorRps =
                velocityMetersPerSec / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION;
        double accelerationMotorRpsSq =
                accelerationMetersPerSecSq / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION;
        double kS = TuningManager.INTAKE_EXT_kS.get();
        double kV = TuningManager.INTAKE_EXT_kV.get();
        double kA = TuningManager.INTAKE_EXT_kA.get();
        return kS * Math.signum(velocityMotorRps)
                + kV * velocityMotorRps
                + kA * accelerationMotorRpsSq;
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            io.stopExtension();
            io.stopRoller();
            return;
        }

        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        updateGainsFromDashboard();

        // Tuning mode: dashboard position overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testPos = TuningManager.INTAKE_TEST_POSITION_METERS.get();
            if (Math.abs(testPos) < 999.0) {
                setExtensionGoal(testPos);
            }
            Logger.recordOutput("Intake/TuningMode", true);
        } else {
            Logger.recordOutput("Intake/TuningMode", false);
        }

        double extensionPidOutput = extensionPID.calculate(getExtensionMeters());
        double currentSetpointVelocityMetersPerSec = extensionPID.getSetpoint().velocity;
        double nowSec = Timer.getFPGATimestamp();
        double dtSec = nowSec - previousExtensionSetpointTimestampSec;
        if (dtSec <= 1e-6 || dtSec > 0.1) {
            dtSec = 0.02;
        }
        double setpointAccelerationMetersPerSecSq =
                (currentSetpointVelocityMetersPerSec - previousExtensionSetpointVelocityMetersPerSec) / dtSec;
        double extensionFfOutput = computeExtensionFeedforward(
                currentSetpointVelocityMetersPerSec,
                setpointAccelerationMetersPerSecSq);
        previousExtensionSetpointVelocityMetersPerSec = currentSetpointVelocityMetersPerSec;
        previousExtensionSetpointTimestampSec = nowSec;
        double extensionVolts = MathUtil.clamp(extensionPidOutput + extensionFfOutput, -12.0, 12.0);
        io.setExtensionVoltage(extensionVolts);

        Logger.recordOutput("Intake/ExtensionPositionMeters", getExtensionMeters());
        Logger.recordOutput("Intake/ExtensionGoalMeters", extensionGoalMeters);
        Logger.recordOutput("Intake/ExtensionErrorMeters", extensionGoalMeters - getExtensionMeters());
        Logger.recordOutput("Intake/ExtensionSetpointVelocityMps", currentSetpointVelocityMetersPerSec);
        Logger.recordOutput("Intake/ExtensionSetpointAccelerationMps2", setpointAccelerationMetersPerSecSq);
        Logger.recordOutput(
                "Intake/ExtensionSetpointVelocityMotorRps",
                currentSetpointVelocityMetersPerSec / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
        Logger.recordOutput(
                "Intake/ExtensionSetpointAccelerationMotorRps2",
                setpointAccelerationMetersPerSecSq / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
        Logger.recordOutput("Intake/ExtensionCommandVolts", extensionVolts);
        Logger.recordOutput("Intake/ExtensionPidComponentVolts", extensionPidOutput);
        Logger.recordOutput("Intake/ExtensionFeedforwardComponentVolts", extensionFfOutput);
        Logger.recordOutput("Intake/RollerAppliedVolts", inputs.rollerAppliedVolts);
        Logger.recordOutput("Intake/RollerVelocityRotPerSec", inputs.rollerVelocityRotPerSec);
        Logger.recordOutput("Intake/RollerCurrent", getRollerCurrent());
        Logger.recordOutput("Intake/ExtensionCurrentAmps", getExtensionCurrent());
    }
}
