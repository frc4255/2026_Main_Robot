package frc.robot.subsystems.Intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Intake extends SubsystemBase {
    private enum ExtensionControlMode { PROFILED, OPEN_LOOP }

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

    private final PIDController extensionPID;
    private TrapezoidProfile.Constraints extensionProfileConstraints =
            new TrapezoidProfile.Constraints(
                    Constants.Intake.EXTENSION_MAX_VELOCITY_METERS_PER_SEC,
                    Constants.Intake.EXTENSION_MAX_ACCELERATION_METERS_PER_SEC_SQ);
    private TrapezoidProfile extensionProfile = new TrapezoidProfile(extensionProfileConstraints);
    private TrapezoidProfile.State extensionProfileCurrent = new TrapezoidProfile.State(0.0, 0.0);
    private TrapezoidProfile.State extensionProfileGoal = new TrapezoidProfile.State(0.0, 0.0);
    private ExtensionControlMode extensionControlMode = ExtensionControlMode.PROFILED;
    private double extensionOpenLoopVolts = 0.0;
    private double extensionPositionToleranceMeters = Constants.Intake.POSITION_TOLERANCE_METERS;

    private double extensionGoalMeters;
    private double extensionRequestedGoalMeters;
    private double previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();
    private double agitateStartTime = Timer.getFPGATimestamp();
    private double stowAgitateStartTimeSec = Timer.getFPGATimestamp();
    private double stowAgitateStartPositionMeters = Constants.Intake.DEPLOY_POSITION_METERS;
    private double stowAgitateLastCallTimeSec = Double.NEGATIVE_INFINITY;

    public Intake() {
        this(RobotBase.isReal() ? new IntakeIOReal() : new IntakeIOSim());
    }

    public Intake(IntakeIO io) {
        this.io = io;

        extensionPID = new PIDController(
                Constants.Intake.EXTENSION_kP,
                Constants.Intake.EXTENSION_kI,
                Constants.Intake.EXTENSION_kD);
        extensionPID.setTolerance(extensionPositionToleranceMeters);

        io.updateInputs(inputs);
        extensionGoalMeters = inputs.extensionPositionMeters;
        extensionRequestedGoalMeters = extensionGoalMeters;
        extensionProfileCurrent = new TrapezoidProfile.State(extensionGoalMeters, 0.0);
        extensionProfileGoal = new TrapezoidProfile.State(extensionGoalMeters, 0.0);
        extensionPID.reset();
        previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();
        stowAgitateStartPositionMeters = extensionGoalMeters;
    }

    public void setExtensionPosition(double request) {
        setExtensionGoal(request);
    }

    public void intakeFuel() {
        io.setRollerVoltage(TuningManager.INTAKE_ROLLER_VOLTAGE.get());
    }

    public void outtakeFuel() {
        io.setRollerVoltage(-TuningManager.INTAKE_ROLLER_VOLTAGE.get());
    }

    public void setRollerDutyCycle(double dutyCycle) {
        io.setRollerPercent(dutyCycle);
    }

    public void stopRoller() {
        io.stopRoller();
    }

    public void stopExtension() {
        setExtensionVoltage(0.0);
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
        if (extensionControlMode == ExtensionControlMode.OPEN_LOOP) {
            extensionProfileCurrent = new TrapezoidProfile.State(
                    getExtensionMeters(),
                    inputs.extensionVelocityMetersPerSec);
        }
        extensionRequestedGoalMeters = positionMeters;
        extensionGoalMeters = clampExtensionMeters(positionMeters);
        extensionProfileGoal = new TrapezoidProfile.State(extensionGoalMeters, 0.0);
        extensionControlMode = ExtensionControlMode.PROFILED;
    }

    public void setExtensionVoltage(double volts) {
        extensionOpenLoopVolts = MathUtil.clamp(volts, -12.0, 12.0);
        // Keep the extension loop in profiled mode and treat this as a manual bias.
        // This lets open-loop and PID/feedforward run together.
        if (Math.abs(extensionOpenLoopVolts) > 1e-6) {
            extensionProfileCurrent = new TrapezoidProfile.State(
                    getExtensionMeters(),
                    inputs.extensionVelocityMetersPerSec);
            extensionProfileGoal = new TrapezoidProfile.State(extensionProfileCurrent.position, 0.0);
            extensionRequestedGoalMeters = extensionProfileGoal.position;
            extensionGoalMeters = extensionProfileGoal.position;
        }
        extensionControlMode = ExtensionControlMode.PROFILED;
    }

    public void resetExtensionPositionMeters(double positionMeters) {
        double clampedPositionMeters = clampExtensionMeters(positionMeters);
        extensionRequestedGoalMeters = clampedPositionMeters;
        extensionGoalMeters = clampedPositionMeters;
        extensionProfileCurrent = new TrapezoidProfile.State(clampedPositionMeters, 0.0);
        extensionProfileGoal = new TrapezoidProfile.State(clampedPositionMeters, 0.0);
        extensionControlMode = ExtensionControlMode.PROFILED;
        extensionOpenLoopVolts = 0.0;
        extensionPID.reset();
        previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();
        io.resetExtensionPositionMeters(clampedPositionMeters);
    }

    public void zeroExtensionPosition() {
        resetExtensionPositionMeters(0.0);
    }

    public boolean atExtensionGoal() {
        if (extensionControlMode != ExtensionControlMode.PROFILED) return false;
        if (Math.abs(extensionOpenLoopVolts) > 1e-6) return false;
        return Math.abs(extensionGoalMeters - getExtensionMeters()) <= extensionPositionToleranceMeters
                && Math.abs(extensionProfileCurrent.velocity) < 1e-3;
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

    /**
     * Oscillate the intake while slowly retracting toward stow.
     * Retract stops before full stow so oscillation can stay symmetric at full amplitude.
     */
    public void agitateWhileStowing() {
        final double restartGapSec = 0.1;
        double nowSec = Timer.getFPGATimestamp();

        // Hard-clip the stow-agitate bounds to physical extension limits.
        double minExtensionMeters = MathUtil.clamp(
                Constants.Intake.STOW_AGITATE_MIN_EXTENSION_METERS,
                Constants.Intake.STOW_POSITION_METERS,
                Constants.Intake.DEPLOY_POSITION_METERS);
        double maxExtensionMeters = Constants.Intake.DEPLOY_POSITION_METERS;
        double maxSymmetricAmplitudeMeters = (maxExtensionMeters - minExtensionMeters) / 2.0;
        double oscillationAmplitudeMeters =
                Math.min(Math.abs(Constants.Intake.STOW_AGITATE_AMPLITUDE_METERS), maxSymmetricAmplitudeMeters);
        double minCenterMeters = minExtensionMeters + oscillationAmplitudeMeters;
        double maxCenterMeters = maxExtensionMeters - oscillationAmplitudeMeters;

        if (nowSec - stowAgitateLastCallTimeSec > restartGapSec) {
            stowAgitateStartTimeSec = nowSec;
            stowAgitateStartPositionMeters = MathUtil.clamp(getExtensionMeters(), minCenterMeters, maxCenterMeters);
        }
        stowAgitateLastCallTimeSec = nowSec;

        double elapsedSec = nowSec - stowAgitateStartTimeSec;
        double retractingCenterMeters =
                stowAgitateStartPositionMeters - Constants.Intake.STOW_AGITATE_RETRACT_SPEED_MPS * elapsedSec;
        // Retract only until the center reaches the symmetric-amplitude limit.
        // Past this point we hold center to preserve full in/out swing.
        double oscillationCenterMeters = MathUtil.clamp(retractingCenterMeters, minCenterMeters, maxCenterMeters);
        double oscillationMeters =
                Math.sin((2 * Math.PI / Constants.Intake.STOW_AGITATE_PERIOD_SEC) * elapsedSec)
                        * oscillationAmplitudeMeters;
        double commandedGoalMeters = MathUtil.clamp(
                oscillationCenterMeters + oscillationMeters,
                minExtensionMeters,
                maxExtensionMeters);
        setExtensionGoal(commandedGoalMeters);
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
        if (Math.abs(newMaxVelocity - extensionProfileConstraints.maxVelocity) > 1e-9
                || Math.abs(newMaxAcceleration - extensionProfileConstraints.maxAcceleration) > 1e-9) {
            extensionProfileConstraints = new TrapezoidProfile.Constraints(newMaxVelocity, newMaxAcceleration);
            extensionProfile = new TrapezoidProfile(extensionProfileConstraints);
        }

        double newPositionTolerance = Math.max(1e-6, TuningManager.INTAKE_EXT_POSITION_TOLERANCE_M.get());
        if (Math.abs(newPositionTolerance - extensionPositionToleranceMeters) > 1e-9) {
            extensionPositionToleranceMeters = newPositionTolerance;
            extensionPID.setTolerance(newPositionTolerance);
        }
    }

    private double clampExtensionMeters(double extensionMeters) {
        double minExtensionMeters =
                Math.min(Constants.Intake.STOW_POSITION_METERS, Constants.Intake.DEPLOY_POSITION_METERS);
        double maxExtensionMeters =
                Math.max(Constants.Intake.STOW_POSITION_METERS, Constants.Intake.DEPLOY_POSITION_METERS);
        return MathUtil.clamp(extensionMeters, minExtensionMeters, maxExtensionMeters);
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            extensionControlMode = ExtensionControlMode.OPEN_LOOP;
            extensionOpenLoopVolts = 0.0;
            io.setExtensionVoltage(0.0);
            io.stopRoller();
            Logger.recordOutput("Intake/ExtensionCommandVolts", 0.0);
            Logger.recordOutput("Intake/ExtensionControlMode", extensionControlMode.toString());
            return;
        }

        if (DriverStation.isDisabled()) {
            io.updateInputs(inputs);
            Logger.processInputs("Intake", inputs);

            // Keep internal profile state synchronized to reality while disabled.
            // This prevents "virtual" profile progress when motors are not allowed to move.
            extensionControlMode = ExtensionControlMode.PROFILED;
            extensionOpenLoopVolts = 0.0;
            extensionProfileCurrent = new TrapezoidProfile.State(
                    getExtensionMeters(),
                    inputs.extensionVelocityMetersPerSec);
            extensionRequestedGoalMeters = extensionProfileCurrent.position;
            extensionGoalMeters = extensionProfileCurrent.position;
            extensionProfileGoal = new TrapezoidProfile.State(extensionGoalMeters, 0.0);
            extensionPID.reset();
            previousExtensionSetpointTimestampSec = Timer.getFPGATimestamp();

            io.setExtensionVoltage(0.0);
            io.stopRoller();
            Logger.recordOutput("Intake/DisabledHold", true);
            Logger.recordOutput("Intake/ExtensionCommandVolts", 0.0);
            Logger.recordOutput("Intake/ExtensionControlMode", extensionControlMode.toString());
            return;
        }

        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        Logger.recordOutput("Intake/DisabledHold", false);
        updateGainsFromDashboard();

        // Tuning mode: dashboard position overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testPos = TuningManager.INTAKE_TEST_POSITION_METERS.get();
            double minExtensionMeters =
                    Math.min(Constants.Intake.STOW_POSITION_METERS, Constants.Intake.DEPLOY_POSITION_METERS);
            double maxExtensionMeters =
                    Math.max(Constants.Intake.STOW_POSITION_METERS, Constants.Intake.DEPLOY_POSITION_METERS);
            boolean intakeTestPositionOverrideActive =
                    testPos >= minExtensionMeters && testPos <= maxExtensionMeters;
            if (intakeTestPositionOverrideActive) {
                setExtensionGoal(testPos);
            }
            Logger.recordOutput("Intake/TuningTestPositionOverrideActive", intakeTestPositionOverrideActive);
            Logger.recordOutput("Intake/TuningMode", true);
        } else {
            Logger.recordOutput("Intake/TuningMode", false);
            Logger.recordOutput("Intake/TuningTestPositionOverrideActive", false);
        }

        double nowSec = Timer.getFPGATimestamp();
        double dtSec = nowSec - previousExtensionSetpointTimestampSec;
        if (dtSec <= 1e-6 || dtSec > 0.1) {
            dtSec = 0.02;
        }
        double setpointPositionMeters = extensionProfileCurrent.position;
        double currentSetpointVelocityMetersPerSec = extensionProfileCurrent.velocity;
        double setpointAccelerationMetersPerSecSq = 0.0;
        double extensionPidOutput = 0.0;
        double extensionFfKsOutput = 0.0;
        double extensionFfKvOutput = 0.0;
        double extensionFfKaOutput = 0.0;
        double extensionFfOutput = 0.0;
        double extensionOpenLoopComponentVolts = MathUtil.clamp(extensionOpenLoopVolts, -12.0, 12.0);
        double extensionCommandVolts;

        // Always run the profiled controller; optional manual bias is summed into the output.
        extensionControlMode = ExtensionControlMode.PROFILED;
        TrapezoidProfile.State previousProfileState = extensionProfileCurrent;
        extensionProfileCurrent = extensionProfile.calculate(dtSec, extensionProfileCurrent, extensionProfileGoal);
        setpointPositionMeters = extensionProfileCurrent.position;
        currentSetpointVelocityMetersPerSec = extensionProfileCurrent.velocity;
        setpointAccelerationMetersPerSecSq =
                (currentSetpointVelocityMetersPerSec - previousProfileState.velocity) / dtSec;

        extensionPidOutput = extensionPID.calculate(getExtensionMeters(), setpointPositionMeters);

        // Tune kV/kA in motor RPS units so values are in the same range as other mechanisms.
        double velocityMotorRps =
                currentSetpointVelocityMetersPerSec / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION;
        double accelerationMotorRpsSq =
                setpointAccelerationMetersPerSecSq / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION;
        double kS = TuningManager.INTAKE_EXT_kS.get();
        double kV = TuningManager.INTAKE_EXT_kV.get();
        double kA = TuningManager.INTAKE_EXT_kA.get();
        extensionFfKsOutput = kS * Math.signum(velocityMotorRps);
        extensionFfKvOutput = kV * velocityMotorRps;
        extensionFfKaOutput = kA * accelerationMotorRpsSq;
        extensionFfOutput = extensionFfKsOutput + extensionFfKvOutput + extensionFfKaOutput;
        extensionCommandVolts = MathUtil.clamp(
                extensionPidOutput + extensionFfOutput + extensionOpenLoopComponentVolts,
                -12.0,
                12.0);

        previousExtensionSetpointTimestampSec = nowSec;
        io.setExtensionVoltage(extensionCommandVolts);

        Logger.recordOutput("Intake/ExtensionPositionMeters", getExtensionMeters());
        Logger.recordOutput("Intake/ExtensionRequestedGoalMeters", extensionRequestedGoalMeters);
        Logger.recordOutput("Intake/ExtensionGoalMeters", extensionGoalMeters);
        Logger.recordOutput("Intake/ExtensionErrorMeters", extensionGoalMeters - getExtensionMeters());
        Logger.recordOutput("Intake/ExtensionSetpointPositionMeters", setpointPositionMeters);
        Logger.recordOutput("Intake/ExtensionSetpointVelocityMps", currentSetpointVelocityMetersPerSec);
        Logger.recordOutput("Intake/ExtensionSetpointAccelerationMps2", setpointAccelerationMetersPerSecSq);
        Logger.recordOutput("Intake/ProfileMaxVelocityMps", extensionProfileConstraints.maxVelocity);
        Logger.recordOutput("Intake/ProfileMaxAccelerationMps2", extensionProfileConstraints.maxAcceleration);
        Logger.recordOutput(
                "Intake/ExtensionSetpointVelocityMotorRps",
                currentSetpointVelocityMetersPerSec / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
        Logger.recordOutput(
                "Intake/ExtensionSetpointAccelerationMotorRps2",
                setpointAccelerationMetersPerSecSq / Constants.Intake.RACK_METERS_PER_MOTOR_ROTATION);
        Logger.recordOutput("Intake/ExtensionCommandVolts", extensionCommandVolts);
        Logger.recordOutput("Intake/ExtensionControlMode", extensionControlMode.toString());
        Logger.recordOutput("Intake/ExtensionPidComponentVolts", extensionPidOutput);
        Logger.recordOutput("Intake/ExtensionFeedforwardComponentVolts", extensionFfOutput);
        Logger.recordOutput("Intake/ExtensionOpenLoopComponentVolts", extensionOpenLoopComponentVolts);
        Logger.recordOutput("Intake/ExtensionFeedforwardKSVolts", extensionFfKsOutput);
        Logger.recordOutput("Intake/ExtensionFeedforwardKVVolts", extensionFfKvOutput);
        Logger.recordOutput("Intake/ExtensionFeedforwardKAVolts", extensionFfKaOutput);
        Logger.recordOutput("Intake/RollerAppliedVolts", inputs.rollerAppliedVolts);
        Logger.recordOutput("Intake/RollerVelocityRotPerSec", inputs.rollerVelocityRotPerSec);
        Logger.recordOutput("Intake/RollerCurrent", getRollerCurrent());
        Logger.recordOutput("Intake/ExtensionCurrentAmps", getExtensionCurrent());
    }
}
