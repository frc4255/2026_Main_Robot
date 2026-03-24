package frc.robot.subsystems.Spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Spindexer extends SubsystemBase {
    /** Jam-recovery state machine states. */
    private enum JamState {
        /** Normal operation — jam detection active. */
        NORMAL,
        /**
         * Jam condition detected; waiting for the debounce window to expire before
         * committing to a recovery attempt.  If the condition clears first, returns to NORMAL.
         */
        DEBOUNCING,
        /**
         * Confirmed jam — outputting a brief reverse voltage pulse to free the ball.
         * All externally commanded velocity goals are ignored during this phase.
         */
        REVERSING,
        /**
         * Cooldown after a recovery attempt.  The PID controller resumes tracking the
         * external velocity goal but jam detection is suppressed to prevent rapid
         * re-triggering if the ball is not fully cleared.
         */
        COOLDOWN,
    }

    private final SpindexerIO io;
    private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

    private final ProfiledPIDController spindexerVelocityPID;
    private double spindexerVelocityGoalRadPerSec;

    // Jam detection state machine
    private JamState jamState = JamState.NORMAL;
    private final Timer jamTimer = new Timer();
    /** Sign of the commanded velocity at the moment a jam was confirmed (+1 or −1). */
    private double jamCmdVelSign = 1.0;

    public Spindexer() {
        this(RobotBase.isReal() ? new SpindexerIOReal() : new SpindexerIOSim());
    }

    public Spindexer(SpindexerIO io) {
        this.io = io;

        spindexerVelocityPID = new ProfiledPIDController(
                Constants.Spindexer.SPINDEXER_kP,
                Constants.Spindexer.SPINDEXER_kI,
                Constants.Spindexer.SPINDEXER_kD,
                new TrapezoidProfile.Constraints(
                        Units.rotationsToRadians(Constants.Spindexer.SPINDEXER_MAX_VELOCITY_REV_PER_SEC),
                        Units.rotationsToRadians(Constants.Spindexer.SPINDEXER_MAX_ACCELERATION_REV_PER_SEC_SQ)));
        spindexerVelocityPID.setTolerance(
                Units.rotationsToRadians(Constants.Spindexer.SPINDEXER_VELOCITY_TOLERANCE_REV_PER_SEC));
        spindexerVelocityGoalRadPerSec = 0.0;
        spindexerVelocityPID.reset(0.0);
    }

    public void runRoller() {
        io.setRollerPercent(Constants.Spindexer.ROLLER_SPEED);
    }

    public void stopRoller() {
        io.stopRoller();
    }

    public void setSpindexerVelocityRotPerSec(double velocityRotPerSec) {
        setSpindexerVelocityRadPerSec(Units.rotationsToRadians(velocityRotPerSec));
    }

    public void setSpindexerVelocityRadPerSec(double velocityRadPerSec) {
        spindexerVelocityGoalRadPerSec = velocityRadPerSec;
        spindexerVelocityPID.setGoal(velocityRadPerSec);
    }

    public void runSpindexer() {
        setSpindexerVelocityRotPerSec(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC);
        runRoller();
    }

    public void runSpindexerReverse() {
        setSpindexerVelocityRotPerSec(-Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC);
        setRollerReverse();
    }

    public void stopSpindexer() {
        setSpindexerVelocityRadPerSec(0.0);
        stopRoller();
    }

    public void goToIndexedPosition() {
        setSpindexerVelocityRadPerSec(0.0);
    }

    public double getSpindexerPositionRotations() {
        return inputs.spindexerPositionRotations;
    }

    public boolean atIndexedPosition() {
        return Math.abs(getSpindexerPositionRotations() - Constants.Spindexer.SPINDEXER_INDEX_POSITION_ROTATIONS)
                <= Constants.Spindexer.SPINDEXER_POSITION_TOLERANCE_ROTATIONS;
    }

    public boolean spindexerAtGoal() {
        return spindexerVelocityPID.atGoal();
    }

    public double getSpindexerVelocityRadPerSec() {
        return inputs.spindexerVelocityRadPerSec;
    }

    public double getSpindexerVelocityRotPerSec() {
        return Units.radiansToRotations(inputs.spindexerVelocityRadPerSec);
    }

    /** Pull live PID gains from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newP = TuningManager.SPINDEXER_kP.get();
        double newI = TuningManager.SPINDEXER_kI.get();
        double newD = TuningManager.SPINDEXER_kD.get();
        if (Math.abs(newP - spindexerVelocityPID.getP()) > 1e-9
                || Math.abs(newI - spindexerVelocityPID.getI()) > 1e-9
                || Math.abs(newD - spindexerVelocityPID.getD()) > 1e-9) {
            spindexerVelocityPID.setPID(newP, newI, newD);
        }
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward.
     */
    private double computeFeedforward(double velocity) {
        double kS = TuningManager.SPINDEXER_kS.get();
        double kV = TuningManager.SPINDEXER_kV.get();
        return kS * Math.signum(velocity) + kV * velocity;
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            io.stopSpindexer();
            io.stopRoller();
            return;
        }

        io.updateInputs(inputs);
        Logger.processInputs("Spindexer", inputs);
        updateGainsFromDashboard();

        // Tuning mode: dashboard velocity overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testRPS = TuningManager.SPINDEXER_TEST_VEL_RPS.get();
            if (Math.abs(testRPS) < 999.0) {
                setSpindexerVelocityRotPerSec(testRPS);
            }
            Logger.recordOutput("Spindexer/TuningMode", true);
        } else {
            Logger.recordOutput("Spindexer/TuningMode", false);
        }

        updateJamStateMachine();

        double volts;
        double pidOutput;
        double ffOutput;
        if (jamState == JamState.REVERSING) {
            // Drive the motor in the opposite direction to clear the jam.
            // Use feedforward only — no PID needed for a brief unblocking pulse.
            double reverseVelRadPerSec =
                    -jamCmdVelSign * Units.rotationsToRadians(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC);
            pidOutput = 0.0;
            ffOutput = computeFeedforward(reverseVelRadPerSec);
            volts = MathUtil.clamp(ffOutput, -12.0, 12.0);
        } else {
            pidOutput = spindexerVelocityPID.calculate(getSpindexerVelocityRadPerSec());
            ffOutput = computeFeedforward(spindexerVelocityPID.getSetpoint().position);
            volts = MathUtil.clamp(pidOutput + ffOutput, -12.0, 12.0);
        }

        io.setSpindexerVoltage(volts);

        double velocityErrorRotPerSec = Units.radiansToRotations(
                spindexerVelocityGoalRadPerSec - getSpindexerVelocityRadPerSec());

        Logger.recordOutput("Spindexer/SpindexerVelocityRadPerSec", getSpindexerVelocityRadPerSec());
        Logger.recordOutput("Spindexer/SpindexerVelocityRotPerSec", getSpindexerVelocityRotPerSec());
        Logger.recordOutput("Spindexer/SpindexerVelocityGoalRadPerSec", spindexerVelocityGoalRadPerSec);
        Logger.recordOutput(
                "Spindexer/SpindexerVelocityGoalRotPerSec",
                Units.radiansToRotations(spindexerVelocityGoalRadPerSec));
        Logger.recordOutput("Spindexer/PIDVelocityErrorRotPerSec", velocityErrorRotPerSec);
        Logger.recordOutput("Spindexer/SpindexerPidVolts", pidOutput);
        Logger.recordOutput("Spindexer/SpindexerFeedforwardVolts", ffOutput);
        Logger.recordOutput("Spindexer/SpindexerVoltage", volts);
        Logger.recordOutput("Spindexer/SpindexerPositionRotations", inputs.spindexerPositionRotations);
        Logger.recordOutput("Spindexer/RollerCurrent", inputs.rollerCurrentAmps);
        Logger.recordOutput("Spindexer/RotateCurrent", inputs.spindexerCurrentAmps);
        Logger.recordOutput("Spindexer/JamState", jamState.toString());
        Logger.recordOutput("Spindexer/IsJammed", jamState == JamState.REVERSING);
    }

    /**
     * Advances the jam-detection state machine one step (called once per periodic loop).
     *
     * <p>Jam condition: the motor is commanded to spin at a meaningful velocity
     * ({@code |goal| > JAM_DETECTION_MIN_CMD_VEL}) but either the measured velocity
     * is near zero ({@code |actual| < JAM_VELOCITY_THRESHOLD}) or the stator current
     * has spiked ({@code current > JAM_CURRENT_THRESHOLD}).  Both indicators can point
     * to a jammed ball — the OR lets either one start the debounce, while the debounce
     * window filters out transient spikes and the normal spin-up ramp.
     *
     * <p>Edge cases handled:
     * <ul>
     *   <li>Intentional stop (commanded velocity ≈ 0): {@code isCommandingMotion} is
     *       {@code false} — detection and reversal are both suppressed.</li>
     *   <li>Normal spin-up from rest: at {@code SPINDEXER_MAX_ACCELERATION_REV_PER_SEC_SQ = 2 rot/s²}
     *       the motor clears {@code JAM_VELOCITY_THRESHOLD} in ~0.25 s, which is shorter than
     *       {@code JAM_DEBOUNCE_SECONDS}, so no false trigger fires.</li>
     *   <li>Brief current transients during acceleration: debounce absorbs them.</li>
     *   <li>Command cancelled mid-reversal: the reversal is cut short and the machine
     *       transitions directly to COOLDOWN.</li>
     * </ul>
     */
    private void updateJamStateMachine() {
        boolean isCommandingMotion = Math.abs(spindexerVelocityGoalRadPerSec)
                > Constants.Spindexer.JAM_DETECTION_MIN_CMD_VEL_RAD_PER_SEC;
        boolean velocityNearZero = Math.abs(getSpindexerVelocityRadPerSec())
                < Constants.Spindexer.JAM_VELOCITY_THRESHOLD_RAD_PER_SEC;
        boolean currentSpike = inputs.spindexerCurrentAmps > Constants.Spindexer.JAM_CURRENT_THRESHOLD_AMPS;
        boolean jamCondition = isCommandingMotion && (velocityNearZero || currentSpike);

        switch (jamState) {
            case NORMAL:
                if (jamCondition) {
                    jamState = JamState.DEBOUNCING;
                    jamTimer.restart();
                }
                break;

            case DEBOUNCING:
                if (!jamCondition) {
                    // Condition cleared (e.g. motor spun up normally, brief current blip) — not a jam.
                    jamState = JamState.NORMAL;
                } else if (jamTimer.hasElapsed(Constants.Spindexer.JAM_DEBOUNCE_SECONDS)) {
                    // Jam confirmed — record which direction to reverse.
                    jamCmdVelSign = Math.signum(spindexerVelocityGoalRadPerSec);
                    jamState = JamState.REVERSING;
                    jamTimer.restart();
                }
                break;

            case REVERSING:
                // If the operator cancels the command (goal → 0) abort early.
                if (!isCommandingMotion || jamTimer.hasElapsed(Constants.Spindexer.JAM_REVERSE_SECONDS)) {
                    jamState = JamState.COOLDOWN;
                    jamTimer.restart();
                    // Reset the PID so it does not carry accumulated error from the reversal.
                    spindexerVelocityPID.reset(getSpindexerVelocityRadPerSec());
                }
                break;

            case COOLDOWN:
                // Return to NORMAL once cooldown expires or the motor is stopped.
                if (!isCommandingMotion || jamTimer.hasElapsed(Constants.Spindexer.JAM_COOLDOWN_SECONDS)) {
                    jamState = JamState.NORMAL;
                }
                break;
        }
    }

    private void setRollerReverse() {
        io.setRollerPercent(-Constants.Spindexer.ROLLER_SPEED);
    }
}
