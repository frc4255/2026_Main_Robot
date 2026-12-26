package frc.robot.subsystems.Spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Spindexer extends SubsystemBase {
    private final SpindexerIO io;
    private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

    private final ProfiledPIDController spindexerVelocityPID;
    private double spindexerVelocityGoalRadPerSec;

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
            if (isRollerEnabled()) {
                io.setRollerPercent(Constants.Spindexer.ROLLER_SPEED);
            } else {
                io.stopRoller();
            }
            Logger.recordOutput("Spindexer/TuningMode", true);
        } else {
            Logger.recordOutput("Spindexer/TuningMode", false);
        }

        double pidOutput = spindexerVelocityPID.calculate(getSpindexerVelocityRadPerSec());
        double ffOutput = computeFeedforward(spindexerVelocityPID.getSetpoint().position);
        double volts = MathUtil.clamp(pidOutput + ffOutput, -12.0, 12.0);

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
        Logger.recordOutput("Spindexer/RollerEnabled", isRollerEnabled());
        Logger.recordOutput("Spindexer/RotateCurrent", inputs.spindexerCurrentAmps);
        Logger.recordOutput("Spindexer/JamState", "DISABLED");
        Logger.recordOutput("Spindexer/IsJammed", false);
    }

    private void setRollerReverse() {
        io.setRollerPercent(-Constants.Spindexer.ROLLER_SPEED);
    }

    private boolean isRollerEnabled() {
        return TuningManager.SPINDEXER_ROLLER_ENABLED.get() > 0.5;
    }
}
