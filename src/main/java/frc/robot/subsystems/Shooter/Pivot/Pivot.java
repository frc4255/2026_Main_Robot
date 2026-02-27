package frc.robot.subsystems.Shooter.Pivot;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Shooter.ShooterConstants;
import org.littletonrobotics.junction.Logger;

public class Pivot extends SubsystemBase {
    private final PivotIO io;
    private final PivotIOInputsAutoLogged inputs = new PivotIOInputsAutoLogged();

    private final ProfiledPIDController controller =
            new ProfiledPIDController(
                    ShooterConstants.Pivot.PIVOT_kP,
                    ShooterConstants.Pivot.PIVOT_kI,
                    ShooterConstants.Pivot.PIVOT_kD,
                    new TrapezoidProfile.Constraints(
                            ShooterConstants.Pivot.PIVOT_MAX_VELOCITY_RAD_PER_SEC,
                            ShooterConstants.Pivot.PIVOT_MAX_ACCELERATION_RAD_PER_SEC_SQ));

    private final SimpleMotorFeedforward feedforward =
            new SimpleMotorFeedforward(
                    ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kS,
                    ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kV,
                    ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kA);

    @SuppressWarnings("unused")
    private final Supplier<Pose2d> poseSupplier;

    private double goalAngleRad = 0.0;
    private boolean goalInitialized = false;

    public Pivot(Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new PivotIOReal() : new PivotIOSim(), poseSupplier);
    }

    public Pivot(PivotIO io, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.poseSupplier = poseSupplier;

        // Provide a simulation fallback so the turret visibly moves even with untuned gains.
        if (RobotBase.isSimulation()
                && Math.abs(ShooterConstants.Pivot.PIVOT_kP) < 1e-6
                && Math.abs(ShooterConstants.Pivot.PIVOT_kI) < 1e-6
                && Math.abs(ShooterConstants.Pivot.PIVOT_kD) < 1e-6) {
            controller.setPID(8.0, 0.0, 0.4);
        }

        controller.setTolerance(ShooterConstants.Pivot.PIVOT_POSITION_TOLERANCE_RAD);
        controller.setGoal(0.0);
    }

    public void setGoalDegrees(double angleDeg) {
        setGoalRadians(Math.toRadians(angleDeg));
    }

    public void setGoalRadians(double angleRad) {
        goalAngleRad = clampToLimits(angleRad, inputs.positionRad);
        controller.setGoal(goalAngleRad);
        goalInitialized = true;
    }

    /** Set a field-relative goal (world angle), compensating for chassis heading. */
    public void setFieldRelativeGoal(Rotation2d fieldRelativeAngle, Rotation2d robotHeading) {
        Rotation2d turretAngle = fieldRelativeAngle.minus(robotHeading);
        setGoalRadians(turretAngle.getRadians());
    }

    public boolean atGoal() {
        return controller.atGoal();
    }

    public double getAngleRadians() {
        return inputs.positionRad;
    }

    public void stop() {
        io.stop();
    }

    @Override
    public void periodic() {
        updateInputs();
        runController();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Pivot", inputs);
    }

    private void runController() {
        if (!goalInitialized) {
        goalAngleRad = clampToLimits(inputs.positionRad, inputs.positionRad);
        controller.reset(goalAngleRad);
        controller.setGoal(goalAngleRad);
        goalInitialized = true;
    }

        controller.setGoal(clampToLimits(goalAngleRad, inputs.positionRad));
        double pidOutput = controller.calculate(inputs.positionRad);
        TrapezoidProfile.State setpoint = controller.getSetpoint();
        double ffVolts = feedforward.calculate(setpoint.velocity);
        double volts = MathUtil.clamp(pidOutput + ffVolts, -12.0, 12.0);

        io.setVoltage(volts);

        Logger.recordOutput("Pivot/GoalRad", goalAngleRad);
        Logger.recordOutput("Pivot/ControllerSetpointRad", setpoint.position);
        Logger.recordOutput("Pivot/ControllerSetpointVelRadPerSec", setpoint.velocity);
        Logger.recordOutput("Pivot/AppliedVolts", volts);
    }

    /**
     * Clamp to mechanical limits but choose the nearest reachable wrap to avoid large jumps when the
     * desired angle falls outside the 0-270 degree window.
     */
    private double clampToLimits(double desiredAngleRad, double currentAngleRad) {
        double min = ShooterConstants.Pivot.MIN_ANGLE_RAD;
        double max = ShooterConstants.Pivot.MAX_ANGLE_RAD;
        if (max <= min) {
            return desiredAngleRad;
        }

        double span = max - min;
        double twoPi = 2.0 * Math.PI;

        // Generate candidate wraps that land within the legal window.
        double base = desiredAngleRad;
        // Bring base into [min - 2π, max + 2π] to keep candidate count small
        while (base > max + twoPi) base -= twoPi;
        while (base < min - twoPi) base += twoPi;

        double[] candidates = new double[] {base, base + twoPi, base - twoPi};
        double best = MathUtil.clamp(base, min, max);
        double bestError = Math.abs(best - currentAngleRad);

        for (double cand : candidates) {
            if (cand < min || cand > max) {
                continue;
            }
            double err = Math.abs(cand - currentAngleRad);
            if (err < bestError) {
                bestError = err;
                best = cand;
            }
        }

        return MathUtil.clamp(best, min, max);
    }
}
