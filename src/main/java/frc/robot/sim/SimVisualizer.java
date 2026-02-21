package frc.robot.sim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.littletonrobotics.junction.Logger;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Pivot.Pivot;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Mechanism3d visualization for AdvantageScope using custom assets.
 *
 * <p>Publishes raw {@code Pose3d[]} chains (no Mechanism2d objects) so AdvantageScope can attach
 * GLB assets directly. Topic names live in {@link SimConstants.Mechanism3d}, and assets should be
 * placed in {@link SimConstants.Mechanism3d#ASSET_DIRECTORY}.
 *
 * <p>Adjust lengths in {@link SimConstants.Mechanism}.
 */
public class SimVisualizer {
    private static final double PIVOT_MIN_DEG = 0.0;
    private static final double PIVOT_MAX_DEG = 270.0;
    private static final double PIVOT_RATE_DEG_PER_SEC = 60.0;
    private static final double HOOD_RATE_DEG_PER_SEC = 40.0;
    private static final double HOOD_RANGE_DEG = 45.0;
    private static final double INTAKE_EXTEND_TIME_S = 1.0;
    private static final double INTAKE_EXTEND_RATE_M_PER_SEC =
            SimConstants.Mechanism.INTAKE_ARM_LENGTH_M / INTAKE_EXTEND_TIME_S;
    private static final double TRIGGER_DEADBAND = 0.05;
    private static final double SPINDEXER_FALLBACK_SPIN_DEG_PER_SEC = 720.0;

    private final Pivot pivot;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final Intake intake;
    private final Spindexer spindexer;
    private final CommandXboxController driver;

    private double visualPivotDeg;
    private final double visualHoodMinDeg;
    private final double visualHoodMaxDeg;
    private double visualHoodDeg;
    private double intakeExtensionMeters;
    private double spindexerAngleDeg;
    private double lastTimestampSec;

    public SimVisualizer(Pivot pivot, VariableHood hood, Flywheel flywheel, Intake intake, Spindexer spindexer,
            CommandXboxController driver) {
        this.pivot = pivot;
        this.hood = hood;
        this.flywheel = flywheel;
        this.intake = intake;
        this.spindexer = spindexer;
        this.driver = driver;

        visualPivotDeg = clampPivot(Math.toDegrees(pivot.getAngleRadians()));
        visualHoodMinDeg = 0.0;
        visualHoodMaxDeg = HOOD_RANGE_DEG;
        visualHoodDeg = clampHood(0.0);
        intakeExtensionMeters = clampIntake(intake.getPivotPosition() * SimConstants.Mechanism.INTAKE_ARM_LENGTH_M);
        spindexerAngleDeg = 0.0;
        lastTimestampSec = Timer.getFPGATimestamp();
    }

    public void update() {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestampSec;
        if (dt <= 0.0 || dt > 0.1) {
            dt = SimConstants.LOOP_PERIOD_S;
        }
        lastTimestampSec = now;

        updateIntake(dt);
        updatePivot(dt);
        updateHood(dt);
        updateSpindexer(dt);

        // Turret chain: base at origin, one segment for pivot
        Pose3d[] turretPoses = buildChain(
                SimConstants.Mechanism3d.SHOOTER_ROOT_X_M,
                SimConstants.Mechanism3d.SHOOTER_ROOT_Y_M,
                SimConstants.Mechanism3d.SHOOTER_ROOT_Z_M,
                new double[] {SimConstants.Mechanism.SHOOTER_PIVOT_LENGTH_M},
                new double[] {visualPivotDeg});

        Pose3d[] hoodPoses = buildHoodChain(visualPivotDeg, visualHoodDeg);

        // Intake extension: translate along +X as the trigger is held/released.
        Pose3d[] intakePoses = new Pose3d[] {
                new Pose3d(
                        SimConstants.Mechanism3d.INTAKE_ROOT_X_M + intakeExtensionMeters,
                        SimConstants.Mechanism3d.INTAKE_ROOT_Y_M,
                        SimConstants.Mechanism3d.INTAKE_ROOT_Z_M,
                        Rotation3d.kZero)
        };

        // Spindexer: single segment showing rotation about y-axis
        Pose3d[] spindexerPoses = buildChain(
                SimConstants.Mechanism3d.SPINDEXER_ROOT_X_M,
                SimConstants.Mechanism3d.SPINDEXER_ROOT_Y_M,
                SimConstants.Mechanism3d.SPINDEXER_ROOT_Z_M,
                new double[] {SimConstants.Mechanism.SPINDEXER_LENGTH_M},
                new double[] {spindexerAngleDeg});

        Logger.recordOutput(SimConstants.Mechanism3d.TURRET_TOPIC, turretPoses);
        Logger.recordOutput(SimConstants.Mechanism3d.HOOD_TOPIC, hoodPoses);
        Logger.recordOutput(SimConstants.Mechanism3d.INTAKE_TOPIC, intakePoses);
        Logger.recordOutput(SimConstants.Mechanism3d.SPINDEXER_TOPIC, spindexerPoses);

        Logger.recordOutput("Sim/Mechanism3d/DebugAnglesDeg",
                new double[] {visualPivotDeg, visualHoodDeg, spindexerAngleDeg});
    }

    private Pose3d[] buildChain(double rootX, double rootY, double rootZ, double[] segmentLengths, double[] segmentAnglesDeg) {
        Pose3d[] poses = new Pose3d[segmentLengths.length];
        Pose3d current = new Pose3d(rootX, rootY, rootZ, Rotation3d.kZero);
        for (int i = 0; i < segmentLengths.length; i++) {
            Rotation3d nextRotation = current.getRotation().plus(
                    new Rotation3d(0.0, 0.0, Math.toRadians(segmentAnglesDeg[i])));
            Pose3d jointPose = new Pose3d(current.getTranslation(), nextRotation);
            poses[i] = jointPose;
            current = jointPose.transformBy(new Transform3d(segmentLengths[i], 0.0, 0.0, Rotation3d.kZero));
        }
        return poses;
    }

    private void updateIntake(double dt) {
        double delta = INTAKE_EXTEND_RATE_M_PER_SEC * dt;
        boolean extend = getLeftTriggerAxis() > TRIGGER_DEADBAND;
        intakeExtensionMeters = clampIntake(intakeExtensionMeters + (extend ? delta : -delta));
    }

    private void updatePivot(double dt) {
        boolean up = driver.rightBumper().getAsBoolean();
        boolean down = driver.leftBumper().getAsBoolean();
        double direction = up == down ? 0.0 : (up ? 1.0 : -1.0);
        if (direction != 0.0) {
            visualPivotDeg = clampPivot(visualPivotDeg + direction * PIVOT_RATE_DEG_PER_SEC * dt);
        }
    }

    private void updateHood(double dt) {
        boolean up = driver.getHID().getYButton();
        boolean down = driver.getHID().getBButton();
        double direction = up == down ? 0.0 : (up ? 1.0 : -1.0);
        if (direction != 0.0) {
            visualHoodDeg = clampHood(visualHoodDeg + direction * HOOD_RATE_DEG_PER_SEC * dt);
        }
    }

    private void updateSpindexer(double dt) {
        double leftTrigger = getLeftTriggerAxis();
        boolean spinActive = leftTrigger > TRIGGER_DEADBAND || Math.abs(spindexer.getSpindexerVelocity()) > 0.05;
        double rateDegPerSec = -spindexer.getSpindexerVelocity() * 360.0;
        if (Math.abs(rateDegPerSec) < 1e-3 && spinActive) {
            rateDegPerSec = -SPINDEXER_FALLBACK_SPIN_DEG_PER_SEC;
        }
        spindexerAngleDeg = wrapDegrees(spindexerAngleDeg + rateDegPerSec * dt);
    }

    private double getLeftTriggerAxis() {
        return driver.getHID().getRawAxis(SimConstants.DriverControls.LEFT_TRIGGER_AXIS);
    }

    /**
     * Build a hood joint chain rooted at the turret end. Hood rotates about its edge in the same
     * direction the turret points, and follows the turret rotation.
     */
    private Pose3d[] buildHoodChain(double pivotDeg, double hoodDeg) {
        double rootX = SimConstants.Mechanism3d.SHOOTER_ROOT_X_M;
        double rootY = SimConstants.Mechanism3d.SHOOTER_ROOT_Y_M;
        double rootZ = SimConstants.Mechanism3d.SHOOTER_ROOT_Z_M;

        // Turret base orientation
        Rotation3d pivotRot = new Rotation3d(0.0, 0.0, Math.toRadians(pivotDeg));
        Rotation3d modelYaw = new Rotation3d(0.0, 0.0,
                Math.toRadians(SimConstants.Mechanism.HOOD_MODEL_YAW_OFFSET_DEG));
        double axisYawRad = Math.toRadians(SimConstants.Mechanism.HOOD_AXIS_YAW_OFFSET_DEG);
        Rotation3d axisYaw = new Rotation3d(0.0, 0.0, axisYawRad);
        Rotation3d axisYawInverse = new Rotation3d(0.0, 0.0, -axisYawRad);

        // Rotate about the turret flywheel pivot point. Rotation order/direction stays the same.
        double pivotOffset = SimConstants.Mechanism.HOOD_PIVOT_OFFSET_M;
        Transform3d toPivot = new Transform3d(0.0, pivotOffset, 0.0, Rotation3d.kZero);
        Transform3d fromPivot = new Transform3d(0.0, -pivotOffset, 0.0, Rotation3d.kZero);
        Pose3d hoodOrigin = new Pose3d(rootX, rootY, rootZ, pivotRot)
                .transformBy(new Transform3d(0.0, 0.0, 0.0, modelYaw))
                .transformBy(new Transform3d(0.0, 0.0, 0.0, axisYaw))
                .transformBy(toPivot)
                .transformBy(new Transform3d(0.0, 0.0, 0.0, new Rotation3d(0.0, Math.toRadians(hoodDeg), 0.0)))
                .transformBy(fromPivot)
                .transformBy(new Transform3d(0.0, 0.0, 0.0, axisYawInverse));

        Pose3d hoodTip = hoodOrigin.transformBy(
                new Transform3d(SimConstants.Mechanism.HOOD_LENGTH_M, 0.0, 0.0, Rotation3d.kZero));

        return new Pose3d[] {hoodOrigin, hoodTip};
    }

    private double clampPivot(double angleDeg) {
        return MathUtil.clamp(angleDeg, PIVOT_MIN_DEG, PIVOT_MAX_DEG);
    }

    private double clampHood(double angleDeg) {
        return MathUtil.clamp(angleDeg, visualHoodMinDeg, visualHoodMaxDeg);
    }

    private double clampIntake(double extensionMeters) {
        return MathUtil.clamp(extensionMeters, 0.0, SimConstants.Mechanism.INTAKE_ARM_LENGTH_M);
    }

    private double wrapDegrees(double degrees) {
        return MathUtil.inputModulus(degrees, 0.0, 360.0);
    }
}
