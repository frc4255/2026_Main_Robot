package frc.robot.sim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import org.littletonrobotics.junction.Logger;
import java.util.function.Supplier;
import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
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
    private static final double HOOD_RANGE_DEG = 45.0;
    private static final double EXTENSION_FILTER_RATE_M_PER_SEC =
            SimConstants.IntakeSim.EXTENSION_MAX_VEL_M_PER_SEC;

    private final Turret turret;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final Intake intake;
    private final Spindexer spindexer;
    private final CommandXboxController driver;
    private final Supplier<Rotation2d> headingSupplier;
    private final Supplier<Rotation2d> turretFieldYawSupplier;
    private final RobotState robotState;

    private double visualTurretDeg;
    private final double visualHoodMinDeg;
    private final double visualHoodMaxDeg;
    private double visualHoodDeg;
    private double intakeExtensionMeters;
    private double intakeExtensionGoalMeters;
    private double spindexerPositionRotations;
    private double lastTimestampSec;

    public SimVisualizer(
            Turret turret,
            VariableHood hood,
            Flywheel flywheel,
            Intake intake,
            Spindexer spindexer,
            CommandXboxController driver,
            Supplier<Rotation2d> headingSupplier,
            Supplier<Rotation2d> turretFieldYawSupplier,
            RobotState robotState) {
        this.turret = turret;
        this.hood = hood;
        this.flywheel = flywheel;
        this.intake = intake;
        this.spindexer = spindexer;
        this.driver = driver;
        this.headingSupplier = headingSupplier;
        this.turretFieldYawSupplier = turretFieldYawSupplier;
        this.robotState = robotState;

        visualTurretDeg = Math.toDegrees(turret.getAngleRadians());
        visualHoodMinDeg = 0.0;
        visualHoodMaxDeg = HOOD_RANGE_DEG;
        visualHoodDeg = clampHood(0.0);
        intakeExtensionMeters = clampIntake(intake.getExtensionMeters());
        intakeExtensionGoalMeters = intakeExtensionMeters;
        spindexerPositionRotations = spindexer.getSpindexerPositionRotations();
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
        updateTurret(dt);
        updateHood(dt);
        updateSpindexer();

        // Turret chain: base at origin, one segment for turret
        Pose3d[] turretPoses = buildChain(
                SimConstants.Mechanism3d.SHOOTER_ROOT_X_M,
                SimConstants.Mechanism3d.SHOOTER_ROOT_Y_M,
                SimConstants.Mechanism3d.SHOOTER_ROOT_Z_M,
                0.0,
                new double[] {SimConstants.Mechanism.SHOOTER_TURRET_LENGTH_M},
                new double[] {visualTurretDeg});

        Pose3d[] hoodPoses = buildHoodChain(visualTurretDeg, visualHoodDeg);

        // Intake extension: translate along +X as the trigger is held/released.
        Pose3d[] intakePoses = new Pose3d[] {
                new Pose3d(
                        SimConstants.Mechanism3d.INTAKE_ROOT_X_M + intakeExtensionMeters,
                        SimConstants.Mechanism3d.INTAKE_ROOT_Y_M,
                        SimConstants.Mechanism3d.INTAKE_ROOT_Z_M,
                        Rotation3d.kZero)
        };

        // Spindexer: pure rotation in place.
        double spindexerYawRad = spindexerPositionRotations * 2.0 * Math.PI;
        Pose3d[] spindexerPoses = new Pose3d[] {
                new Pose3d(
                        SimConstants.Mechanism3d.SPINDEXER_ROOT_X_M,
                        SimConstants.Mechanism3d.SPINDEXER_ROOT_Y_M,
                        SimConstants.Mechanism3d.SPINDEXER_ROOT_Z_M,
                        new Rotation3d(0.0, 0.0, spindexerYawRad))
        };

        // Combined component array matching a 4-component model: turret base, hood, intake, spindexer.
        Pose3d[] componentPoses = new Pose3d[] {
                new Pose3d(
                        SimConstants.Mechanism3d.SHOOTER_ROOT_X_M,
                        SimConstants.Mechanism3d.SHOOTER_ROOT_Y_M,
                        SimConstants.Mechanism3d.SHOOTER_ROOT_Z_M,
                        Rotation3d.kZero),
                hoodPoses[0],
                intakePoses[0],
                spindexerPoses[0]
        };

        Logger.recordOutput(SimConstants.Mechanism3d.TURRET_TOPIC, turretPoses);
        Logger.recordOutput(SimConstants.Mechanism3d.HOOD_TOPIC, hoodPoses);
        Logger.recordOutput(SimConstants.Mechanism3d.INTAKE_TOPIC, intakePoses);
        Logger.recordOutput(SimConstants.Mechanism3d.SPINDEXER_TOPIC, spindexerPoses);
        Logger.recordOutput(SimConstants.Mechanism3d.COMPONENTS_TOPIC, componentPoses);

        Logger.recordOutput("Sim/Mechanism3d/DebugState",
                new double[] {visualTurretDeg, visualHoodDeg, spindexerPositionRotations});
    }

    private Pose3d[] buildChain(double rootX, double rootY, double rootZ, double baseYawRad,
                                double[] segmentLengths, double[] segmentAnglesDeg) {
        Pose3d[] poses = new Pose3d[segmentLengths.length];
        Pose3d current = new Pose3d(rootX, rootY, rootZ, new Rotation3d(0.0, 0.0, baseYawRad));
        for (int i = 0; i < segmentLengths.length; i++) {
            Transform3d jointRotation = new Transform3d(
                    0.0, 0.0, 0.0,
                    new Rotation3d(0.0, 0.0, Math.toRadians(segmentAnglesDeg[i])));
            Transform3d jointTranslation = new Transform3d(
                    segmentLengths[i], 0.0, 0.0, Rotation3d.kZero);

            current = current.transformBy(jointRotation).transformBy(jointTranslation);
            poses[i] = current;
        }
        return poses;
    }

    private void updateIntake(double dt) {
        intakeExtensionGoalMeters =
                clampIntake(intake.getExtensionMeters());
        double delta = EXTENSION_FILTER_RATE_M_PER_SEC * dt;
        double error = intakeExtensionGoalMeters - intakeExtensionMeters;
        double step = MathUtil.clamp(error, -delta, delta);
        intakeExtensionMeters = clampIntake(intakeExtensionMeters + step);
    }

    private void updateTurret(double dt) {
        double headingSign = Constants.ShotParameters.TURRET_HEADING_SIGN;
        double robotHeadingRad = headingSupplier.get().getRadians() * headingSign;
        Rotation2d fieldSetpoint = robotState != null ? robotState.getLastTurretFieldSetpoint() : null;

        // Use the ghost/debug field setpoint converted to robot frame; fall back to measured turret.
        double targetVisualRad = (fieldSetpoint != null)
                ? (fieldSetpoint.getRadians() - robotHeadingRad)
                : turret.getAngleRadians();
        visualTurretDeg = Math.toDegrees(targetVisualRad);

        Logger.recordOutput("Sim/Turret/TurretDeg", visualTurretDeg);
    }

    private void updateHood(double dt) {
        double hoodDeg = Math.toDegrees(hood.getAngleRadians());
        visualHoodDeg = clampHood(hoodDeg);
    }

    private void updateSpindexer() {
        spindexerPositionRotations = spindexer.getSpindexerPositionRotations();
    }

    /**
     * Build a hood joint chain rooted at the turret end. Hood rotates about its edge in the same
     * direction the turret points, and follows the turret rotation.
     */
    private Pose3d[] buildHoodChain(double turretDeg, double hoodDeg) {
        double rootX = SimConstants.Mechanism3d.SHOOTER_ROOT_X_M;
        double rootY = SimConstants.Mechanism3d.SHOOTER_ROOT_Y_M;
        double rootZ = SimConstants.Mechanism3d.SHOOTER_ROOT_Z_M;

        // Turret base orientation
        Rotation3d pivotRot = new Rotation3d(0.0, 0.0, Math.toRadians(turretDeg));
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

    private double clampHood(double angleDeg) {
        return MathUtil.clamp(angleDeg, visualHoodMinDeg, visualHoodMaxDeg);
    }

    private double clampIntake(double extensionMeters) {
        return MathUtil.clamp(extensionMeters, 0.0, SimConstants.Mechanism.INTAKE_MAX_EXTENSION_M);
    }
}
