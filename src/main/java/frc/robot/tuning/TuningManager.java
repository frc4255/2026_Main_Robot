package frc.robot.tuning;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Shooter.ShooterConstants;
/**
 * Central registry for every tunable PID/FF/mechanism gain on the robot.
 *
 * <p>Every gain is published to SmartDashboard under {@code Tuning/<Subsystem>/<Gain>} at robot
 * startup, and subsystems read them back each loop via {@link TunableNumber#get()}. This means you
 * can change any gain from AdvantageScope, Shuffleboard, or Glass and see the effect instantly —
 * no redeploy required.
 *
 * <p>Defaults are sim-aware: when running in simulation, gains are seeded from
 * {@link SimConstants.Tuning} so the sim works out of the box.
 *
 * <p>After you find good values, copy them back into Constants.java / ShooterConstants.java so
 * they persist across reboots.
 */
public final class TuningManager {
    private TuningManager() {}

    /** Pick the correct default for the current runtime (real hardware vs simulation). */
    private static double realOrSim(double real, double sim) {
        return RobotBase.isReal() ? real : sim;
    }

    // ────────────────────────── FLYWHEEL ──────────────────────────
    public static final TunableNumber FLYWHEEL_kP =
            new TunableNumber("Flywheel/kP", realOrSim(
                    ShooterConstants.FlyWheel.FLYWHEEL_kP,
                    SimConstants.Tuning.Flywheel.FLYWHEEL_kP));
    /** kD rejects ball-hit disturbances: the sudden speed drop creates a large d(error)/dt spike
     *  that kD immediately counteracts with a corrective voltage. Tune upward after kP is set. */
    public static final TunableNumber FLYWHEEL_kD =
            new TunableNumber("Flywheel/kD", realOrSim(
                    ShooterConstants.FlyWheel.FLYWHEEL_kD, 0.0));
    public static final TunableNumber FLYWHEEL_kS =
            new TunableNumber("Flywheel/kS", realOrSim(
                    ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kS,
                    SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kS));
    public static final TunableNumber FLYWHEEL_kV =
            new TunableNumber("Flywheel/kV", realOrSim(
                    ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kV,
                    SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kV));
    public static final TunableNumber FLYWHEEL_kA =
            new TunableNumber("Flywheel/kA", realOrSim(
                    ShooterConstants.FlyWheel.FLYWHEEL_FEEDFORWARD_kA,
                    SimConstants.Tuning.Flywheel.FLYWHEEL_FEEDFORWARD_kA));
    /** Manually command a flywheel RPM for testing (0 = use supervisor). */
    public static final TunableNumber FLYWHEEL_TEST_RPM =
            new TunableNumber("Flywheel/TestRPM", 0);
    /**
     * When active (>0.5) in tuning mode, the flywheel uses the ShotModel-calculated RPM
     * instead of FLYWHEEL_TEST_RPM. This lets you sweep hood angle while the physics model
     * drives the flywheel automatically.
     */
    public static final TunableNumber FLYWHEEL_USE_SHOT_MODEL =
            new TunableNumber("Flywheel/UseShotModel", 0.0);

    // ────────────────────────── TURRET ──────────────────────────
    public static final TunableNumber TURRET_kP =
            new TunableNumber("Turret/kP", realOrSim(
                    ShooterConstants.Turret.TURRET_kP,
                    SimConstants.Tuning.Turret.TURRET_kP));
    public static final TunableNumber TURRET_kI =
            new TunableNumber("Turret/kI", realOrSim(
                    ShooterConstants.Turret.TURRET_kI,
                    SimConstants.Tuning.Turret.TURRET_kI));
    public static final TunableNumber TURRET_kD =
            new TunableNumber("Turret/kD", realOrSim(
                    ShooterConstants.Turret.TURRET_kD,
                    SimConstants.Tuning.Turret.TURRET_kD));
    public static final TunableNumber TURRET_kS =
            new TunableNumber("Turret/kS", realOrSim(
                    ShooterConstants.Turret.TURRET_FEEDFORWARD_kS,
                    SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kS));
    public static final TunableNumber TURRET_kV =
            new TunableNumber("Turret/kV", realOrSim(
                    ShooterConstants.Turret.TURRET_FEEDFORWARD_kV,
                    SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kV));
    public static final TunableNumber TURRET_kA =
            new TunableNumber("Turret/kA", realOrSim(
                    ShooterConstants.Turret.TURRET_FEEDFORWARD_kA,
                    SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kA));
    public static final TunableNumber TURRET_PROFILE_MAX_VELOCITY_RAD_PER_SEC =
            new TunableNumber(
                    "Turret/ProfileMaxVelocityRadPerSec",
                    ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC);
    public static final TunableNumber TURRET_PROFILE_MAX_ACCELERATION_RAD_PER_SEC_SQ =
            new TunableNumber(
                    "Turret/ProfileMaxAccelerationRadPerSecSq",
                    ShooterConstants.Turret.TURRET_MAX_ACCELERATION_RAD_PER_SEC_SQ);
    /**
     * Manually command a robot-relative turret angle for testing (9999 = disabled).
     * 0° = forward, positive = CCW. Takes lower priority than TestFieldAngleDeg.
     * Valid range: [-360, 360]. Values outside this range are treated as "disabled."
     */
    public static final TunableNumber TURRET_TEST_ANGLE_DEG =
            new TunableNumber("Turret/TestRobotAngleDeg", 9999.0);
    /**
     * Manually command a field-relative turret angle for testing (9999 = disabled).
     * 0° = field +X direction. Takes priority over TestRobotAngleDeg when both are set.
     * Valid range: [-360, 360]. Values outside this range are treated as "disabled."
     */
    public static final TunableNumber TURRET_TEST_FIELD_ANGLE_DEG =
            new TunableNumber("Turret/TestFieldAngleDeg", 9999.0);
    /**
     * Target override for tuning mode. Only active when {@link #isTuningMode()} is true.
     * <ul>
     *   <li>0 = AUTO (normal field-position-based selection)</li>
     *   <li>1 = FORCE_HUB (always aim at alliance hub)</li>
     *   <li>2 = FORCE_SHUTTLE (always aim at shuttle target)</li>
     * </ul>
     */
    public static final TunableNumber TURRET_TARGET_OVERRIDE =
            new TunableNumber("Turret/TargetOverride", 0.0);

    // ────────────────────────── VARIABLE HOOD ──────────────────────────
    public static final TunableNumber HOOD_kP =
            new TunableNumber("Hood/kP", realOrSim(
                    ShooterConstants.VariableHood.VARIABLE_HOOD_kP,
                    SimConstants.Tuning.VariableHood.VARIABLE_HOOD_kP));
    public static final TunableNumber HOOD_kD =
            new TunableNumber("Hood/kD", realOrSim(
                    0.0, SimConstants.Tuning.VariableHood.VARIABLE_HOOD_kD));
    public static final TunableNumber HOOD_kS =
            new TunableNumber("Hood/kS", realOrSim(
                    ShooterConstants.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kS,
                    SimConstants.Tuning.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kS));
    public static final TunableNumber HOOD_kV =
            new TunableNumber("Hood/kV", realOrSim(
                    ShooterConstants.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kV,
                    SimConstants.Tuning.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kV));
    /**
     * Manually command a hood angle in degrees for testing (9999 = disabled).
     * Units match the interpolation table (SHOT_LOOKUP) and ShotModel output.
     */
    public static final TunableNumber HOOD_TEST_ANGLE_DEG =
            new TunableNumber("Hood/TestAngleDeg", 9999.0);

    // ────────────────────────── INTAKE ──────────────────────────
    public static final TunableNumber INTAKE_EXT_kP =
            new TunableNumber("Intake/Extension_kP", Constants.Intake.EXTENSION_kP);
    public static final TunableNumber INTAKE_EXT_kI =
            new TunableNumber("Intake/Extension_kI", Constants.Intake.EXTENSION_kI);
    public static final TunableNumber INTAKE_EXT_kD =
            new TunableNumber("Intake/Extension_kD", Constants.Intake.EXTENSION_kD);
    public static final TunableNumber INTAKE_EXT_kS =
            new TunableNumber("Intake/Extension_kS", Constants.Intake.EXTENSION_kS);
    public static final TunableNumber INTAKE_EXT_kV =
            new TunableNumber("Intake/Extension_kV", Constants.Intake.EXTENSION_kV);
    public static final TunableNumber INTAKE_EXT_kA =
            new TunableNumber("Intake/Extension_kA", Constants.Intake.EXTENSION_kA);
    public static final TunableNumber INTAKE_EXT_MAX_VELOCITY_MPS =
            new TunableNumber(
                    "Intake/Extension_MaxVelocityMps",
                    Constants.Intake.EXTENSION_MAX_VELOCITY_METERS_PER_SEC);
    public static final TunableNumber INTAKE_EXT_MAX_ACCELERATION_MPS2 =
            new TunableNumber(
                    "Intake/Extension_MaxAccelerationMps2",
                    Constants.Intake.EXTENSION_MAX_ACCELERATION_METERS_PER_SEC_SQ);
    public static final TunableNumber INTAKE_EXT_POSITION_TOLERANCE_M =
            new TunableNumber(
                    "Intake/Extension_PositionToleranceM",
                    Constants.Intake.POSITION_TOLERANCE_METERS);
    public static final TunableNumber INTAKE_ROLLER_VOLTAGE =
            new TunableNumber("Intake/RollerVoltage", Constants.Intake.ROLLER_VOLTAGE);
    /** Manually command an intake position for testing (9999 = disabled). */
    public static final TunableNumber INTAKE_TEST_POSITION_METERS =
            new TunableNumber("Intake/TestPositionMeters", 9999.0);

    // ────────────────────────── SPINDEXER ──────────────────────────
    public static final TunableNumber SPINDEXER_kP =
            new TunableNumber("Spindexer/kP", Constants.Spindexer.SPINDEXER_kP);
    public static final TunableNumber SPINDEXER_kI =
            new TunableNumber("Spindexer/kI", Constants.Spindexer.SPINDEXER_kI);
    public static final TunableNumber SPINDEXER_kD =
            new TunableNumber("Spindexer/kD", Constants.Spindexer.SPINDEXER_kD);
    public static final TunableNumber SPINDEXER_kS =
            new TunableNumber("Spindexer/kS", Constants.Spindexer.SPINDEXER_kS);
    public static final TunableNumber SPINDEXER_kV =
            new TunableNumber("Spindexer/kV", Constants.Spindexer.SPINDEXER_kV);
    public static final TunableNumber SPINDEXER_ROLLER_SPEED =
            new TunableNumber("Spindexer/RollerSpeed", Constants.Spindexer.ROLLER_SPEED);
    /** Manually command a spindexer velocity for testing (9999 = disabled). */
    public static final TunableNumber SPINDEXER_TEST_VEL_RPS =
            new TunableNumber("Spindexer/TestVelocityRPS", 9999.0);

    // ────────────────────────── SWERVE DRIVE ──────────────────────────
    public static final TunableNumber SWERVE_DRIVE_kP =
            new TunableNumber("Swerve/Drive_kP", Constants.Swerve.driveKP);
    public static final TunableNumber SWERVE_DRIVE_kS =
            new TunableNumber("Swerve/Drive_kS", Constants.Swerve.driveKS);
    public static final TunableNumber SWERVE_DRIVE_kV =
            new TunableNumber("Swerve/Drive_kV", Constants.Swerve.driveKV);
    public static final TunableNumber SWERVE_DRIVE_kA =
            new TunableNumber("Swerve/Drive_kA", Constants.Swerve.driveKA);

    // ────────────────────────── SHOT TABLE ──────────────────────────
    // Empirical calibration points for the dual interpolation table shot model.
    // Adjust these on the dashboard to tune hood angle and flywheel RPM per distance.
    // After finding good values, copy them back into Constants.ShotParameters.SHOT_LOOKUP.

    private static final double[] SHOT_DISTANCES = {1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5};

    public static final TunableNumber SHOT_HOOD_1_0M =
            new TunableNumber("ShotTable/Hood_1.0m", Constants.ShotParameters.SHOT_LOOKUP[0].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_1_5M =
            new TunableNumber("ShotTable/Hood_1.5m", Constants.ShotParameters.SHOT_LOOKUP[1].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_2_0M =
            new TunableNumber("ShotTable/Hood_2.0m", Constants.ShotParameters.SHOT_LOOKUP[2].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_2_5M =
            new TunableNumber("ShotTable/Hood_2.5m", Constants.ShotParameters.SHOT_LOOKUP[3].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_3_0M =
            new TunableNumber("ShotTable/Hood_3.0m", Constants.ShotParameters.SHOT_LOOKUP[4].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_3_5M =
            new TunableNumber("ShotTable/Hood_3.5m", Constants.ShotParameters.SHOT_LOOKUP[5].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_4_0M =
            new TunableNumber("ShotTable/Hood_4.0m", Constants.ShotParameters.SHOT_LOOKUP[6].hoodDegrees());
    public static final TunableNumber SHOT_HOOD_4_5M =
            new TunableNumber("ShotTable/Hood_4.5m", Constants.ShotParameters.SHOT_LOOKUP[7].hoodDegrees());

    public static final TunableNumber SHOT_RPM_1_0M =
            new TunableNumber("ShotTable/RPM_1.0m", Constants.ShotParameters.SHOT_LOOKUP[0].flywheelRpm());
    public static final TunableNumber SHOT_RPM_1_5M =
            new TunableNumber("ShotTable/RPM_1.5m", Constants.ShotParameters.SHOT_LOOKUP[1].flywheelRpm());
    public static final TunableNumber SHOT_RPM_2_0M =
            new TunableNumber("ShotTable/RPM_2.0m", Constants.ShotParameters.SHOT_LOOKUP[2].flywheelRpm());
    public static final TunableNumber SHOT_RPM_2_5M =
            new TunableNumber("ShotTable/RPM_2.5m", Constants.ShotParameters.SHOT_LOOKUP[3].flywheelRpm());
    public static final TunableNumber SHOT_RPM_3_0M =
            new TunableNumber("ShotTable/RPM_3.0m", Constants.ShotParameters.SHOT_LOOKUP[4].flywheelRpm());
    public static final TunableNumber SHOT_RPM_3_5M =
            new TunableNumber("ShotTable/RPM_3.5m", Constants.ShotParameters.SHOT_LOOKUP[5].flywheelRpm());
    public static final TunableNumber SHOT_RPM_4_0M =
            new TunableNumber("ShotTable/RPM_4.0m", Constants.ShotParameters.SHOT_LOOKUP[6].flywheelRpm());
    public static final TunableNumber SHOT_RPM_4_5M =
            new TunableNumber("ShotTable/RPM_4.5m", Constants.ShotParameters.SHOT_LOOKUP[7].flywheelRpm());

    private static final TunableNumber[] SHOT_HOOD_TUNABLES = {
        SHOT_HOOD_1_0M, SHOT_HOOD_1_5M, SHOT_HOOD_2_0M, SHOT_HOOD_2_5M,
        SHOT_HOOD_3_0M, SHOT_HOOD_3_5M, SHOT_HOOD_4_0M, SHOT_HOOD_4_5M
    };
    private static final TunableNumber[] SHOT_RPM_TUNABLES = {
        SHOT_RPM_1_0M, SHOT_RPM_1_5M, SHOT_RPM_2_0M, SHOT_RPM_2_5M,
        SHOT_RPM_3_0M, SHOT_RPM_3_5M, SHOT_RPM_4_0M, SHOT_RPM_4_5M
    };

    /** Snapshot of last-pushed values for change detection. */
    private static double[] lastHoodValues = null;
    private static double[] lastRpmValues = null;

    /**
     * Read current shot table tunables and rebuild the ShotModel tables if any value changed.
     * Call this once per cycle from RobotState or wherever the ShotModel lives.
     *
     * @param shotModel the ShotModel to rebuild
     */
    public static void updateShotTables(frc.robot.util.ShotModel shotModel) {
        double[] hoods = new double[SHOT_HOOD_TUNABLES.length];
        double[] rpms = new double[SHOT_RPM_TUNABLES.length];
        boolean changed = (lastHoodValues == null);

        for (int i = 0; i < SHOT_HOOD_TUNABLES.length; i++) {
            hoods[i] = SHOT_HOOD_TUNABLES[i].get();
            rpms[i] = SHOT_RPM_TUNABLES[i].get();
            if (!changed && (Math.abs(hoods[i] - lastHoodValues[i]) > 1e-9
                    || Math.abs(rpms[i] - lastRpmValues[i]) > 1e-9)) {
                changed = true;
            }
        }

        if (changed) {
            shotModel.rebuildTables(SHOT_DISTANCES, hoods, rpms);
            lastHoodValues = hoods;
            lastRpmValues = rpms;
        }
    }

    // ────────────────────────── GLOBAL TEST ENABLE ──────────────────────────
    /**
     * When true, subsystems read from "Test" TunableNumbers instead of supervisor commands.
     * This lets you manually exercise each mechanism from the dashboard without touching a
     * controller.
     */
    public static final TunableNumber TUNING_MODE_ENABLED =
            new TunableNumber("Global/TuningModeEnabled", 0.0);

    /** Convenience: is tuning mode active? */
    public static boolean isTuningMode() {
        return TUNING_MODE_ENABLED.get() > 0.5;
    }

    /**
     * Call once in robotInit() to force all keys to publish.
     * Static initializers handle this, but calling this method ensures class loading happens early.
     */
    public static void initialize() {
        SmartDashboard.putBoolean("Tuning/Initialized", true);
    }
}
