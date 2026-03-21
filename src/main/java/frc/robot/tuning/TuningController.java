package frc.robot.tuning;

import edu.wpi.first.wpilibj.GenericHID;
import org.littletonrobotics.junction.Logger;

/**
 * Controller-based gain tuning using the test controller (port 1).
 *
 * <p>Eliminates the need to type values into Elastic/SmartDashboard (which steals
 * focus from the Driver Station and can disable the robot when you press Enter).
 * All gain adjustments happen through physical controller buttons while the robot
 * stays enabled.
 *
 * <h3>Control Layout (when tuning mode is active):</h3>
 * <pre>
 * Back button:      Toggle tuning mode ON/OFF
 * D-pad Up/Down:    Cycle through subsystems (Flywheel → Turret → Hood → Intake → Spindexer)
 * D-pad Left/Right: Cycle through gains within selected subsystem
 * Right bumper:     Increase selected gain by one step
 * Left bumper:      Decrease selected gain by one step
 * Y button:         Increase step multiplier (0.1x → 1x → 10x)
 * A button:         Decrease step multiplier (10x → 1x → 0.1x)
 * X button:         Reset selected gain to its default value
 * Right stick Y:    Continuously adjust test setpoint (push up = increase)
 * Left stick Y:     Continuously fine-adjust selected gain (push up = increase)
 * Start button:     Print all current gain values to console for copy-back to constants
 * </pre>
 *
 * <p>All current state is logged to AdvantageScope under {@code Tuning/}.
 */
public class TuningController {
    // Xbox controller button IDs (standard mapping, never changes)
    private static final int BTN_A = 1;
    private static final int BTN_X = 3;
    private static final int BTN_Y = 4;
    private static final int BTN_LB = 5;
    private static final int BTN_RB = 6;
    private static final int BTN_BACK = 7;
    private static final int BTN_START = 8;

    // Xbox controller axis IDs
    private static final int AXIS_LEFT_Y = 1;
    private static final int AXIS_RIGHT_Y = 5;

    private static final double STICK_DEADBAND = 0.15;
    private static final double DT = 0.02; // 20ms loop period

    // ──── Subsystem definitions ────
    private static final String[] SUBSYSTEM_NAMES = {
        "Flywheel", "Turret", "Hood", "Intake", "Spindexer"
    };

    private static final TunableNumber[][] GAINS = {
        // Flywheel
        {TuningManager.FLYWHEEL_kP, TuningManager.FLYWHEEL_kD,
         TuningManager.FLYWHEEL_kS, TuningManager.FLYWHEEL_kV, TuningManager.FLYWHEEL_kA},
        // Turret
        {TuningManager.TURRET_kP, TuningManager.TURRET_kI, TuningManager.TURRET_kD,
         TuningManager.TURRET_kS, TuningManager.TURRET_kV, TuningManager.TURRET_kA},
        // Hood
        {TuningManager.HOOD_kP, TuningManager.HOOD_kD,
         TuningManager.HOOD_kS, TuningManager.HOOD_kV},
        // Intake
        {TuningManager.INTAKE_EXT_kP, TuningManager.INTAKE_EXT_kI, TuningManager.INTAKE_EXT_kD,
         TuningManager.INTAKE_EXT_kS, TuningManager.INTAKE_EXT_kV},
        // Spindexer
        {TuningManager.SPINDEXER_kP, TuningManager.SPINDEXER_kI, TuningManager.SPINDEXER_kD,
         TuningManager.SPINDEXER_kS, TuningManager.SPINDEXER_kV},
    };

    private static final String[][] GAIN_NAMES = {
        {"kP", "kD", "kS", "kV", "kA"},
        {"kP", "kI", "kD", "kS", "kV", "kA"},
        {"kP", "kD", "kS", "kV"},
        {"kP", "kI", "kD", "kS", "kV"},
        {"kP", "kI", "kD", "kS", "kV"},
    };

    private static final TunableNumber[] SETPOINTS = {
        TuningManager.FLYWHEEL_TEST_RPM,
        TuningManager.TURRET_TEST_ANGLE_DEG,
        TuningManager.HOOD_TEST_ANGLE_DEG,
        TuningManager.INTAKE_TEST_POSITION_METERS,
        TuningManager.SPINDEXER_TEST_VEL_RPS,
    };

    /** How fast the test setpoint moves per second at full stick deflection. */
    private static final double[] SETPOINT_RATES = {
        2000.0,  // Flywheel: RPM/sec
        90.0,    // Turret: deg/sec
        45.0,    // Hood: deg/sec
        0.25,    // Intake: m/sec
        5.0,     // Spindexer: RPS/sec
    };

    private static final double[] STEP_MULTIPLIERS = {0.1, 1.0, 10.0};
    private static final String[] STEP_LABELS = {"0.1x", "1x", "10x"};

    // ──── State ────
    private final GenericHID hid;
    private int subsystemIdx = 0;
    private int gainIdx = 0;
    private int stepIdx = 1; // start at 1x

    // Edge detection (previous frame button states)
    private int prevPOV = -1;
    private boolean prevBack, prevRB, prevLB, prevY, prevA, prevX, prevStart;

    public TuningController(int port) {
        this.hid = new GenericHID(port);
    }

    /** Call once per robot loop from {@code robotPeriodic()}. */
    public void update() {
        boolean active = TuningManager.isTuningMode();

        // Back button toggles tuning mode on/off
        boolean back = hid.getRawButton(BTN_BACK);
        if (back && !prevBack) {
            active = !active;
            TuningManager.TUNING_MODE_ENABLED.set(active ? 1.0 : 0.0);
        }
        prevBack = back;

        Logger.recordOutput("Tuning/Active", active);

        if (!active) {
            logState();
            return;
        }

        // ─── Read buttons ───
        int pov = hid.getPOV();
        boolean rb = hid.getRawButton(BTN_RB);
        boolean lb = hid.getRawButton(BTN_LB);
        boolean y = hid.getRawButton(BTN_Y);
        boolean a = hid.getRawButton(BTN_A);
        boolean x = hid.getRawButton(BTN_X);
        boolean start = hid.getRawButton(BTN_START);

        // ─── D-pad: cycle subsystem (up/down) and gain (left/right) ───
        if (pov != prevPOV) {
            switch (pov) {
                case 0 -> { // up
                    subsystemIdx = (subsystemIdx - 1 + SUBSYSTEM_NAMES.length) % SUBSYSTEM_NAMES.length;
                    gainIdx = 0;
                }
                case 180 -> { // down
                    subsystemIdx = (subsystemIdx + 1) % SUBSYSTEM_NAMES.length;
                    gainIdx = 0;
                }
                case 270 -> // left
                    gainIdx = (gainIdx - 1 + GAINS[subsystemIdx].length) % GAINS[subsystemIdx].length;
                case 90 -> // right
                    gainIdx = (gainIdx + 1) % GAINS[subsystemIdx].length;
                default -> {} // diagonal or released — ignore
            }
        }
        prevPOV = pov;

        // Clamp gain index if subsystem changed to one with fewer gains
        if (gainIdx >= GAINS[subsystemIdx].length) {
            gainIdx = 0;
        }

        TunableNumber selectedGain = GAINS[subsystemIdx][gainIdx];
        double currentValue = selectedGain.get();

        // Adaptive step: 5% of current magnitude, minimum 0.0001, scaled by multiplier
        double stepSize = Math.max(Math.abs(currentValue) * 0.05, 0.0001)
                * STEP_MULTIPLIERS[stepIdx];

        // ─── Bumpers: step gain up/down (edge-detected) ───
        if (rb && !prevRB) selectedGain.set(currentValue + stepSize);
        if (lb && !prevLB) selectedGain.set(currentValue - stepSize);
        prevRB = rb;
        prevLB = lb;

        // ─── Y / A: change step multiplier (edge-detected) ───
        if (y && !prevY) stepIdx = Math.min(stepIdx + 1, STEP_MULTIPLIERS.length - 1);
        if (a && !prevA) stepIdx = Math.max(stepIdx - 1, 0);
        prevY = y;
        prevA = a;

        // ─── X: reset selected gain to default ───
        if (x && !prevX) selectedGain.reset();
        prevX = x;

        // ─── Start: print all gains to console ───
        if (start && !prevStart) printAllGains();
        prevStart = start;

        // ─── Right stick Y: continuously adjust test setpoint ───
        double rightY = applyDeadband(-hid.getRawAxis(AXIS_RIGHT_Y)); // negate: up = positive
        if (Math.abs(rightY) > 0) {
            TunableNumber setpoint = SETPOINTS[subsystemIdx];
            double current = setpoint.get();
            if (Double.isNaN(current)) current = 0.0; // initialize from NaN sentinel
            setpoint.set(current + rightY * SETPOINT_RATES[subsystemIdx] * DT);
        }

        // ─── Left stick Y: continuously fine-adjust selected gain ───
        double leftY = applyDeadband(-hid.getRawAxis(AXIS_LEFT_Y));
        if (Math.abs(leftY) > 0) {
            // Scale: at full deflection, adjusts by stepSize * 10 per second
            selectedGain.set(currentValue + leftY * stepSize * 10.0 * DT);
        }

        logState();
    }

    private void logState() {
        if (subsystemIdx < SUBSYSTEM_NAMES.length && gainIdx < GAIN_NAMES[subsystemIdx].length) {
            Logger.recordOutput("Tuning/Subsystem", SUBSYSTEM_NAMES[subsystemIdx]);
            Logger.recordOutput("Tuning/Gain", GAIN_NAMES[subsystemIdx][gainIdx]);
            Logger.recordOutput("Tuning/GainValue", GAINS[subsystemIdx][gainIdx].get());
            Logger.recordOutput("Tuning/StepMultiplier", STEP_LABELS[stepIdx]);

            double sp = SETPOINTS[subsystemIdx].get();
            Logger.recordOutput("Tuning/TestSetpoint", Double.isNaN(sp) ? 0.0 : sp);
        }
    }

    /**
     * Print all current gain values to the console in a format suitable for copying
     * back into Constants.java / ShooterConstants.java.
     */
    private void printAllGains() {
        StringBuilder sb = new StringBuilder();
        sb.append("\n========== CURRENT TUNED GAIN VALUES ==========\n");
        for (int i = 0; i < SUBSYSTEM_NAMES.length; i++) {
            sb.append("// ── ").append(SUBSYSTEM_NAMES[i]).append(" ──\n");
            for (int j = 0; j < GAINS[i].length; j++) {
                sb.append(String.format("//   %s = %.8f%n", GAIN_NAMES[i][j], GAINS[i][j].get()));
            }
            double sp = SETPOINTS[i].get();
            sb.append(String.format("//   Setpoint = %s%n",
                    Double.isNaN(sp) ? "NaN (not set)" : String.format("%.4f", sp)));
        }
        sb.append("================================================\n");
        System.out.println(sb);
    }

    private static double applyDeadband(double value) {
        if (Math.abs(value) < STICK_DEADBAND) return 0.0;
        return (value - Math.signum(value) * STICK_DEADBAND) / (1.0 - STICK_DEADBAND);
    }
}
