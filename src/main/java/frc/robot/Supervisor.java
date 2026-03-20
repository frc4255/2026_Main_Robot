package frc.robot;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Pivot.Pivot;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import org.littletonrobotics.junction.Logger;

public class Supervisor extends SubsystemBase {
    public enum Mode { IDLE, INTAKING, SHOOTING, EJECTING, POST_SHOOT, STOWED, DONOTHING }

    private final Swerve drive;
    private final Intake intake;
    private final Spindexer spindexer;
    private final Pivot turret;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;
    private final RobotState robotState;

    private final DoubleSupplier rightTriggerSupplier;
    private final DoubleSupplier leftTriggerSupplier;
    private final BooleanSupplier ejectSupplier;
    private final BooleanSupplier stowToggleSupplier;
    private final BooleanSupplier shuttleOverrideSupplier;

    private boolean stowToggleLatched = false;
    private boolean shuttleLatched = false;
    private boolean stowed = false;
    private Mode currentMode = Mode.DONOTHING;
    private boolean manualOverride = false;

    public Supervisor(
            Swerve drive,
            Intake intake,
            Spindexer spindexer,
            Pivot turret,
            VariableHood hood,
            Flywheel flywheel,
            LEDs leds,
            RobotState robotState,
            DoubleSupplier rightTriggerSupplier,
            DoubleSupplier leftTriggerSupplier,
            BooleanSupplier ejectSupplier,
            BooleanSupplier stowToggleSupplier,
            BooleanSupplier shuttleOverrideSupplier) {
        this.drive = drive;
        this.intake = intake;
        this.spindexer = spindexer;
        this.turret = turret;
        this.hood = hood;
        this.flywheel = flywheel;
        this.leds = leds;
        this.robotState = robotState;
        this.rightTriggerSupplier = rightTriggerSupplier;
        this.leftTriggerSupplier = leftTriggerSupplier;
        this.ejectSupplier = ejectSupplier;
        this.stowToggleSupplier = stowToggleSupplier;
        this.shuttleOverrideSupplier = shuttleOverrideSupplier;
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            stopAllForTest();
            return;
        }

        updateMode();
        robotState.setSupervisorMode(currentMode);

        switch (currentMode) {
            case INTAKING -> handleIntaking();
            case SHOOTING -> handleShooting();
            case EJECTING -> handleEjecting();
            case POST_SHOOT -> handlePostShoot();
            case STOWED -> handleStowed();
            case IDLE -> handleIdle();
            case DONOTHING -> handleDoingNothing();
        }

        updateLEDs();
        Logger.recordOutput("Supervisor/Mode", currentMode.name());
    }

    private void updateMode() {
        if (manualOverride) {
            return;
        }
        // Trigger-driven supervisor transitions are disabled for now so left/right triggers
        // only drive the direct RequestSpindexerVelocity bindings in RobotContainer.
        // double rightTrigger = rightTriggerSupplier.getAsDouble();
        // double leftTrigger = leftTriggerSupplier.getAsDouble();
        boolean ejecting = ejectSupplier.getAsBoolean();

        boolean shuttlePressed = shuttleOverrideSupplier.getAsBoolean();
        if (shuttlePressed && !shuttleLatched) {
            robotState.cycleShuttleOverride();
        }
        shuttleLatched = shuttlePressed;

        if (ejecting) {
            currentMode = Mode.EJECTING;
            return;
        }

        boolean stowButton = stowToggleSupplier.getAsBoolean();
        if (stowButton && !stowToggleLatched) {
            stowed = !stowed;
        }
        stowToggleLatched = stowButton;

        if (stowed) {
            currentMode = Mode.STOWED;
            return;
        }

        // if (currentMode == Mode.SHOOTING && leftTrigger < Constants.DRIVER_TRIGGER_THRESHOLD) {
        //     currentMode = Mode.POST_SHOOT;
        //     return;
        // }

        // if (leftTrigger >= Constants.DRIVER_TRIGGER_THRESHOLD) {
        //     currentMode = Mode.SHOOTING;
        //     return;
        // }

        // if (rightTrigger >= Constants.DRIVER_TRIGGER_THRESHOLD) {
        //     currentMode = Mode.INTAKING;
        //     return;
        // }

        if (currentMode == Mode.POST_SHOOT) {
            // handled in handler until complete
            return;
        }

        currentMode = Mode.DONOTHING;
    }

    private static final double FLYWHEEL_IDLE_RPM = 4000.0;

    private void handleIdle() {
        intake.extendFull();
        intake.stopRoller();
        spindexer.stopSpindexer();
        hood.goToStowed();

        if (robotState.isInScoringRange()) {
            flywheel.start();
            flywheel.speedRequest(FLYWHEEL_IDLE_RPM);
        } else {
            flywheel.stop();
        }
    }

    private void handleDoingNothing() {
        //Hi other programmers, don't touch this. It literally is just doing nothing.
    }

    private void handleIntaking() {
        intake.extendFull();
        intake.intakeFuel();
        spindexer.runSpindexer();
        hood.goToStowed();

        flywheel.start();
        flywheel.speedRequest(FLYWHEEL_IDLE_RPM);
    }

    private void handleShooting() {
        flywheel.shoot();
        flywheel.speedRequest(robotState.getShooterRPM());
        hood.setAngleDegrees(robotState.getHoodAngleDeg());
        spindexer.runSpindexer();
        intake.agitate();
    }

    private void handleEjecting() {
        flywheel.stop();
        hood.goToStowed();
        intake.extendFull();
        intake.outtakeFuel();
        spindexer.runSpindexerReverse();
    }

    private void handlePostShoot() {
        flywheel.coastDown();
        hood.zeroAndStow();
        intake.extendFull();
        spindexer.goToIndexedPosition();
        if (hood.isZeroed()) {
            currentMode = Mode.IDLE;
        }
    }

    public void setMode(Mode mode) {
        currentMode = mode;
        stowed = mode == Mode.STOWED;
        manualOverride = true;
    }

    public Mode getMode() {
        return currentMode;
    }

    /** Clear manual override so trigger-based updates resume. */
    public void clearOverride() {
        manualOverride = false;
    }

    /** Manual overrides are sticky until cleared. */
    public boolean isManualOverride() {
        return manualOverride;
    }

    private void handleStowed() {
        intake.stow();
        spindexer.goToIndexedPosition();
        hood.goToStowed();
        flywheel.stop();
    }

    private boolean readyToShoot() {
        return flywheel.isReady();
    }

    private void updateLEDs() {
        LEDState state = LEDState.IDLE;
        if (!edu.wpi.first.wpilibj.RobotState.isEnabled()) {
            state = LEDState.DISABLED;
        } else if (currentMode == Mode.EJECTING) {
            state = LEDState.EJECTING;
        } else if (currentMode == Mode.SHOOTING) {
            state = readyToShoot() ? LEDState.READY_TO_SHOOT : LEDState.SPINNING_UP;
        } else if (currentMode == Mode.INTAKING) {
            state = LEDState.INTAKING;
        } else if (currentMode == Mode.STOWED) {
            state = LEDState.STOWED;
        }

        if (robotState.getShuttleOverride() == RobotState.ShuttleOverride.FORCE_SHUTTLE) {
            state = LEDState.SHUTTLE_MODE;
        }

        leds.setState(state);
    }

    private void stopAllForTest() {
        intake.stopExtension();
        intake.stopRoller();
        spindexer.stopSpindexer();
        hood.stop();
        flywheel.stop();
        turret.stop();
        leds.setState(LEDState.DISABLED);
        robotState.setSupervisorMode(Mode.DONOTHING);
        currentMode = Mode.DONOTHING;
        manualOverride = false;
        stowed = false;
        stowToggleLatched = false;
        shuttleLatched = false;
    }
}
