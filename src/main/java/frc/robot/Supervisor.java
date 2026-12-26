package frc.robot;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.tuning.TuningManager;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import org.littletonrobotics.junction.Logger;

public class Supervisor extends SubsystemBase {
    public enum Mode { IDLE, INTAKING, SHOOTING, EJECTING, UNJAMMING, POST_SHOOT, STOWED, DONOTHING }

    private final Swerve drive;
    private final Intake intake;
    private final Spindexer spindexer;
    private final Turret turret;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;
    private final RobotState robotState;

    private final BooleanSupplier shootSupplier;
    private final BooleanSupplier intakeSupplier;
    private final BooleanSupplier ejectSupplier;
    private final BooleanSupplier unjamSupplier;
    private final BooleanSupplier stowToggleSupplier;
    private final BooleanSupplier shuttleOverrideSupplier;

    private boolean stowToggleLatched = false;
    private boolean shuttleLatched = false;
    private boolean stowed = false;
    private Mode currentMode = Mode.DONOTHING;
    private boolean manualOverride = false;
    private boolean shootingFeedStarted = false;
    private double shootingFeedStartTimeSec = Double.NaN;

    public Supervisor(
            Swerve drive,
            Intake intake,
            Spindexer spindexer,
            Turret turret,
            VariableHood hood,
            Flywheel flywheel,
            LEDs leds,
            RobotState robotState,
            BooleanSupplier shootSupplier,
            BooleanSupplier intakeSupplier,
            BooleanSupplier ejectSupplier,
            BooleanSupplier unjamSupplier,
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
        this.shootSupplier = shootSupplier;
        this.intakeSupplier = intakeSupplier;
        this.ejectSupplier = ejectSupplier;
        this.unjamSupplier = unjamSupplier;
        this.stowToggleSupplier = stowToggleSupplier;
        this.shuttleOverrideSupplier = shuttleOverrideSupplier;
    }

    @Override
    public void periodic() {
        if (TestModeUtil.isRealTest()) {
            stopAllForTest();
            return;
        }

        if (DriverStation.isDisabled()) {
            currentMode = Mode.DONOTHING;
            robotState.setSupervisorMode(currentMode);
            resetShootingFeedLatch();
            Logger.recordOutput("Supervisor/Mode", "DISABLED");
            return;
        }

        // During autonomous, path/auto commands own the mechanisms directly.
        // Bypass Supervisor outputs so it does not fight auto sequences.
        if (DriverStation.isAutonomousEnabled()) {
            currentMode = Mode.DONOTHING;
            robotState.setSupervisorMode(currentMode);
            resetShootingFeedLatch();
            Logger.recordOutput("Supervisor/Mode", "AUTO_BYPASS");
            return;
        }

        // When tuning mode is active, subsystems are driven directly from the
        // dashboard / TuningController. The Supervisor must not send competing commands.
        if (TuningManager.isTuningMode()) {
            currentMode = Mode.DONOTHING;
            robotState.setSupervisorMode(currentMode);
            // Provide ShotModel's calculated hood angle for delta logging in VariableHood
            hood.setShotModelHoodDeg(robotState.getHoodAngleDeg());
            // When UseShotModel is active, feed the ShotModel RPM to the flywheel
            // so it spins at the physics-calculated speed while the operator sweeps hood angle.
            if (TuningManager.FLYWHEEL_USE_SHOT_MODEL.get() > 0.5) {
                flywheel.speedRequest(robotState.getShooterRPM());
            }
            Logger.recordOutput("Supervisor/Mode", "TUNING");
            return;
        }

        updateMode();
        robotState.setSupervisorMode(currentMode);
        if (currentMode != Mode.SHOOTING) {
            resetShootingFeedLatch();
        }

        switch (currentMode) {
            case INTAKING -> handleIntaking();
            case SHOOTING -> handleShooting();
            case EJECTING -> handleEjecting();
            case UNJAMMING -> handleUnjamming();
            case POST_SHOOT -> handlePostShoot();
            case STOWED -> handleStowed();
            case IDLE -> handleIdle();
            case DONOTHING -> handleDoingNothing();
        }

        robotState.setFlywheelReady(currentMode == Mode.SHOOTING && readyToShoot());
        updateLEDs();
        Logger.recordOutput("Supervisor/Mode", currentMode.name());
    }

    private void updateMode() {
        if (manualOverride) {
            return;
        }

        boolean shooting = shootSupplier.getAsBoolean();
        boolean intaking = intakeSupplier.getAsBoolean();
        boolean ejecting = ejectSupplier.getAsBoolean();

        // Shuttle override toggle (rising-edge only)
        boolean shuttlePressed = shuttleOverrideSupplier.getAsBoolean();
        if (shuttlePressed && !shuttleLatched) {
            robotState.cycleShuttleOverride();
        }
        shuttleLatched = shuttlePressed;

        // Priority: unjam > eject > stow > shoot > intake > post-shoot transition > idle
        if (unjamSupplier.getAsBoolean()) {
            currentMode = Mode.UNJAMMING;
            return;
        }

        if (ejecting) {
            currentMode = Mode.EJECTING;
            return;
        }

        // Stow toggle (rising-edge only)
        boolean stowButton = stowToggleSupplier.getAsBoolean();
        if (stowButton && !stowToggleLatched) {
            stowed = !stowed;
        }
        stowToggleLatched = stowButton;

        if (stowed) {
            currentMode = Mode.STOWED;
            return;
        }

        // Shooting takes priority over intaking. When both are held, the robot shoots
        // while intake behavior is handled by handleShooting().
        if (shooting) {
            currentMode = Mode.SHOOTING;
            return;
        }

        // Transition from SHOOTING to POST_SHOOT when shoot button is released
        if (currentMode == Mode.SHOOTING) {
            currentMode = Mode.POST_SHOOT;
            return;
        }

        if (intaking) {
            currentMode = Mode.INTAKING;
            return;
        }

        // Stay in POST_SHOOT until hood is zeroed (handled in handlePostShoot)
        if (currentMode == Mode.POST_SHOOT) {
            return;
        }

        currentMode = Mode.IDLE;
    }

    private void handleIdle() {
        intake.extendFull();
        intake.stopRoller();
        spindexer.stopSpindexer();
        hood.goToStowed();
        flywheel.stop();
    }

    private void handleDoingNothing() {
        //Hi other programmers, don't touch this. It literally is just doing nothing.
    }

    private void handleIntaking() {
        intake.extendFull();
        // Intake must not run rollers in the trench zone — intake stays deployed but passive.
        if (robotState.isNearTrench()) {
            intake.stopRoller();
        } else {
            intake.intakeFuel();
        }
        spindexer.stopSpindexer();
        hood.goToStowed();
        flywheel.stop();
    }

    private void handleShooting() {
        // If shuttle mode is active but both targets are blocked by the hub, don't shoot.
        if (robotState.isShuttleBlocked()) {
            flywheel.stop();
            hood.goToStowed();
            spindexer.stopSpindexer();
            intake.stow();
            resetShootingFeedLatch();
            Logger.recordOutput("Supervisor/ReadyToShoot", false);
            Logger.recordOutput("Supervisor/ShootingFeedStarted", false);
            Logger.recordOutput("Supervisor/ShootingStowAgitateActive", false);
            return;
        }

        flywheel.shoot();
        flywheel.speedRequest(robotState.getShooterRPM());

        // Driver requesting a shot overrides the trench hood restriction.
        hood.setAngleDegrees(robotState.getHoodAngleDeg());

        // Gate feeding until flywheel is up to speed.
        boolean ready = readyToShoot();
        if (ready) {
            spindexer.runSpindexer();
            if (!shootingFeedStarted) {
                shootingFeedStarted = true;
                shootingFeedStartTimeSec = Timer.getFPGATimestamp();
            }
        } else {
            spindexer.stopSpindexer();
        }
        Logger.recordOutput("Supervisor/ReadyToShoot", ready);
        Logger.recordOutput("Supervisor/ShootingFeedStarted", shootingFeedStarted);

        // Intake must always respect trench zone — no agitation in trench, but stay deployed.
        if (robotState.isNearTrench()) {
            intake.extendFull();
            intake.stopRoller();
            Logger.recordOutput("Supervisor/ShootingStowAgitateActive", false);
        } else {
            boolean stowAgitateActive = shootingFeedStarted
                    && !Double.isNaN(shootingFeedStartTimeSec)
                    && (Timer.getFPGATimestamp() - shootingFeedStartTimeSec)
                            >= Constants.Intake.STOW_AGITATE_START_DELAY_SEC;
            if (stowAgitateActive) {
                intake.agitateWhileStowing();
            } else {
                intake.extendFull();
                intake.stopRoller();
            }
            Logger.recordOutput("Supervisor/ShootingStowAgitateActive", stowAgitateActive);
        }
    }

    private void handleEjecting() {
        flywheel.stop();
        hood.goToStowed();
        intake.extendFull();
        intake.outtakeFuel();
        spindexer.runSpindexerReverse();
    }

    private void handleUnjamming() {
        flywheel.stop();
        hood.goToStowed();
        intake.stopRoller();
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
        // LED state is primarily managed by the UpdateLEDState default command on the LEDs
        // subsystem, which reads from RobotState. The Supervisor only needs to push its
        // mode into RobotState (done in periodic() via setSupervisorMode), and the default
        // command handles the rest including zone awareness and DS connection detection.
        //
        // This method is kept as a no-op fallback. If the UpdateLEDState command is not
        // scheduled (e.g., during test mode), the Supervisor's stopAllForTest() handles LEDs.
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
        resetShootingFeedLatch();
    }

    private void resetShootingFeedLatch() {
        shootingFeedStarted = false;
        shootingFeedStartTimeSec = Double.NaN;
    }
}
