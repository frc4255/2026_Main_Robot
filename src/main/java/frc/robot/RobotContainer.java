package frc.robot;

import java.util.function.DoubleSupplier;
import org.photonvision.PhotonCamera;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Swerve.Swerve;
import frc.robot.autos.*;
import frc.robot.commands.*;
import frc.robot.commands.Shooter.AutoAimTurret;
import frc.robot.commands.Background.UpdateLEDState;
import frc.robot.commands.Supervisor.ClearSupervisorOverride;
import frc.robot.commands.Supervisor.SetSupervisorMode;
import frc.robot.commands.Supervisor.ToggleStowedMode;
import frc.robot.commands.Intake.*;
import frc.robot.commands.Spindexer.RequestSpindexerVelocity;
import frc.robot.commands.Spindexer.RunSpindexerForward;
import frc.robot.sim.SimConstants;
import frc.robot.tuning.TuningController;
import frc.robot.tuning.TuningManager;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.Vision.Camera;
import frc.robot.subsystems.Vision.VisionSubsystem;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.RobotState;
import frc.robot.Supervisor;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    /* Controllers */
    private final CommandXboxController driver = new CommandXboxController(0);

     /* When viewed from behind the bot */ //OFFSETS NEED TO BE REDONE I HAVE NO CLUE WHAT BOT THESE ARE FROM
    private final Camera leftFrontCam = new Camera(new PhotonCamera("Left_Forward"), 
        new Transform3d(new Translation3d(0.206, 0.265, 0.208), //TODO re-do offsets
        new Rotation3d(0, -1.08, 0.524)));
        
    private final Camera rightFrontCam = new Camera(new PhotonCamera("Right_Forward"), 
        new Transform3d(new Translation3d(0.206, -0.265, 0.208), //TODO re-do offsets
        new Rotation3d(0, -1.08, -0.524)));

    private final Camera rightRearCam = new Camera(new PhotonCamera("Right_Rear"), 
        new Transform3d(new Translation3d(-0.374, -0.262, 0.195), //TODO re-do offsets
        new Rotation3d(0, 0, -3.88)));
        
    private final Camera leftRearCam = new Camera(new PhotonCamera("Left_Rear"), 
        new Transform3d(new Translation3d(-0.374, 0.262, 0.195), //TODO re-do offsets
        new Rotation3d(0, 0, 3.88)));

    //private final Camera LLCam = new Camera(new PhotonCamera("LLCam"), new Transform3d(new Translation3d(0.135, 0, 0.204), new Rotation3d(0, -1.04, 0)));*/

    /* Driver Buttons */
    private final Trigger zeroGyro = driver.start();
    private final Trigger robotCentric = driver.back();
    private final Trigger rightBumper = driver.rightBumper();
    private final Trigger leftBumper = driver.leftBumper();
    private final Trigger buttonB = driver.b();
    private final Trigger buttonA = driver.a();
    private final Trigger buttonX = driver.x();
    private final Trigger buttonY = driver.y();
    private final Trigger povUp = driver.povUp();
    private final Trigger povDown = driver.povDown();
    private final Trigger povLeft = driver.povLeft();
    private final Trigger povRight = driver.povRight();
    private final Trigger rightTriggerPressed =
            new Trigger(() -> getRightTriggerAxis() >= Constants.DRIVER_TRIGGER_THRESHOLD);
    private final Trigger leftTriggerPressed =
            new Trigger(() -> getLeftTriggerAxis() >= Constants.DRIVER_TRIGGER_THRESHOLD);

    /* Subsystems */
    private final RobotState robotState = new RobotState();
    private final VisionSubsystem s_VisionSubystem = new VisionSubsystem(
            new Camera[]{rightFrontCam, leftFrontCam, rightRearCam, leftRearCam});

    private final Swerve s_Swerve = new Swerve(s_VisionSubystem);
    private final Flywheel s_Flywheel = new Flywheel();
    private final VariableHood s_VariableHood = new VariableHood();
    private final Turret s_Turret = new Turret(s_Swerve::getPose);
    private final Intake s_Intake = new Intake();
    private final Spindexer s_Spindexer = new Spindexer();
    private final LEDs s_LEDs = new LEDs();
    /* Test Controller */
    private final CommandXboxController testController = new CommandXboxController(1);

    /* Tuning Controller — reads from same port as testController but uses raw HID,
     * so gain adjustments happen via physical buttons instead of typing in Elastic. */
    private final TuningController tuningController = new TuningController(1);

    /* Auto Chooser */
    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    private final Supervisor supervisor = new Supervisor(
            s_Swerve,
            s_Intake,
            s_Spindexer,
            s_Turret,
            s_VariableHood,
            s_Flywheel,
            s_LEDs,
            robotState,
            rightBumper::getAsBoolean,          // shoot (right bumper held)
            this::getLeftTriggerAxis,            // intake (left trigger axis)
            buttonX::getAsBoolean,              // eject (X button)
            buttonB::getAsBoolean,              // stow toggle (B button)
            buttonA::getAsBoolean);             // shuttle override (A button)


    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        s_Swerve.setDefaultCommand(
            new TeleopSwerve(
                s_Swerve, 
                () -> getLeftY(),
                () -> getLeftX(), 
                () -> -getRightX(), 
                () -> robotCentric.getAsBoolean()
            )
        );
        s_Swerve.bindRobotState(robotState);
        s_Turret.setDefaultCommand(new AutoAimTurret(s_Turret, robotState, s_Swerve::getGyroYaw));
        s_LEDs.setDefaultCommand(new UpdateLEDState(s_LEDs, robotState));

        // Configure the button bindings
        configureButtonBindings();

        // Auto chooser
        autoChooser.setDefaultOption("Shoot Preload + Taxi",
                new frc.robot.autos.ShootPreloadAndTaxi(s_Swerve, supervisor, s_Flywheel, s_Spindexer));
        autoChooser.addOption("Example S-Curve", new exampleAuto(s_Swerve));
        autoChooser.addOption("Do Nothing", new InstantCommand());
        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
     * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        /* Driver Controller — Competition Layout
         * Right bumper (hold): shoot (handled by Supervisor via shootSupplier)
         * Left trigger (hold): intake (handled by Supervisor via leftTriggerSupplier)
         * X button: eject (handled by Supervisor via ejectSupplier)
         * B button: toggle stow/retract (handled by Supervisor via stowToggleSupplier)
         * A button: cycle shuttle override (handled by Supervisor via shuttleOverrideSupplier)
         * Start: zero gyro
         *
         * Note: right bumper, left trigger, X, B, and A are all read by the Supervisor
         * directly via suppliers — no command bindings needed for those.
         */
        zeroGyro.onTrue(new InstantCommand(() -> s_Swerve.zeroHeading()));

        // Test controller bindings (port 1) for manual overrides and debugging
        configureTestBindings();
    }

    /** Test controller (port 1) for manual overrides and direct subsystem control.
     *  All bindings are gated behind !TuningMode so they don't conflict with the
     *  TuningController which uses the same buttons for gain adjustment. */
    private void configureTestBindings() {
        // Gate: these bindings only fire when NOT in tuning mode.
        // In tuning mode, the same buttons (bumpers, d-pad, Y/A/X) are used by
        // TuningController for gain selection and adjustment.
        Trigger notTuning = new Trigger(() -> !TuningManager.isTuningMode());

        // POV: manual supervisor mode overrides
        testController.povRight().and(notTuning).onTrue(new SetSupervisorMode(supervisor, Supervisor.Mode.POST_SHOOT));
        testController.povLeft().and(notTuning).onTrue(new SetSupervisorMode(supervisor, Supervisor.Mode.EJECTING));
        testController.povDown().and(notTuning).onTrue(new ToggleStowedMode(supervisor));
        testController.povUp().and(notTuning).onTrue(new ClearSupervisorOverride(supervisor));

        // Direct spindexer control on test controller triggers
        testController.rightTrigger(Constants.DRIVER_TRIGGER_THRESHOLD).and(notTuning).whileTrue(
                new ParallelCommandGroup(
                    new RequestSpindexerVelocity(
                        s_Spindexer,
                        Math.abs(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC)),
                    new InstantCommand(() -> s_Spindexer.runRoller())));
        testController.leftTrigger(Constants.DRIVER_TRIGGER_THRESHOLD).and(notTuning).whileTrue(
                new ParallelCommandGroup(
                    new RequestSpindexerVelocity(
                        s_Spindexer,
                        -Math.abs(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC)),
                    new InstantCommand(() -> s_Spindexer.stopRoller())));

        // Manual intake control
        testController.y().and(notTuning).onTrue(new InstantCommand(() -> s_Intake.intakeFuel()));
        testController.x().and(notTuning).onTrue(new InstantCommand(() -> s_Intake.stopRoller()));
        testController.leftBumper().and(notTuning).onTrue(new RetractIntake(s_Intake));
        testController.rightBumper().and(notTuning).onTrue(new ExtendIntakeFull(s_Intake));

        // Shuttle override cycle
        testController.a().and(notTuning).onTrue(new InstantCommand(robotState::cycleShuttleOverride));
    }

    private double getRealAxis(int axis, DoubleSupplier mappedAxis) {
        double mappedValue = mappedAxis.getAsDouble();
        double rawValue = driver.getHID().getRawAxis(axis);
        return Math.abs(mappedValue) > 1e-3 ? mappedValue : rawValue;
    }

    private double getAxis(int simAxis, DoubleSupplier realAxis) {
        return RobotBase.isSimulation()
                ? driver.getHID().getRawAxis(simAxis)
                : getRealAxis(simAxis, realAxis);
    }

    private double getLeftX() {
        return getAxis(SimConstants.DriverControls.LEFT_X_AXIS, driver::getLeftX);
    }

    private double getLeftY() {
        return getAxis(SimConstants.DriverControls.LEFT_Y_AXIS, driver::getLeftY);
    }

    private double getRightX() {
        return getAxis(SimConstants.DriverControls.RIGHT_X_AXIS, driver::getRightX);
    }

    private double getLeftTriggerAxis() {
        return getAxis(SimConstants.DriverControls.LEFT_TRIGGER_AXIS, driver::getLeftTriggerAxis);
    }

    private double getRightTriggerAxis() {
        return getAxis(SimConstants.DriverControls.RIGHT_TRIGGER_AXIS, driver::getRightTriggerAxis);
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }

    public RobotState getRobotState() {
        return robotState;
    }

    public Swerve getSwerve() {
        return s_Swerve;
    }

    public VisionSubsystem getVisionSubsystem() {
        return s_VisionSubystem;
    }

    public Flywheel getFlywheel() {
        return s_Flywheel;
    }

    public VariableHood getVariableHood() {
        return s_VariableHood;
    }

    public Turret getTurret() {
        return s_Turret;
    }

    public Intake getIntake() {
        return s_Intake;
    }

    public Spindexer getSpindexer() {
        return s_Spindexer;
    }

    public CommandXboxController getDriverController() {
        return driver;
    }

    /** Called from Robot.robotPeriodic() — reads test controller for gain adjustments. */
    public void updateTuning() {
        tuningController.update();
    }
}
