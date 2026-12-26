package frc.robot;

import java.util.function.DoubleSupplier;
import org.photonvision.PhotonCamera;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Swerve.Swerve;
import frc.robot.autos.*;
import frc.robot.commands.*;
import frc.robot.commands.Shooter.AutoAimTurret;
import frc.robot.commands.Background.UpdateLEDState;
import frc.robot.commands.Safety.MonitorBrownout;
import frc.robot.commands.Safety.CheckMotorFaults;
import frc.robot.commands.Supervisor.ClearSupervisorOverride;
import frc.robot.commands.Supervisor.SetSupervisorMode;
import frc.robot.commands.Supervisor.ToggleStowedMode;
import frc.robot.commands.Intake.*;
import frc.robot.commands.Spindexer.RequestSpindexerVelocity;
import frc.robot.sim.SimConstants;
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
    private final Camera rearLeftCam = new Camera(new PhotonCamera("Rear_Left"), 
        new Transform3d(new Translation3d(
            Units.inchesToMeters(-11.037971), 
            Units.inchesToMeters(10.537971), 
            Units.inchesToMeters(9.029223)),
        new Rotation3d(
            Units.degreesToRadians(0), 
            Units.degreesToRadians(-28.125), 
            Units.degreesToRadians(135))));
        
    private final Camera rearRightCam = new Camera(new PhotonCamera("Rear_Right"), 
        new Transform3d(new Translation3d(
            Units.inchesToMeters(-11.037971), 
            Units.inchesToMeters(-10.537971), 
            Units.inchesToMeters(9.029223)), 

        new Rotation3d(
            Units.degreesToRadians(0), 
            Units.degreesToRadians(-28.125), 
            Units.degreesToRadians(-135))));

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

    /* Subsystems */
    private final RobotState robotState = new RobotState();
    private final VisionSubsystem s_VisionSubystem = new VisionSubsystem(
            new Camera[]{rearRightCam, rearLeftCam});


    private final Swerve s_Swerve = new Swerve(s_VisionSubystem);
    private final Flywheel s_Flywheel = new Flywheel();
    private final VariableHood s_VariableHood = new VariableHood();
    private final Turret s_Turret = new Turret(s_Swerve::getPose);
    private final Intake s_Intake = new Intake();
    private final Spindexer s_Spindexer = new Spindexer();
    private final LEDs s_LEDs = new LEDs();
    /* Test Controller */
    private final CommandXboxController testController = new CommandXboxController(1);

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
            leftBumper::getAsBoolean,           // intake (left bumper held)
            buttonX::getAsBoolean,              // eject (X button)
            buttonY::getAsBoolean,              // unjam (Y button held)
            buttonB::getAsBoolean,              // stow toggle (B button)
            buttonA::getAsBoolean);             // shuttle override (A button)


    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() {
        s_Swerve.setDefaultCommand(
            new TeleopSwerve(
                s_Swerve, 
                () -> -getLeftY(),
                () -> -getLeftX(),
                () -> -getRightX(), 
                () -> robotCentric.getAsBoolean()
            )
        );
        s_Swerve.bindRobotState(robotState);
        s_Turret.setDefaultCommand(new AutoAimTurret(s_Turret, robotState, s_Swerve::getHeading,
                rightBumper::getAsBoolean));
        s_LEDs.setDefaultCommand(new UpdateLEDState(s_LEDs, robotState));

        // Safety monitors — run continuously alongside the LED default command via RobotState flags.
        // TODO: replace () -> false with real fault suppliers from each subsystem once exposed.
        new MonitorBrownout(s_Flywheel, s_Spindexer, robotState).schedule();
        new CheckMotorFaults(robotState, () -> false).schedule();

        // Configure the button bindings
        configureButtonBindings();

        // Auto chooser
        autoChooser.addOption("Example S-Curve", new exampleAuto(s_Swerve));
        autoChooser.addOption("Do Nothing", new InstantCommand());
        autoChooser.addOption("Path1 Blue", new Path1(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path2 Blue", new Path2(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path3 Blue", new Path3(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path4 Blue", new Path4(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path5 Blue", new Path5(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path6 Blue", new Path6(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path7 Blue", new Path7(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path1 Red", new Path1Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path2 Red", new Path2Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path3 Red", new Path3Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path4 Red", new Path4Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path5 Red", new Path5Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path6 Red", new Path6Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path7 Red", new Path7Red(s_Swerve, s_Flywheel, s_VariableHood, s_Spindexer, s_Intake, robotState));
        autoChooser.addOption("Path8 Blue", new Path8(s_Swerve));
        autoChooser.addOption("Path8 Red", new Path8Red(s_Swerve));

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
         * Left bumper (hold): intake (handled by Supervisor via intakeSupplier)
         * X button: eject (handled by Supervisor via ejectSupplier)
         * B button: toggle stow/retract (handled by Supervisor via stowToggleSupplier)
         * A button: cycle shuttle override (handled by Supervisor via shuttleOverrideSupplier)
         * Start: zero gyro
         *
         * Note: right bumper, left bumper, X, B, and A are all read by the Supervisor
         * directly via suppliers — no command bindings needed for those.
         */
        zeroGyro.onTrue(new InstantCommand(() -> s_Swerve.zeroHeading()));

        // Manual intake extension control on driver triggers.
        // Right trigger extends, left trigger retracts, both held blend to net command.
        Trigger driverManualIntakeExtensionTrigger = new Trigger(
                () -> Math.abs(getRightTriggerAxis() - getLeftTriggerAxis())
                        >= Constants.DRIVER_TRIGGER_THRESHOLD);
        driverManualIntakeExtensionTrigger.onTrue(
                new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING)));
        driverManualIntakeExtensionTrigger.whileTrue(
                new RunCommand(
                        () -> {
                            double triggerDemand = MathUtil.applyDeadband(
                                    getRightTriggerAxis() - getLeftTriggerAxis(),
                                    Constants.DRIVER_TRIGGER_THRESHOLD);
                            s_Intake.setExtensionVoltage(
                                    triggerDemand * Constants.Intake.MANUAL_EXTENSION_MAX_VOLTAGE);
                        },
                        s_Intake));
        driverManualIntakeExtensionTrigger.onFalse(
                new InstantCommand(
                        () -> {
                            s_Intake.stopExtension();
                            supervisor.clearOverride();
                        }));

        // Test controller bindings (port 1) for manual overrides and debugging
        configureTestBindings();
    }

    /** Test controller (port 1) for manual overrides and direct subsystem control. */
    private void configureTestBindings() {
        // POV: manual supervisor mode overrides
        testController.povRight().onTrue(new SetSupervisorMode(supervisor, Supervisor.Mode.POST_SHOOT));
        testController.povLeft().onTrue(new SetSupervisorMode(supervisor, Supervisor.Mode.EJECTING));
        testController.povDown().onTrue(new ToggleStowedMode(supervisor));
        testController.povUp().onTrue(new ClearSupervisorOverride(supervisor));

        // Direct spindexer control on test controller triggers
        testController.rightTrigger(Constants.DRIVER_TRIGGER_THRESHOLD).whileTrue(
                new ParallelCommandGroup(
                    new RequestSpindexerVelocity(
                        s_Spindexer,
                        Math.abs(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC)),
                    new InstantCommand(() -> s_Spindexer.runRoller())));
        testController.leftTrigger(Constants.DRIVER_TRIGGER_THRESHOLD).whileTrue(
                new ParallelCommandGroup(
                    new RequestSpindexerVelocity(
                        s_Spindexer,
                        -Math.abs(Constants.Spindexer.SPINDEXER_VELOCITY_REV_PER_SEC)),
                    new InstantCommand(() -> s_Spindexer.stopRoller())));

        // Manual intake control
        testController.y().onTrue(new InstantCommand(() -> s_Intake.intakeFuel()));
        testController.x().onTrue(new InstantCommand(() -> s_Intake.stopRoller()));
        testController.leftBumper().onTrue(new RetractIntake(s_Intake));
        testController.rightBumper().onTrue(new ExtendIntakeFull(s_Intake));

        // Shuttle override cycle
        testController.a().onTrue(new InstantCommand(robotState::cycleShuttleOverride));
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

}
