package frc.robot;

import java.util.function.DoubleSupplier;
import org.photonvision.PhotonCamera;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Swerve.Swerve;
import frc.robot.autos.*;
import frc.robot.commands.*;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Pivot.Pivot;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.Vision.Camera;
import frc.robot.subsystems.Vision.VisionSubsystem;
import frc.robot.StateManager;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    private static final double LOOP_PERIOD_S = 0.02;
    private static final double PIVOT_MANUAL_RATE_DEG_PER_SEC = 60.0;
    private static final double HOOD_MANUAL_RATE_DEG_PER_SEC = 40.0;
    private static final double FLYWHEEL_MANUAL_RPM = 5500.0;
    private static final double TRIGGER_THRESHOLD = 0.2;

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
    private final Trigger leftBumper = driver.leftBumper();
    private final Trigger rightBumper = driver.rightBumper();
    private final Trigger buttonY = driver.y();
    private final Trigger buttonB = driver.b();
    private final Trigger buttonA = driver.a();
    private final Trigger buttonX = driver.x();
    private final Trigger rightTrigger = new Trigger(() -> getRightTriggerAxis() > TRIGGER_THRESHOLD);
    private final Trigger leftTrigger = new Trigger(() -> getLeftTriggerAxis() > TRIGGER_THRESHOLD);

    /* Subsystems */
    
    private final VisionSubsystem s_VisionSubystem = new VisionSubsystem(
            new Camera[]{rightFrontCam, leftFrontCam, rightRearCam, leftRearCam});

    private final StateManager stateManager = new StateManager();

    private final Swerve s_Swerve = new Swerve(s_VisionSubystem);
    private final Flywheel s_Flywheel = new Flywheel(stateManager::getCurrentState, s_Swerve::getPose);
    private final VariableHood s_VariableHood = new VariableHood(stateManager::getCurrentState, s_Swerve::getPose);
    private final Pivot s_Pivot = new Pivot(s_Swerve::getPose);
    private final Intake s_Intake = new Intake();
    private final Spindexer s_Spindexer = new Spindexer();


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

        // Configure the button bindings
        configureButtonBindings();
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by
     * instantiating a {@link GenericHID} or one of its subclasses ({@link
     * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
     * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        /* Driver Buttons */
        zeroGyro.onTrue(new InstantCommand(() -> s_Swerve.zeroHeading()));

        leftTrigger.whileTrue(
                new RunCommand(() -> {
                    s_Intake.deploy();
                    s_Intake.intakeFuel();
                    s_Spindexer.runSpindexer();
                }, s_Intake, s_Spindexer))
                .onFalse(new InstantCommand(() -> {
                    s_Intake.stow();
                    s_Intake.stopRoller();
                    s_Spindexer.stopSpindexer();
                }, s_Intake, s_Spindexer));

        leftBumper.whileTrue(new RunCommand(() -> jogPivot(-1.0), s_Pivot));
        rightBumper.whileTrue(new RunCommand(() -> jogPivot(1.0), s_Pivot));

        buttonY.whileTrue(new RunCommand(() -> jogHood(1.0), s_VariableHood));
        buttonB.whileTrue(new RunCommand(() -> jogHood(-1.0), s_VariableHood));

        buttonA.whileTrue(new RunCommand(() -> {
            s_Flywheel.shoot();
            s_Flywheel.speedRequest(FLYWHEEL_MANUAL_RPM);
        }, s_Flywheel)).onFalse(new InstantCommand(() -> {
            s_Flywheel.Idle();
            s_Flywheel.stop();
        }, s_Flywheel));

        buttonX.onTrue(new InstantCommand(() -> {
            s_Intake.stow();
            s_Intake.stopRoller();
            s_Spindexer.stopSpindexer();
            s_Pivot.setGoalRadians(0.0);
            s_VariableHood.setAngleRadians(0.0);
            s_Flywheel.Idle();
            s_Flywheel.stop();
        }, s_Intake, s_Spindexer, s_Pivot, s_VariableHood, s_Flywheel));
    }

    private void jogPivot(double direction) {
        double stepRad = Math.toRadians(PIVOT_MANUAL_RATE_DEG_PER_SEC * LOOP_PERIOD_S);
        s_Pivot.setGoalRadians(s_Pivot.getAngleRadians() + stepRad * direction);
    }

    private void jogHood(double direction) {
        double stepRad = Math.toRadians(HOOD_MANUAL_RATE_DEG_PER_SEC * LOOP_PERIOD_S);
        s_VariableHood.setAngleRadians(s_VariableHood.getAngleRadians() + stepRad * direction);
    }

    private double getAxis(int simAxis, DoubleSupplier realAxis) {
        return RobotBase.isSimulation() ? driver.getHID().getRawAxis(simAxis) : realAxis.getAsDouble();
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
        // An ExampleCommand will run in autonomous
        return new exampleAuto(s_Swerve);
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

    public Pivot getPivot() {
        return s_Pivot;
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
