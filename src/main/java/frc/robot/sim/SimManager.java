package frc.robot.sim;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.RobotContainer;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.subsystems.Vision.VisionSubsystem;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * Central simulation controller. Only created when running in simulation.
 */
public class SimManager {
    private final VisionSimManager visionSim;
    private final SimVisualizer visualizer;

    public SimManager(RobotContainer container) {
        VisionSubsystem vision = container.getVisionSubsystem();
        visionSim = new VisionSimManager(vision, () -> container.getSwerve().getPose());

        Turret turret = container.getTurret();
        VariableHood hood = container.getVariableHood();
        Flywheel flywheel = container.getFlywheel();
        Intake intake = container.getIntake();
        Spindexer spindexer = container.getSpindexer();
        CommandXboxController driver = container.getDriverController();
        RobotState robotState = container.getRobotState();
        visualizer = new SimVisualizer(
                turret,
                hood,
                flywheel,
                intake,
                spindexer,
                driver,
                () -> container.getSwerve().getHeading(),
                () -> container.getRobotState().getLastTurretFieldSetpoint(),
                robotState);
    }

    public void update() {
        if (!RobotBase.isSimulation()) {
            return;
        }
        visionSim.update();
        visualizer.update();
    }
}
