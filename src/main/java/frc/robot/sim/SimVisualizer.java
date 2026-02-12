package frc.robot.sim;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Pivot.Pivot;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Mechanism2d visualization for AdvantageScope.
 * Adjust lengths in {@link SimConstants.Mechanism}.
 */
public class SimVisualizer {
    private final Mechanism2d mech2d = new Mechanism2d(
            SimConstants.Mechanism.CANVAS_WIDTH,
            SimConstants.Mechanism.CANVAS_HEIGHT);

    private final MechanismLigament2d shooterPivotLigament;
    private final MechanismLigament2d hoodLigament;
    private final MechanismLigament2d flywheelLigament;
    private final MechanismLigament2d intakeLigament;
    private final MechanismLigament2d spindexerLigament;

    private final Pivot pivot;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final Intake intake;
    private final Spindexer spindexer;

    public SimVisualizer(Pivot pivot, VariableHood hood, Flywheel flywheel, Intake intake, Spindexer spindexer) {
        this.pivot = pivot;
        this.hood = hood;
        this.flywheel = flywheel;
        this.intake = intake;
        this.spindexer = spindexer;

        MechanismRoot2d base = mech2d.getRoot("base", SimConstants.Mechanism.CANVAS_WIDTH / 2.0, 0.1);
        shooterPivotLigament = base.append(
                new MechanismLigament2d(
                        "shooterPivot",
                        SimConstants.Mechanism.SHOOTER_PIVOT_LENGTH_M,
                        0.0));
        hoodLigament = shooterPivotLigament.append(
                new MechanismLigament2d(
                        "hood",
                        SimConstants.Mechanism.HOOD_LENGTH_M,
                        0.0));
        flywheelLigament = shooterPivotLigament.append(
                new MechanismLigament2d(
                        "flywheel",
                        SimConstants.Mechanism.FLYWHEEL_RADIUS_M,
                        0.0));
        intakeLigament = base.append(
                new MechanismLigament2d(
                        "intake",
                        SimConstants.Mechanism.INTAKE_ARM_LENGTH_M,
                        0.0));
        spindexerLigament = base.append(
                new MechanismLigament2d(
                        "spindexer",
                        SimConstants.Mechanism.SPINDEXER_LENGTH_M,
                        90.0));

        SmartDashboard.putData("Mechanism2d", mech2d);
    }

    public void update() {
        shooterPivotLigament.setAngle(Math.toDegrees(pivot.getAngleRadians()));
        hoodLigament.setAngle(Math.toDegrees(hood.getAngleRadians()));
        flywheelLigament.setColor(flywheel.isReady() ? new Color8Bit(Color.kGreen) : new Color8Bit(Color.kOrange));
        flywheelLigament.setAngle(Math.toDegrees(pivot.getAngleRadians()));

        intakeLigament.setAngle(intake.getPivotPosition() * 360.0);
        spindexerLigament.setAngle(Rotation2d.fromRotations(spindexer.getSpindexerVelocity()).getDegrees());
    }
}
