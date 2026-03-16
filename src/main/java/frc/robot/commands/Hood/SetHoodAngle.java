package frc.robot.commands.Hood;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;

/** Profiled hood angle set command with gravity feedforward handled in subsystem. */
public class SetHoodAngle extends Command {
    private final VariableHood hood;
    private final DoubleSupplier angleDegSupplier;

    public SetHoodAngle(VariableHood hood, double angleDeg) {
        this(hood, () -> angleDeg);
    }

    public SetHoodAngle(VariableHood hood, DoubleSupplier angleDegSupplier) {
        this.hood = hood;
        this.angleDegSupplier = angleDegSupplier;
        addRequirements(hood);
    }

    @Override
    public void execute() {
        hood.setAngleDegrees(angleDegSupplier.getAsDouble());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

