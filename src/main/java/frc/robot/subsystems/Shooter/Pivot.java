package frc.robot.subsystems.Shooter;

import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.geometry.Pose2d;

public class Pivot {
    
    private final TalonFX m_pivotMotor = new TalonFX(ShooterConstants.Pivot.PIVOT_MOTOR_ID);

    private final CANcoder m_encoder0 = new CANcoder(ShooterConstants.Pivot.ENCODER_ID_0);
    private final CANcoder m_encoder1 = new CANcoder(ShooterConstants.Pivot.ENCODER_ID_1);

    public Pivot(Supplier<Pose2d> m_robotPose) {    
        
        
    }
}
