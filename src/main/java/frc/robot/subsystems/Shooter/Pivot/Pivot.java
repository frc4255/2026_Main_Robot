package frc.robot.subsystems.Shooter.Pivot;

import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.subsystems.Shooter.ShooterConstants;

import java.util.function.Supplier;

import com.ctre.phoenix6.hardware.CANcoder;

public class Pivot {
    
    private final TalonFX m_PivotMotor = new TalonFX(ShooterConstants.Pivot.PIVOT_MOTOR_ID);

    private final CANcoder m_CANcoder0 = new CANcoder(ShooterConstants.Pivot.ENCODER_ID_0);
    private final CANcoder m_CANcoder1 = new CANcoder(ShooterConstants.Pivot.ENCODER_ID_1);

    PIDController m_PIDController =
        new PIDController(ShooterConstants.Pivot.PIVOT_kP, 0, 0);

    SimpleMotorFeedforward m_FeedforwardController =
        new SimpleMotorFeedforward(ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kS, 
                                    ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kV, 
                                    ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kA);


    private boolean activated = false;

    private double pivotAngleRequest = 0.0;

    public Pivot(Supplier<Pose2d> m_robotPose) {
        
        m_PIDController.setTolerance(200); //TODO Tune this
    }


}