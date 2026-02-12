package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.CANBus;

public class ShooterConstants {

    public static final CANBus CANBUS = CANBus.roboRIO();
    
    public class FlyWheel {
        public static final double FLYWHEEL_kP = 0.0; //TODO tune this 

        public static final double FLYWHEEL_FEEDFORWARD_kV = 0.0; //TODO tune this
        public static final double FLYWHEEL_FEEDFORWARD_kS = 0.0; //TODO tune this
        public static final double FLYWHEEL_FEEDFORWARD_kA = 0.0; //TODO tune this

        public static final int FLYWHEEL_MOTOR_ID = 0; //TODO set this later
    }

    public class Pivot {
        public static final int PIVOT_MOTOR_ID = 0; //TODO set this

        public static final int ENCODER_ID_0 = 0; //TODO set this 
        public static final int ENCODER_ID_1 = 0; //TODO set this 

        // Encoder rotations per full turret rotation. Update once gear ratios are finalized.
        public static final double ENCODER0_GEAR_RATIO = 1.0;
        public static final double ENCODER1_GEAR_RATIO = 1.0;

        // Mechanical soft limits for the turret pivot (radians). Update after on-robot testing.
        public static final double MIN_ANGLE_RAD = -Math.PI;
        public static final double MAX_ANGLE_RAD = Math.PI;

        // Profiled PID gains and motion constraints (radians). TODO: tune on robot.
        public static final double PIVOT_kP = 0.0;
        public static final double PIVOT_kI = 0.0;
        public static final double PIVOT_kD = 0.0;
        public static final double PIVOT_MAX_VELOCITY_RAD_PER_SEC = Math.toRadians(180.0);
        public static final double PIVOT_MAX_ACCELERATION_RAD_PER_SEC_SQ = Math.toRadians(360.0);
        public static final double PIVOT_POSITION_TOLERANCE_RAD = Math.toRadians(1.0);

        public static final double PIVOT_FEEDFORWARD_kV = 0.0; //TODO tune this
        public static final double PIVOT_FEEDFORWARD_kS = 0.0; //TODO tune this
        public static final double PIVOT_FEEDFORWARD_kA = 0.0; //TODO tune this


    }

    public class VariableHood {
        public static final int VARIABLE_HOOD_MOTOR_ID = 0;

        // PID/FF gains for hood angle (radians). TODO: tune these.
        public static final double VARIABLE_HOOD_kP = 0.0;
        public static final double VARIABLE_HOOD_FEEDFORWARD_kS = 0.0;
        public static final double VARIABLE_HOOD_FEEDFORWARD_kV = 0.0;
        public static final double VARIABLE_HOOD_FEEDFORWARD_kA = 0.0;
    }


    
}
