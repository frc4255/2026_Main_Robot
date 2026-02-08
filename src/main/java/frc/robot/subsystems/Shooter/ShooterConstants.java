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

        public static final double PIVOT_kP = 0.0; //TODO tune this 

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
