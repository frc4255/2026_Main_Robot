package frc.robot.subsystems.Shooter;

import com.ctre.phoenix6.CANBus;

public class ShooterConstants {

    public static final CANBus CANBUS = CANBus.roboRIO();
    // Keep placeholder IDs unique from drivetrain IDs to avoid CAN collisions while tuning.
    
    public class FlyWheel {
        public static final double FLYWHEEL_kP = 0.001; //TODO tune this
        public static final double FLYWHEEL_kD = 0.0; //TODO tune upward after kP is set — kD rejects ball-hit disturbances

        public static final double FLYWHEEL_FEEDFORWARD_kV = 0.002; //TODO tune this
        public static final double FLYWHEEL_FEEDFORWARD_kS = 0.0; //TODO tune this
        public static final double FLYWHEEL_FEEDFORWARD_kA = 0.1; //TODO tune this

        public static final int FLYWHEEL_MOTOR_ID_0 = 32;
        public static final int FLYWHEEL_MOTOR_ID_1 = 33; //TODO set this to real CAN ID

        /** Stator current limit to prevent brownouts during high-MOI spin-up (amps). */
        public static final double STATOR_CURRENT_LIMIT = 60.0; //TODO tune
        /** Supply current limit to protect the battery bus (amps). */
        public static final double SUPPLY_CURRENT_LIMIT = 40.0; //TODO tune
        /** Voltage ramp period to soften spin-up current spikes (seconds). */
        public static final double VOLTAGE_RAMP_SECONDS = 0.2; //TODO tune
    }

    public class Turret {
        public static final int TURRET_MOTOR_ID = 30; //TODO set this to real CAN ID

        public static final double TURRET_MOTOR_GEAR_RATIO = 27.4038; //For every 1 spin of turret, 27.4 spins of motor

        /**
         * Mount offset: the encoder reads 0 when the turret faces backward.
         * Software convention is 0 = forward, so we subtract 180° in the IO layer.
         */
        public static final double TURRET_MOUNT_OFFSET_RAD = Math.toRadians(180.0);

        // Mechanical soft limits for the turret pivot (radians).
        // The turret rests at physical back = software -180° (encoder 0 + mount offset).
        // Physical travel is ±190° from that back position, so the limits are
        // -180° ± 190° = [-370°, +10°].  The 20° overlap near the forward position
        // ([-10°, +10°]) lets the k×2π unwrap approach forward from either side.
        public static final double MIN_ANGLE_RAD = Math.toRadians(-370.0);
        public static final double MAX_ANGLE_RAD = Math.toRadians(10.0);

        // Profiled PID gains and motion constraints (radians). TODO: tune on robot.
        public static final double TURRET_kP = 8;
        public static final double TURRET_kI = 0.0;
        public static final double TURRET_kD = 0.15;
        public static final double TURRET_MAX_VELOCITY_RAD_PER_SEC = 12.566;
        public static final double TURRET_MAX_ACCELERATION_RAD_PER_SEC_SQ = 18.849;
        public static final double TURRET_POSITION_TOLERANCE_RAD = Math.toRadians(1.0);

        public static final double TURRET_FEEDFORWARD_kV = 0.6; //TODO tune this
        public static final double TURRET_FEEDFORWARD_kS = 0.0; //TODO tune this
        public static final double TURRET_FEEDFORWARD_kA = 0.0; //TODO tune this

        /**
         * Movement size threshold (radians) above which the TrapezoidProfile is engaged instead
         * of the pure PID. Prevents belt-skip on large angle commands.
         */
        public static final double PROFILE_THRESHOLD_RAD = Math.toRadians(30.0);
        /**
         * Goal change deadband (radians) during profiled motion. Goal updates smaller than this
         * are ignored so that auto-aim jitter does not re-plan the profile every loop.
         */
        public static final double PROFILE_GOAL_DEADBAND_RAD = Math.toRadians(5.0);
        /**
         * Goal change deadband (radians) during a wrap-around (>180° profiled move).
         * Much larger than the normal deadband to prevent oscillation from constant
         * re-planning as the auto-aim goal shifts during the long slew.
         */
        public static final double WRAP_GOAL_DEADBAND_RAD = Math.toRadians(45.0);

        /** Talon ramp periods (seconds) to soften turret voltage/percent transients. */
        public static final double TURRET_OPEN_LOOP_RAMP_SECONDS = 0.55; //TODO tune
        public static final double TURRET_CLOSED_LOOP_RAMP_SECONDS = 0.1;

        /**
         * Neutral/stow position when not shooting (radians, robot-relative).
         * Software 0 = forward; -180° = turret encoder zero = robot-relative backward.
         */
        public static final double TURRET_NEUTRAL_POSITION_RAD = Math.toRadians(-180.0);


    }

    public class VariableHood {
        public static final int VARIABLE_HOOD_MOTOR_ID = 31; //TODO set this to real CAN ID

        public static final double MAX_ROTATIONS = 0.075; //27 degrees max 
        public static final double MIN_ROTATIONS = 0;

        public static final double HOOD_GEAR_RATIO = 188.46; //reduction 
        // PID/FF gains for hood angle (radians). TODO: tune these.
        public static final double VARIABLE_HOOD_kP = 36;
        public static final double  VARIABLE_HOOD_kD = 0.000035; //TODO: implement
        public static final double VARIABLE_HOOD_FEEDFORWARD_kS = 0.0;
        public static final double VARIABLE_HOOD_FEEDFORWARD_kV = 0.0;
        public static final double VARIABLE_HOOD_FEEDFORWARD_kA = 0.0;
    }


    
}
