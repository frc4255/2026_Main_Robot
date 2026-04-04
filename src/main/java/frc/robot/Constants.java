package frc.robot;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import frc.lib.util.COTSTalonFXSwerveConstants;
import frc.lib.util.SwerveModuleConstants;
import com.ctre.phoenix6.CANBus;

public final class Constants {
    public static final double stickDeadband = 0.1;
    public static final double DRIVER_TRIGGER_THRESHOLD = 0.2;

    public static final CANBus CANBUS = CANBus.roboRIO();

    public final class PoseFilter {
        public static final double POSE_HEIGHT_TOLERANCE = 0.05;

        public static final double MAX_DIST_BETWEEN_POSE = 0.2;
    }


    public static final class Swerve {

        public static final CANBus SwerveCANBus = CANBUS;

        public static final int pigeonID = 0;
        /** If your gyro reports CW-positive, set this to false to flip to WPILib's CCW-positive convention. */
        public static final boolean GYRO_CCW_POSITIVE = true;

        public static final COTSTalonFXSwerveConstants chosenModule =
                COTSTalonFXSwerveConstants.SDS.MK5n.KrakenX60X44(COTSTalonFXSwerveConstants.SDS.MK5n.driveRatios.L2);

        /* Drivetrain Constants */
        public static final double trackWidth = Units.inchesToMeters(21.0 + 11.0 / 16.0);
        public static final double wheelBase = 0.55;
        public static final double wheelCircumference = chosenModule.wheelCircumference;

        /* Swerve Kinematics 
         * No need to ever change this unless you are not doing a traditional rectangular/square 4 module swerve */
        public static final SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(
            new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
            new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0));

        /* Module Gear Ratios */
        public static final double driveGearRatio = chosenModule.driveGearRatio;
        public static final double angleGearRatio = chosenModule.angleGearRatio;

        /* Motor Inverts */
        public static final InvertedValue angleMotorInvert = chosenModule.angleMotorInvert;
        public static final InvertedValue oppositeAngleMotorInvert =
                angleMotorInvert == InvertedValue.Clockwise_Positive
                        ? InvertedValue.CounterClockwise_Positive
                        : InvertedValue.Clockwise_Positive;
        public static final InvertedValue driveMotorInvert = chosenModule.driveMotorInvert;
        public static final InvertedValue oppositeDriveMotorInvert =
                driveMotorInvert == InvertedValue.Clockwise_Positive
                        ? InvertedValue.CounterClockwise_Positive
                        : InvertedValue.Clockwise_Positive;

        /* Angle Encoder Invert */
        public static final SensorDirectionValue cancoderInvert = chosenModule.cancoderInvert;

        /* Swerve Current Limiting */
        public static final int angleCurrentLimit = 25;
        public static final int angleCurrentThreshold = 40;
        public static final double angleCurrentThresholdTime = 0.1;
        public static final boolean angleEnableCurrentLimit = true;

        public static final int driveCurrentLimit = 35;
        public static final int driveCurrentThreshold = 60;
        public static final double driveCurrentThresholdTime = 0.1;
        public static final boolean driveEnableCurrentLimit = true;

        /* These values are used by the drive falcon to ramp in open loop and closed loop driving.
         * We found a small open loop ramp (0.25) helps with tread wear, tipping, etc */
        public static final double openLoopRamp = 0.25;
        public static final double closedLoopRamp = 0.0;

        /* Angle Motor PID Values */
        public static final double angleKP = chosenModule.angleKP;
        public static final double angleKI = chosenModule.angleKI;
        public static final double angleKD = chosenModule.angleKD;

        /* Drive Motor PID Values */
        public static final double driveKP = 1; //TODO: This must be tuned to specific robot
        public static final double driveKI = 0.0;
        public static final double driveKD = 0.0;
        public static final double driveKF = 0.0;

        /* Drive Motor Characterization Values From SYSID */
        public static final double driveKS = 0.32; //TODO: This must be tuned to specific robot
        public static final double driveKV = 1.51;
        public static final double driveKA = 0.27;

        /* Swerve Profiling Values */
        /** Meters per Second */
        public static final double maxSpeed = 5.0;
        /** Radians per Second */
        public static final double maxAngularVelocity = 11.5;
        /** Driver translation frame offset in degrees. Zero keeps joystick-forward aligned with robot-forward. */
        public static final double driverForwardOffsetDeg = 0.0;
        /**
         * When true, field-relative drive commands are rotated 180 degrees on Red alliance.
         * Keep this false if you want joystick inversion to be controlled only in RobotContainer.
         */
        public static final boolean flipFieldFrameForRedAlliance = true;

        /* Neutral Modes */
        public static final NeutralModeValue angleNeutralMode = NeutralModeValue.Coast;
        public static final NeutralModeValue driveNeutralMode = NeutralModeValue.Brake;

        /* Module Specific Constants */
        /* Front Left Module - Module 0 */
        public static final class Mod0 {
            public static final int driveMotorID = 0;
            public static final int angleMotorID = 1;
            public static final int canCoderID = 0;
            public static final boolean driveMotorInverted = false;
            public static final boolean angleMotorInverted = true;
            public static final Rotation2d angleOffset = Rotation2d.fromRotations(-0.495361);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(
                        driveMotorID,
                        angleMotorID,
                        canCoderID,
                        angleOffset,
                        driveMotorInverted,
                        angleMotorInverted);
        }

        /* Front Right Module - Module 1 */
        public static final class Mod1 {
            public static final int driveMotorID = 2;
            public static final int angleMotorID = 3;
            public static final int canCoderID = 1;
            public static final boolean driveMotorInverted = false;
            public static final boolean angleMotorInverted = true;
            public static final Rotation2d angleOffset = Rotation2d.fromRotations(0.202881  );
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(
                        driveMotorID,
                        angleMotorID,
                        canCoderID,
                        angleOffset,
                        driveMotorInverted,
                        angleMotorInverted);
        }
        
        /* Back Left Module - Module 2 */
        public static final class Mod2 {
            public static final int driveMotorID = 4;
            public static final int angleMotorID = 5;
            public static final int canCoderID = 2;
            public static final boolean driveMotorInverted = false;
            public static final boolean angleMotorInverted = true;
            public static final Rotation2d angleOffset = Rotation2d.fromRotations(-0.366699);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(
                        driveMotorID,
                        angleMotorID,
                        canCoderID,
                        angleOffset,
                        driveMotorInverted,
                        angleMotorInverted);
        }

        /* Back Right Module - Module 3 */
        public static final class Mod3 {
            public static final int driveMotorID = 6;
            public static final int angleMotorID = 7;
            public static final int canCoderID = 3;
            public static final boolean driveMotorInverted = false;
            public static final boolean angleMotorInverted = true;
            public static final Rotation2d angleOffset = Rotation2d.fromRotations(0.081787 );
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(
                        driveMotorID,
                        angleMotorID,
                        canCoderID,
                        angleOffset,
                        driveMotorInverted,
                        angleMotorInverted);
        }
    }

    public static final class AutoConstants { //TODO: The below constants are used in the example auto, and must be tuned to specific robot
        public static final double kMaxSpeedMetersPerSecond = 3;
        public static final double kMaxAccelerationMetersPerSecondSquared = 3;
        public static final double kMaxAngularSpeedRadiansPerSecond = Math.PI;
        public static final double kMaxAngularSpeedRadiansPerSecondSquared = Math.PI;
    
        public static final double kPXController = 1;
        public static final double kPYController = 1;
        public static final double kPThetaController = 1;
    
        /* Constraint for the motion profilied robot angle controller */
        public static final TrapezoidProfile.Constraints kThetaControllerConstraints =
            new TrapezoidProfile.Constraints(
                kMaxAngularSpeedRadiansPerSecond, kMaxAngularSpeedRadiansPerSecondSquared);
    }

    public static final class Intake {
        public static final int INTAKE_MOTOR_ID_0 = 10;
        public static final int INTAKE_MOTOR_ID_1 = 11;
        public static final int INTAKE_ENCODER_ID = 12; // TODO set this to the real CANcoder ID
        public static final SensorDirectionValue EXTENSION_ENCODER_SENSOR_DIRECTION =
                SensorDirectionValue.Clockwise_Positive; // Set so extension increases positive when deploying
        /**
         * If true, force the intake extension sensor to 0.0 rotations at startup.
         * Keep false when using a relative-throughbore strategy to avoid hidden boot re-zeros.
         */
        public static final boolean RESET_EXTENSION_ENCODER_ON_BOOT = true;
        /** Intake stowed rack position in meters. */
        public static final double STOW_POSITION_METERS = 0; // TODO tune
        /** Intake deployed rack position in meters. */
        public static final double DEPLOY_POSITION_METERS = 0.289; // TODO tune
        /** Pinion pitch diameter used to convert pinion rotations into rack travel. */
        public static final double PINION_PITCH_DIAMETER_METERS = Units.inchesToMeters(1.0); // TODO tune
        /** Motor-to-pinion reduction, only used where motor rotations are still needed. */
        public static final double PINION_ROTATIONS_PER_MOTOR_ROTATION = 1/ 1.31250; // TODO tune
        /** Linear rack travel for one pinion rotation. */
        public static final double RACK_METERS_PER_PINION_ROTATION = Math.PI * PINION_PITCH_DIAMETER_METERS;
        /** Linear rack travel for one motor rotation. */
        public static final double RACK_METERS_PER_MOTOR_ROTATION =
                RACK_METERS_PER_PINION_ROTATION * PINION_ROTATIONS_PER_MOTOR_ROTATION;
        public static final double EXTENSION_kP = 11;
        public static final double EXTENSION_kI = 0;
        public static final double EXTENSION_kD = 0; // TODO tune
        /** Extension feedforward gains use motor rotations/sec units (not meters/sec). */
        public static final double EXTENSION_kS = 0; //TODO TUNE
        public static final double EXTENSION_kV = 0.5; 
        public static final double EXTENSION_kA = 0.0;
        /** Max open-loop voltage used for manual trigger control of extension. */
        public static final double MANUAL_EXTENSION_MAX_VOLTAGE = 6.0; // TODO tune
        /** Open-loop intake roller voltage command (volts). */
        public static final double ROLLER_VOLTAGE = 12.0; // TODO tune
        /** Talon voltage ramp period (seconds) for intake extension motor commands. */
        public static final double EXTENSION_VOLTAGE_RAMP_SECONDS = 0.0; // TODO tune
        public static final double EXTENSION_MAX_VELOCITY_METERS_PER_SEC = 2; //TODO TUNE
        public static final double EXTENSION_MAX_ACCELERATION_METERS_PER_SEC_SQ = 0.8; //TODO TUNE
        public static final double POSITION_TOLERANCE_METERS = .01 * RACK_METERS_PER_PINION_ROTATION; //TODO TUNE
        public static final double AGITATE_AMPLITUDE_METERS = 0.2;
        public static final double AGITATE_PERIOD_SEC = 0.75;
        /** Oscillation amplitude used while stow-agitating. */
        public static final double STOW_AGITATE_AMPLITUDE_METERS = 0.125;
        /** Oscillation period used while stow-agitating. */
        public static final double STOW_AGITATE_PERIOD_SEC = 0.75;
        /** Nominal inward retract speed while stow-agitating. */
        public static final double STOW_AGITATE_RETRACT_SPEED_MPS = 0.15;
        /** Minimum extension allowed while stow-agitating (keeps intake from fully stowing). */
        public static final double STOW_AGITATE_MIN_EXTENSION_METERS = 0.125;
        /** Delay after shooter feed starts before stow-agitation begins. */
        public static final double STOW_AGITATE_START_DELAY_SEC = 0.20;
        public static final double SPINDEXER_SAFETY_THRESHOLD = 0.2;
        public static final double HARDSTOP_ZERO_CURRENT_THRESHOLD = 20.0; // Current spike threshold for zeroing
        public static final double HARDSTOP_ZERO_TIMEOUT_SEC = 1.0; // Timeout while searching for hardstop

    }

    public static final class Spindexer {
        public static final int SPINDEXER_MOTOR_ID_0 = 20;
        public static final int SPINDEXER_MOTOR_ID_1 = 21;
        public static final double ROLLER_SPEED = 0.5; //TODO TUNE
        private static final double TWO_PI = 2.0 * Math.PI;

        public static final double SPINDEXER_GEAR_RATIO = 18; //Reduction
        /** Nominal spindexer command velocity in motor rotations per second. */
        public static final double SPINDEXER_VELOCITY_REV_PER_SEC = 0.75; //TODO TUNE
        /** Indexed safe position in motor rotations. */
        public static final double SPINDEXER_INDEX_POSITION_ROTATIONS = 0.0; // indexed safe position
        /** Velocity constraint in motor rotations per second. */
        public static final double SPINDEXER_MAX_VELOCITY_REV_PER_SEC = 2.5; //TODO TUNE
        /** Acceleration constraint in motor rotations per second squared. */
        public static final double SPINDEXER_MAX_ACCELERATION_REV_PER_SEC_SQ = 1.5; //TODO TUNE
        /** Closed-loop velocity tolerance in motor rotations per second. */
        public static final double SPINDEXER_VELOCITY_TOLERANCE_REV_PER_SEC = 10.0; //TODO TUNE
        /** Position tolerance in motor rotations. */
        public static final double SPINDEXER_POSITION_TOLERANCE_ROTATIONS = 10.0; //TODO TUNE
        /** PID gains use internal rad/s units. */
        public static final double SPINDEXER_kP = 0.3; //TODO TUNE
        public static final double SPINDEXER_kI = 0.0; //TODO TUNE
        public static final double SPINDEXER_kD = 0.0; //TODO TUNE
        /** Feedforward gains use internal rad/s units. */
        public static final double SPINDEXER_kS = 0.2; //TODO TUNE
        public static final double SPINDEXER_kV = 0.8;
        public static final double SPINDEXER_kA = 0.0; //TODO TUNE
        /** Talon ramp periods (seconds) for the main spindexer motor (not the roller). */
        public static final double SPINDEXER_OPEN_LOOP_RAMP_SECONDS = 0.2; //TODO tune
        public static final double SPINDEXER_CLOSED_LOOP_RAMP_SECONDS = 0.2; //TODO tune
        public static final double ROLLER_CURRENT_LIMIT = 20; //TODO TUNE
        public static final double SPINDEXER_CURRENT_LIMIT = 35; //TODO TUNE
        public static final double ROTATE_CURRENT_THRESHOLD = 0.1; //TODO TUNE
        public static final double SPIN_CURRENT_THRESHOLD = 0.1; //TODO TUNE
        public static final double ROLLER_STATOR = 30; //TODO TUNE
        public static final double SPINDEXER_STATOR = 30; //TODO TUNE

    }

    public static final class FieldZones {
        public static final double NEUTRAL_ZONE_MAX_X_METERS = 5;
        public static final Translation2d DEFAULT_HUB_TARGET = FieldLayout.Hub.HUB_CENTER.getTranslation();

        /** Shuttle landing spots on the blue alliance wall (x=0).
         *  SHUTTLE_DEFAULT is tried first; if the hub blocks it, SHUTTLE_ALT is used. */
        public static final Translation2d SHUTTLE_DEFAULT = new Translation2d(0.0, 1.0);
        public static final Translation2d SHUTTLE_ALT = new Translation2d(0.0, FieldLayout.FIELD_WIDTH-1);

        /** Radius around hub center used for line-of-sight occlusion checks (meters).
         *  Slightly larger than half the hub diagonal to account for ball size. */
        public static final double HUB_OCCLUSION_RADIUS_METERS =
                Math.hypot(FieldLayout.Hub.HUB_BODY_WIDTH, FieldLayout.Hub.HUB_BODY_DEPTH) / 2.0
                + Units.inchesToMeters(6.0); // 6" margin for ball radius

        /** Fixed shuttle shot parameters — no ShotModel lookup needed. */
        public static final double SHUTTLE_HOOD_DEGREES = 27.0;
        public static final double SHUTTLE_RPM = 4000.0;

        /** Trench run X-coordinate boundaries (robot-relative to blue alliance).
         *  When the robot is within this zone, the intake must be stowed to avoid shearing. */
        public static final double TRENCH_MIN_X_METERS = 4;
        public static final double TRENCH_MAX_X_METERS = 5; 
    }

    public static final class ShotParameters {
        /**
         * Hood angle table entry. Only the hood angle is calibrated per distance;
         * flywheel RPM and flight time are derived analytically from the projectile
         * physics model using {@code HUB_HEIGHT_ABOVE_SHOOTER_METERS},
         * {@code FLYWHEEL_WHEEL_DIAMETER_METERS}, and {@code FLYWHEEL_EFFICIENCY}.
         *
         * @param distanceMeters shooter-to-target horizontal distance
         * @param hoodDegrees    hood angle setpoint
         * @param flywheelRpm    flywheel RPM setpoint
         */
        public record Entry(double distanceMeters, double hoodDegrees, double flywheelRpm) {}
        /*
        public static final Entry[] SHOT_LOOKUP = new Entry[] {
                new Entry(1,       0.0,  2200),
                new Entry(1.27148,      0.0,  2300),
                new Entry(1.51739,     0.0,  2400),
                new Entry(2.066333,         1,  2500),
                new Entry(2.48389,          9,  2550),
                new Entry(2.99642,          13,  2800),
                new Entry(3.5334,         14,  3000),
                new Entry(4.0078,         15.0,  3200),
                new Entry (5.11, 13, 3400),
        };
        */

        public static final Entry[] SHOT_LOOKUP = new Entry[] {
                new Entry(1.35, 0, 2000),
                new Entry(1.84, 0, 2200),
                new Entry(2.383, 1, 2350),
                new Entry(2.807, 1.5, 2450)
        };

        // TURRET_SETPOINT_OFFSET_DEG and TURRET_HEADING_SIGN removed — the mount offset
        // is now handled in TurretIOReal, and the heading sign is no longer needed because
        // all coordinate frames use WPILib's CCW-positive convention.

        public static final double MAX_RANGE_METERS = 6.0;

        /**
         * Vertical height from the shooter exit point up to the hub target opening (meters).
         * Measure on the actual robot and field setup.
         */
        public static final double HUB_HEIGHT_ABOVE_SHOOTER_METERS = 1.321289712; // TODO: measure

        /**
         * Outer diameter of the flywheel wheel that contacts the ball (meters).
         * Measure the actual compression wheel diameter.
         */
        public static final double FLYWHEEL_WHEEL_DIAMETER_METERS = Units.inchesToMeters(4.0); // TODO: measure

        /**
         * Efficiency factor (0–1) for the flywheel-to-ball energy transfer.
         * Accounts for ball compression and slip. Tune empirically: shoot at a known
         * distance, measure where the ball lands, adjust until centered.
         * Start at 0.80 and tune up or down.
         */
        public static final double FLYWHEEL_EFFICIENCY = 1; // tune empirically

        /**
         * When true, the vector-addition shoot-on-the-fly solver will raise an infeasible
         * requested resultant speed to the minimum physically achievable shot instead of
         * returning an infeasible result.
         */
        public static final boolean VECTOR_ADDITION_ADJUST_INFEASIBLE_TARGETS = true;

        /**
         * Extra RPM added above the minimum physically achievable resultant speed when the
         * vector-addition solver has to correct an infeasible target.
         */
        public static final double VECTOR_ADDITION_INFEASIBLE_TARGET_BUFFER_RPM = 0.0;
    }

    public static final class LEDs {
        public static final int CANDLE_ID = 0;
        public static final int LED_COUNT = 112;
    }

    public static final class Power {
        public static final double BROWNOUT_WARNING_VOLTS = 9.5;
        public static final double BROWNOUT_CRITICAL_VOLTS = 8.5;
    }

}
