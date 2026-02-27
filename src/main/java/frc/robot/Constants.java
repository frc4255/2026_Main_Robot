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

        public static final CANBus SwerveCANBus = new CANBus("Swerve");

        public static final int pigeonID = 1;

        public static final COTSTalonFXSwerveConstants chosenModule =  //TODO: This must be tuned to specific robot
        COTSTalonFXSwerveConstants.SDS.MK5n.KrakenX60X44(COTSTalonFXSwerveConstants.SDS.MK5n.driveRatios.L2);

        /* Drivetrain Constants */
        public static final double trackWidth = Units.inchesToMeters(21.73); //TODO: This must be tuned to specific robot
        public static final double wheelBase = Units.inchesToMeters(21.73); //TODO: This must be tuned to specific robot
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
        public static final InvertedValue driveMotorInvert = chosenModule.driveMotorInvert;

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
        public static final double driveKP = 0.12; //TODO: This must be tuned to specific robot
        public static final double driveKI = 0.0;
        public static final double driveKD = 0.0;
        public static final double driveKF = 0.0;

        /* Drive Motor Characterization Values From SYSID */
        public static final double driveKS = 0.32; //TODO: This must be tuned to specific robot
        public static final double driveKV = 1.51;
        public static final double driveKA = 0.27;

        /* Swerve Profiling Values */
        /** Meters per Second */
        public static final double maxSpeed = 4.5; //TODO: This must be tuned to specific robot
        /** Radians per Second */
        public static final double maxAngularVelocity = 10.0; //TODO: This must be tuned to specific robot

        /* Neutral Modes */
        public static final NeutralModeValue angleNeutralMode = NeutralModeValue.Coast;
        public static final NeutralModeValue driveNeutralMode = NeutralModeValue.Brake;

        /* Module Specific Constants */
        /* Front Left Module - Module 0 */
        public static final class Mod0 { //TODO: This must be tuned to specific robot
            public static final int driveMotorID = 1;
            public static final int angleMotorID = 2;
            public static final int canCoderID = 1;
            public static final Rotation2d angleOffset = Rotation2d.fromDegrees(0.0);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(driveMotorID, angleMotorID, canCoderID, angleOffset);
        }

        /* Front Right Module - Module 1 */
        public static final class Mod1 { //TODO: This must be tuned to specific robot
            public static final int driveMotorID = 3;
            public static final int angleMotorID = 4;
            public static final int canCoderID = 2;
            public static final Rotation2d angleOffset = Rotation2d.fromDegrees(0.0);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(driveMotorID, angleMotorID, canCoderID, angleOffset);
        }
        
        /* Back Left Module - Module 2 */
        public static final class Mod2 { //TODO: This must be tuned to specific robot
            public static final int driveMotorID = 5;
            public static final int angleMotorID = 6;
            public static final int canCoderID = 3;
            public static final Rotation2d angleOffset = Rotation2d.fromDegrees(0.0);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(driveMotorID, angleMotorID, canCoderID, angleOffset);
        }

        /* Back Right Module - Module 3 */
        public static final class Mod3 { //TODO: This must be tuned to specific robot
            public static final int driveMotorID = 7;
            public static final int angleMotorID = 8;
            public static final int canCoderID = 4;
            public static final Rotation2d angleOffset = Rotation2d.fromDegrees(0.0);
            public static final SwerveModuleConstants constants = 
                new SwerveModuleConstants(driveMotorID, angleMotorID, canCoderID, angleOffset);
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
        /** Intake stowed pivot position in rotations. */
        public static final double STOW_POSITION_ROT = 0.0; // TODO tune
        /** Intake deployed pivot position in rotations. */
        public static final double DEPLOY_POSITION_ROT = 1.0; // TODO tune
        public static final double INTAKE_kP = 0.1; //TODO TUNE
        public static final double INTAKE_kI = 0.01; //TODO TUNE
        public static final double INTAKE_kD = 0.0; //TODO TUNE
        public static final double INTAKE_SPEED = 1; //TODO TUNE
        public static final double INTAKE_kS = 0.1; //TODO TUNE
        public static final double INTAKE_kV = 0.01; //TODO TUNE
        public static final double INTAKE_kA = 0.0; //TODO TUNE
        public static final double INTAKE_kG = 9.81;
        public static final double INTAKE_MAX_VELOCITY = 100; //TODO TUNE
        public static final double INTAKE_MAX_ACCELERATION = 20; //TODO TUNE
        public static final double POSITION_TOLERANCE = 10; //TODO TUNE
        public static final double AGITATE_AMPLITUDE_ROT = 0.1;
        public static final double AGITATE_PERIOD_SEC = 0.75;
        public static final double SPINDEXER_SAFETY_THRESHOLD = 0.2;

    }

    public static final class Spindexer {
        public static final int SPINDEXER_MOTOR_ID_0 = 21;
        public static final int SPINDEXER_MOTOR_ID_1 = 22;
        public static final double ROLLER_SPEED = 0.5; //TODO TUNE
        public static final double SPINDEXER_VELOCITY = 0*600.0/2040.0; //TODO TUNE
        public static final double SPINDEXER_INDEX_POSITION_ROT = 0.0; // indexed safe position
        public static final double SPINDEXER_MAX_VELOCITY = 15; //TODO TUNE
        public static final double SPINDEXER_MAX_ACCELERATION = 2; //TODO TUNE
        public static final double SPINDEXER_VELOCITY_TOLERANCE = 10; //TODO TUNE
        public static final double SPINDEXER_kP = 0.01; //TODO TUNE
        public static final double SPINDEXER_kI = 0.0; //TODO TUNE
        public static final double SPINDEXER_kD = 0.0; //TODO TUNE
        public static final double ROLLER_CURRENT_LIMIT = 20; //TODO TUNE
        public static final double SPINDEXER_CURRENT_LIMIT = 20; //TODO TUNE
        public static final double ROTATE_CURRENT_THRESHOLD = 0.1; //TODO TUNE
        public static final double SPIN_CURRENT_THRESHOLD = 0.1; //TODO TUNE
        public static final double ROLLER_STATOR = 25; //TODO TUNE
        public static final double SPINDEXER_STATOR = 25; //TODO TUNE

    }

    public static final class FieldZones {
        public static final double NEUTRAL_ZONE_MAX_X_METERS = Units.inchesToMeters(325.0);
        public static final Translation2d DEFAULT_HUB_TARGET = FieldLayout.Hub.HUB_CENTER.getTranslation();
        public static final Translation2d SHUTTLE_TARGET = new Translation2d(
                FieldLayout.Hub.HUB_CENTER.getX() - Units.inchesToMeters(80.0),
                FieldLayout.Hub.HUB_CENTER.getY());
    }

    public static final class ShotParameters {
        /**
         * Base distance table entry.
         *
         * @param distanceMeters  shooter-to-target distance
         * @param hoodDegrees     hood angle setpoint
         * @param flywheelRPM     flywheel speed setpoint
         * @param flightTimeSeconds estimated flight time to the target (can be 0 to derive from speed)
         * @param yawBiasDegrees  optional systematic yaw bias for this range
         */
        public record Entry(
                double distanceMeters,
                double hoodDegrees,
                double flywheelRPM,
                double flightTimeSeconds,
                double yawBiasDegrees) {}

        public static final Entry[] SHOT_LOOKUP = new Entry[] {
                new Entry(1.5, 10.0, 3500.0, 0.06, 0.0),
                new Entry(2.5, 18.0, 4200.0, 0.09, 0.0),
                new Entry(3.5, 25.0, 4800.0, 0.13, 0.0),
                new Entry(4.5, 30.0, 5400.0, 0.16, 0.0)
        };

        /** Global yaw offset (degrees) applied when converting field yaw to turret frame. */
        public static final double TURRET_SETPOINT_OFFSET_DEG = -90.0;
        /** Heading sign to account for gyro/sign conventions (+1 normal WPILib CCW, -1 to invert). */
        public static final double TURRET_HEADING_SIGN = -1.0;

        public static final double PROJECTILE_SPEED_MPS = 28.0;
        public static final double MAX_RANGE_METERS = 5.0;
    }

    public static final class LEDs {
        public static final int LED_COUNT = 64;
    }

}
