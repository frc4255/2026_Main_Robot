package frc.robot.sim;

import edu.wpi.first.math.util.Units;

/**
 * Central place to configure simulation behavior and visualization.
 * Each constant has a short note about what it controls and what happens if you change it.
 */
public final class SimConstants {
    private SimConstants() {}

    /** Simulation loop period used by simple physics models (seconds). Larger values make sim less accurate but faster. */
    public static final double LOOP_PERIOD_S = 0.02;

    public static final class Swerve {
        private Swerve() {}
        /** Starting field X position in meters. */
        public static final double START_X_METERS = 0.0;
        /** Starting field Y position in meters. */
        public static final double START_Y_METERS = 0.0;
        /** Starting heading in degrees. */
        public static final double START_HEADING_DEG = 0.0;
        /** Starting module wheel distances in meters. */
        public static final double[] MODULE_START_DISTANCE_METERS = {0.0, 0.0, 0.0, 0.0};
        /** Starting module steer angles in radians. */
        public static final double[] MODULE_START_ANGLE_RAD = {0.0, 0.0, 0.0, 0.0};
    }

    public static final class Vision {
        private Vision() {}
        /** Enable/disable PhotonVision simulation. Turn off if you want to run without virtual cameras. */
        public static final boolean ENABLE_VISION_SIM = true;
        /** Camera horizontal resolution in pixels. Higher values improve accuracy at a small CPU cost. */
        public static final int CAMERA_RES_WIDTH = 640;
        /** Camera vertical resolution in pixels. Higher values improve accuracy at a small CPU cost. */
        public static final int CAMERA_RES_HEIGHT = 480;
        /** Horizontal field of view in degrees. Match your real camera spec for best results. */
        public static final double CAMERA_FOV_DEG = 90.0;
        /** Camera FPS. Higher FPS gives more frequent updates but costs CPU. */
        public static final double CAMERA_FPS = 30.0;
        /** Approximate pipeline latency in milliseconds. Increase to mimic slower pipelines. */
        public static final double CAMERA_LATENCY_MS = 30.0;
        /** Standard deviation of vision noise (meters). Increase to make vision less accurate. */
        public static final double STD_DEV_METERS = 0.05;
        /** Standard deviation of latency in milliseconds. Increase to add more timing jitter. */
        public static final double CAMERA_LATENCY_STDDEV_MS = 5.0;
    }

    public static final class DriverControls {
        private DriverControls() {}
        /** Use PS4/PS5-style axis layout in sim (right stick X on axis 2, triggers on 4/5). */
        public static final boolean USE_PS4_MAPPING = false;
        public static final int LEFT_X_AXIS = 0;
        public static final int LEFT_Y_AXIS = 1;
        public static final int RIGHT_X_AXIS = USE_PS4_MAPPING ? 2 : 4;
        public static final int LEFT_TRIGGER_AXIS = USE_PS4_MAPPING ? 4 : 2;
        public static final int RIGHT_TRIGGER_AXIS = USE_PS4_MAPPING ? 5 : 3;
    }

    public static final class Mechanism {
        private Mechanism() {}
        /** Width of the mechanism canvas (meters). Used for joint math when generating 3D poses. */
        public static final double CANVAS_WIDTH = 2.0;
        /** Height of the mechanism canvas (meters). Used for joint math when generating 3D poses. */
        public static final double CANVAS_HEIGHT = 2.0;
        /** Length of the shooter pivot arm in meters. Increase for a longer pivot line. */
        public static final double SHOOTER_PIVOT_LENGTH_M = 0.6;
        /** Yaw offset applied to the hood model orientation (degrees). */
        public static final double HOOD_MODEL_YAW_OFFSET_DEG = 0.0;
        /** Yaw offset applied to the hood rotation axis (degrees). */
        public static final double HOOD_AXIS_YAW_OFFSET_DEG = 90.0;
        /** Length of the hood segment in meters. Increase for a longer hood line. */
        public static final double HOOD_LENGTH_M = 0.25;
        /** Pivot offset for the hood model (meters). Used to rotate the hood about the flywheel contact edge. */
        public static final double HOOD_PIVOT_OFFSET_M = Units.inchesToMeters(7.5);
        /** Radius used to visualize flywheel speed. Increase for a bigger speed indicator. */
        public static final double FLYWHEEL_RADIUS_M = 0.2;
        /** Length of the intake arm for visualization. */
        public static final double INTAKE_ARM_LENGTH_M = Units.inchesToMeters(12.0);
        /** Length of the spindexer indicator. Increase for a longer spinner line. */
        public static final double SPINDEXER_LENGTH_M = 0.25;
    }

    public static final class Mechanism3d {
        private Mechanism3d() {}
        /** Prefix for AdvantageKit topics that carry Pose3d arrays for custom 3D mechanisms. */
        public static final String TOPIC_PREFIX = "Sim/Mechanism3d/";
        /** Turret joint chain topic. Attach the turret/carraige asset here. */
        public static final String TURRET_TOPIC = TOPIC_PREFIX + "Turret";
        /** Hood joint chain topic. Attach the hood asset here (includes turret pivot motion). */
        public static final String HOOD_TOPIC = TOPIC_PREFIX + "Hood";
        /** Intake joint chain topic. Attach your intake 3D asset to this in AdvantageScope. */
        public static final String INTAKE_TOPIC = TOPIC_PREFIX + "Intake";
        /** Spindexer joint chain topic. Attach your spindexer 3D asset to this in AdvantageScope. */
        public static final String SPINDEXER_TOPIC = TOPIC_PREFIX + "Spindexer";

        /**
         * Anchor offsets (meters) for the start of each mechanism chain, relative to the robot
         * origin (+x forward, +y left, +z up). Keep at zero when applying offsets in AdvantageScope
         * to avoid double-applying transforms.
         */
        public static final double SHOOTER_ROOT_X_M = 0.0;
        public static final double SHOOTER_ROOT_Y_M = 0.0;
        public static final double SHOOTER_ROOT_Z_M = 0.0;

        public static final double HOOD_ROOT_X_M = 0.0;
        public static final double HOOD_ROOT_Y_M = 0.0;
        public static final double HOOD_ROOT_Z_M = 0.0;

        public static final double INTAKE_ROOT_X_M = 0.0;
        public static final double INTAKE_ROOT_Y_M = 0.0;
        public static final double INTAKE_ROOT_Z_M = 0.0;

        public static final double SPINDEXER_ROOT_X_M = 0.0;
        public static final double SPINDEXER_ROOT_Y_M = 0.0;
        public static final double SPINDEXER_ROOT_Z_M = 0.0;

        /** Repository path where custom .glb/.gltf assets for AdvantageScope live. */
        public static final String ASSET_DIRECTORY = "src/main/deploy/mechanisms3d";
    }

    public static final class PivotSim {
        private PivotSim() {}
        /** Starting pivot angle in radians. */
        public static final double START_ANGLE_RAD = 0.0;
        /** Max pivot velocity in radians per second. */
        public static final double MAX_VELOCITY_RAD_PER_SEC = Math.toRadians(450.0); // 2.5x faster for sim
        /** Max pivot acceleration in radians per second squared. */
        public static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = Math.toRadians(900.0); // 2.5x faster for sim
        /** Simple damping term applied to angular velocity. Increase to slow the sim response. */
        public static final double DAMPING_COEFFICIENT = 1.0;
    }

    public static final class HoodSim {
        private HoodSim() {}
        /** Starting hood angle in radians. */
        public static final double START_ANGLE_RAD = Math.toRadians(10.0);
        /** Min hood angle in radians for clamping. */
        public static final double MIN_ANGLE_RAD = Math.toRadians(0.0);
        /** Max hood angle in radians for clamping. */
        public static final double MAX_ANGLE_RAD = Math.toRadians(80.0);
        /** Max hood velocity in radians per second. */
        public static final double MAX_VELOCITY_RAD_PER_SEC = Math.toRadians(180.0);
        /** Max hood acceleration in radians per second squared. */
        public static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = Math.toRadians(720.0);
        /** Damping term on hood velocity. Increase to slow the sim response. */
        public static final double DAMPING_COEFFICIENT = 1.2;
    }

    public static final class FlywheelSim {
        private FlywheelSim() {}
        /** Starting flywheel speed in radians per second. */
        public static final double START_VELOCITY_RAD_PER_SEC = 0.0;
        /** Max flywheel speed in radians per second. */
        public static final double MAX_VELOCITY_RAD_PER_SEC = 7000.0 * (2.0 * Math.PI) / 60.0;
        /** Max flywheel acceleration in radians per second squared. */
        public static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = 20000.0 * (2.0 * Math.PI) / 60.0;
        /** Damping term on flywheel velocity. Increase to slow the spin-up. */
        public static final double DAMPING_COEFFICIENT = 1.5;
    }

    public static final class IntakeSim {
        private IntakeSim() {}
        /** Starting intake pivot position in rotations. */
        public static final double START_PIVOT_ROT = 0.0;
        /** Min pivot position in rotations for clamping. */
        public static final double MIN_PIVOT_ROT = -0.5;
        /** Max pivot position in rotations for clamping. */
        public static final double MAX_PIVOT_ROT = 1.5;
        /** Max pivot velocity in rotations per second. */
        public static final double PIVOT_MAX_VEL_ROT_PER_SEC = 2.0;
        /** Max pivot acceleration in rotations per second squared. */
        public static final double PIVOT_MAX_ACCEL_ROT_PER_SEC2 = 10.0;
        /** Damping term on pivot velocity. Increase to slow pivot motion. */
        public static final double PIVOT_DAMPING = 0.5;
        /** Max roller velocity in rotations per second. */
        public static final double ROLLER_MAX_VEL_ROT_PER_SEC = 60.0;
        /** Max roller acceleration in rotations per second squared. */
        public static final double ROLLER_MAX_ACCEL_ROT_PER_SEC2 = 500.0;
        /** Damping term on roller velocity. Increase to slow roller spin-up. */
        public static final double ROLLER_DAMPING = 1.0;
    }

    public static final class SpindexerSim {
        private SpindexerSim() {}
        /** Starting spindexer angular velocity in rotations per second. */
        public static final double START_VELOCITY_ROT_PER_SEC = 0.0;
        /** Max spindexer velocity in rotations per second. */
        public static final double SPINDEXER_MAX_VEL_ROT_PER_SEC = 20.0;
        /** Max spindexer acceleration in rotations per second squared. */
        public static final double SPINDEXER_MAX_ACCEL_ROT_PER_SEC2 = 200.0;
        /** Damping term on spindexer velocity. Increase to slow the spin. */
        public static final double SPINDEXER_DAMPING = 1.0;
        /** Max roller velocity in rotations per second. */
        public static final double ROLLER_MAX_VEL_ROT_PER_SEC = 80.0;
        /** Max roller acceleration in rotations per second squared. */
        public static final double ROLLER_MAX_ACCEL_ROT_PER_SEC2 = 800.0;
        /** Damping term on roller velocity. Increase to slow roller spin. */
        public static final double ROLLER_DAMPING = 1.2;
    }
}
