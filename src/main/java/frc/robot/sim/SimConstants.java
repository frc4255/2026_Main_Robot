package frc.robot.sim;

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

    public static final class Mechanism {
        private Mechanism() {}
        /** Width of the Mechanism2d canvas. Increase if elements get clipped. */
        public static final double CANVAS_WIDTH = 2.0;
        /** Height of the Mechanism2d canvas. Increase if elements get clipped. */
        public static final double CANVAS_HEIGHT = 2.0;
        /** Length of the shooter pivot arm in meters. Increase to draw a longer pivot line. */
        public static final double SHOOTER_PIVOT_LENGTH_M = 0.6;
        /** Length of the hood segment in meters. Increase to draw a longer hood line. */
        public static final double HOOD_LENGTH_M = 0.25;
        /** Radius used to visualize flywheel speed. Increase for a bigger speed indicator. */
        public static final double FLYWHEEL_RADIUS_M = 0.2;
        /** Length of the intake arm for visualization. Increase for a longer intake graphic. */
        public static final double INTAKE_ARM_LENGTH_M = 0.5;
        /** Length of the spindexer indicator. Increase for a longer spinner line. */
        public static final double SPINDEXER_LENGTH_M = 0.25;
    }

    public static final class PivotSim {
        private PivotSim() {}
        /** Starting pivot angle in radians. */
        public static final double START_ANGLE_RAD = 0.0;
        /** Max pivot velocity in radians per second. */
        public static final double MAX_VELOCITY_RAD_PER_SEC = Math.toRadians(180.0);
        /** Max pivot acceleration in radians per second squared. */
        public static final double MAX_ACCELERATION_RAD_PER_SEC_SQ = Math.toRadians(360.0);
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
