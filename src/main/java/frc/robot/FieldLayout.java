package frc.robot;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.Unit;

public class FieldLayout<T>{

    public static final double FIELD_WIDTH = Units.inchesToMeters(317.69);
    public static final double FIELD_LENGTH = Units.inchesToMeters(651.22);

    public static final double STARTING_LINE = Units.inchesToMeters(156.61);

    public static double ALLIANCE_LINE = FieldLayout.Hub.HUB_CENTER.getX() - FieldLayout.Hub.HUB_BODY_WIDTH / 2;

    public static final class Hub{
       public static final Pose2d HUB_CENTER = 
        new Pose2d(Units.inchesToMeters(182.11),Units.inchesToMeters(158.84),
        new Rotation2d(Units.degreesToRadians(180))
       );

       public static final double HUB_BODY_HEIGHT = Units.inchesToMeters(56.440945);
       public static final double HUB_BODY_DEPTH = Units.inchesToMeters(47);
       public static final double HUB_BODY_WIDTH = Units.inchesToMeters(47);

       public static final double FULL_HUB_HEIGHT = Units.inchesToMeters(72);
       public static final double HUB_OPENING_DEPTH = Units.inchesToMeters(41.7);
       public static final double HUB_OPENING_WIDTH = Units.inchesToMeters(41.7);

       public static final double HUB_HOLE_WIDTH = Units.inchesToMeters(27);
       public static final double HUB_HOLE_DEPTH = Units.inchesToMeters(27);

    }

    public static final class Depot{
        public static final Translation2d DEPOT_CENTER = 
        new Translation2d(Units.inchesToMeters(27),Units.inchesToMeters(234.77)
        );
    }

    public static final class Bump{
        public static final double BUMP_HEIGHT = Units.inchesToMeters(6.513);
        public static final double BUMP_DEPTH = Units.inchesToMeters(44.4);
        public static final double BUMP_WIDTH = Units.inchesToMeters(73);
        public static final double BUMP_CENTER = Units.inchesToMeters(182.11);
    }

    public static final class Trench{
        public static final double TRENCH_CLEARANCE_HEIGHT = Units.inchesToMeters(40.25);
        public static final double TRENCH_DEPTH = Units.inchesToMeters(47);
        public static final double TRENCH_WIDTH = Units.inchesToMeters(65.65);
        public static final double TRENCH_CENTER = Units.inchesToMeters(182.11);
    }

    public static final class Outpost{
        public static final Pose2d OUTPOST_CENTERFACE = 
        new Pose2d(Units.inchesToMeters(0), Units.inchesToMeters(26.22), new Rotation2d(Units.degreesToRadians(90)));
    }

    public static final class Tower{
        public static final double TOWER_WIDTH = Units.inchesToMeters(49.25);
        public static final double TOWER_DEPTH = Units.inchesToMeters(45);
        public static final double TOWER_HEIGHT = Units.inchesToMeters(78.25);

        public static final Pose2d TOWER_CENTER = 
        new Pose2d(Units.inchesToMeters(43.55), Units.inchesToMeters(147.46), new Rotation2d(Units.degreesToRadians(90)));

        public static final double LOW_RUNG_HEIGHT = Units.inchesToMeters(27);

        public static final double MID_RUNG_HEIGHT = Units.inchesToMeters(45);

        public static final double HIGH_RUNG_HEIGHT = Units.inchesToMeters(63);


    }

   

    //add classes for field elements. For example in 2025, we had one for barge. The class was called barge
 
   public static final boolean aprilTagSelector = true;

 
    public static class AprilTags {
        
        /* Degrees face the red alliance drivestations at 0 radians. 
         * View https://firstfrc.blob.core.windows.net/frc2024/FieldAssets/2024LayoutMarkingDiagram.pdf
         * for more information
        */
        
        public static List<AprilTag> WELDED_APRIL_TAGS() {
            
            List<AprilTag> APRIL_TAG_POSE = new ArrayList<>();

                APRIL_TAG_POSE.add(new AprilTag(
                    1,
                    new Pose3d(
                        Units.inchesToMeters(467.64),
                        Units.inchesToMeters(292.31),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                )
                );
                APRIL_TAG_POSE.add(new AprilTag(
                    2,
                    new Pose3d(
                        Units.inchesToMeters(469.11),
                        Units.inchesToMeters(182.60),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(90))
                        )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    3,
                    new Pose3d(
                        Units.inchesToMeters(445.35),
                        Units.inchesToMeters(172.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    4,
                    new Pose3d(
                        Units.inchesToMeters(446.35),
                        Units.inchesToMeters(158.84),
                        Units.inchesToMeters(45.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                )
                );

                APRIL_TAG_POSE.add(new AprilTag(
                    5,
                    new Pose3d(
                        Units.inchesToMeters(469.11),
                        Units.inchesToMeters(135.09),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(270))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    6,
                    new Pose3d(
                        Units.inchesToMeters(467.64),
                        Units.inchesToMeters(25.37),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    7,
                    new Pose3d(
                        Units.inchesToMeters(470.59),
                        Units.inchesToMeters(25.37),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    8,
                    new Pose3d(
                        Units.inchesToMeters(483.11),
                        Units.inchesToMeters(135.09),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(270))
                    )
                ));
                
                APRIL_TAG_POSE.add(new AprilTag(
                    9,
                    new Pose3d(
                        Units.inchesToMeters(158.34),
                        Units.inchesToMeters(144.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    10,
                    new Pose3d(
                        Units.inchesToMeters(492.88),
                        Units.inchesToMeters(158.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    11,
                new Pose3d(
                        Units.inchesToMeters(483.11),
                        Units.inchesToMeters(182.60),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(90))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    12,
                    new Pose3d(
                        Units.inchesToMeters(470.59),
                        Units.inchesToMeters(292.31),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    13,
                    new Pose3d(
                        Units.inchesToMeters(650.92),
                        Units.inchesToMeters(291.47),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    14,
                    new Pose3d(
                        Units.inchesToMeters(650.92),
                        Units.inchesToMeters(274.47),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    15,
                    new Pose3d(
                        Units.inchesToMeters(650.90),
                        Units.inchesToMeters(170.22),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    16,
                    new Pose3d(
                        Units.inchesToMeters(650.90),
                        Units.inchesToMeters(153.22),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                        
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    17, 
                    new Pose3d(
                        Units.inchesToMeters(183.59),
                        Units.inchesToMeters(25.37),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    18, 
                    new Pose3d(
                        Units.inchesToMeters(182.11),
                        Units.inchesToMeters(135.09),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(270))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    19, 
                    new Pose3d(
                        Units.inchesToMeters(205.87),
                        Units.inchesToMeters(144.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    20, 
                    new Pose3d(
                        Units.inchesToMeters(205.87),
                        Units.inchesToMeters(158.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    21, 
                    new Pose3d(
                        Units.inchesToMeters(182.11),
                        Units.inchesToMeters(182.60),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(90))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    22, 
                    new Pose3d(
                        Units.inchesToMeters(183.59),
                        Units.inchesToMeters(292.31),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    23, 
                    new Pose3d(
                        Units.inchesToMeters(180.64),
                        Units.inchesToMeters(292.31),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    24, 
                    new Pose3d(
                        Units.inchesToMeters(168.11),
                        Units.inchesToMeters(182.60),
                        Units.inchesToMeters(144.24),
                        new Rotation3d(0, 0, Units.degreesToRadians(90))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    25, 
                    new Pose3d(
                        Units.inchesToMeters(158.34),
                        Units.inchesToMeters(172.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    26, 
                    new Pose3d(
                        Units.inchesToMeters(158.34),
                        Units.inchesToMeters(158.84),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    27, 
                    new Pose3d(
                        Units.inchesToMeters(168.11),
                        Units.inchesToMeters(135.09),
                        Units.inchesToMeters(44.25),
                        new Rotation3d(0, 0, Units.degreesToRadians(270))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    28, 
                    new Pose3d(
                        Units.inchesToMeters(180.64),
                        Units.inchesToMeters(25.37),
                        Units.inchesToMeters(35.00),
                        new Rotation3d(0, 0, Units.degreesToRadians(180))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    29, 
                    new Pose3d(
                        Units.inchesToMeters(0.30),
                        Units.inchesToMeters(26.22),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    30, 
                    new Pose3d(
                        Units.inchesToMeters(0.30),
                        Units.inchesToMeters(43.22),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    31, 
                    new Pose3d(
                        Units.inchesToMeters(0.32),
                        Units.inchesToMeters(147.47),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                APRIL_TAG_POSE.add(new AprilTag(
                    32, 
                    new Pose3d(
                        Units.inchesToMeters(0.32),
                        Units.inchesToMeters(164.47),
                        Units.inchesToMeters(21.75),
                        new Rotation3d(0, 0, Units.degreesToRadians(0))
                    )
                ));

                return APRIL_TAG_POSE;
        }

            public static List<AprilTag> ANDYMARK_APRIL_TAGS() {
                
                List<AprilTag> APRIL_TAG_POSE = new ArrayList<>();

                    APRIL_TAG_POSE.add(new AprilTag(
                        1,
                        new Pose3d(
                            Units.inchesToMeters(467.08),
                            Units.inchesToMeters(291.79),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    )
                    );
                    APRIL_TAG_POSE.add(new AprilTag(
                        2,
                        new Pose3d(
                            Units.inchesToMeters(468.56),
                            Units.inchesToMeters(182.08),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(90))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        3,
                        new Pose3d(
                            Units.inchesToMeters(444.8),
                            Units.inchesToMeters(172.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        4,
                        new Pose3d(
                            Units.inchesToMeters(444.8),
                            Units.inchesToMeters(172.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        5,
                        new Pose3d(
                            Units.inchesToMeters(468.56),
                            Units.inchesToMeters(134.56),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(270))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        6,
                        new Pose3d(
                            Units.inchesToMeters(467.08),
                            Units.inchesToMeters(24.85),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        7,
                        new Pose3d(
                            Units.inchesToMeters(470.03),
                            Units.inchesToMeters(24.85),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        8,
                        new Pose3d(
                            Units.inchesToMeters(482.56),
                            Units.inchesToMeters(134.56),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(270))
                        )
                    ));
                    
                    APRIL_TAG_POSE.add(new AprilTag(
                        9,
                        new Pose3d(
                            Units.inchesToMeters(492.33),
                            Units.inchesToMeters(144.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        10,
                        new Pose3d(
                            Units.inchesToMeters(492.33),
                            Units.inchesToMeters(158.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        11,
                    new Pose3d(
                            Units.inchesToMeters(482.56),
                            Units.inchesToMeters(182.08),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(90))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        12,
                        new Pose3d(
                            Units.inchesToMeters(470.03),
                            Units.inchesToMeters(291.79),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        13,
                        new Pose3d(
                            Units.inchesToMeters(649.58),
                            Units.inchesToMeters(291.02),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        14,
                        new Pose3d(
                            Units.inchesToMeters(649.58),
                            Units.inchesToMeters(274.02),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        15,
                        new Pose3d(
                            Units.inchesToMeters(649.57),
                            Units.inchesToMeters(169.78),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        16,
                        new Pose3d(
                            Units.inchesToMeters(649.57),
                            Units.inchesToMeters(152.78),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                            
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        17, 
                        new Pose3d(
                            Units.inchesToMeters(183.03),
                            Units.inchesToMeters(24.85),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        18, 
                        new Pose3d(
                            Units.inchesToMeters(181.56),
                            Units.inchesToMeters(134.56),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(270))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        19, 
                        new Pose3d(
                            Units.inchesToMeters(205.32),
                            Units.inchesToMeters(144.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        20, 
                        new Pose3d(
                            Units.inchesToMeters(205.32),
                            Units.inchesToMeters(158.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        21, 
                        new Pose3d(
                            Units.inchesToMeters(181.56),
                            Units.inchesToMeters(182.08),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(90))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        22, 
                        new Pose3d(
                            Units.inchesToMeters(183.03),
                            Units.inchesToMeters(291.79),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        23, 
                        new Pose3d(
                            Units.inchesToMeters(180.08),
                            Units.inchesToMeters(291.79),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        24, 
                        new Pose3d(
                            Units.inchesToMeters(167.56),
                            Units.inchesToMeters(182.08),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(90))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        25, 
                        new Pose3d(
                            Units.inchesToMeters(157.79),
                            Units.inchesToMeters(172.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        26, 
                        new Pose3d(
                            Units.inchesToMeters(157.79),
                            Units.inchesToMeters(158.32),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        27, 
                        new Pose3d(
                            Units.inchesToMeters(167.56),
                            Units.inchesToMeters(134.56),
                            Units.inchesToMeters(44.25),
                            new Rotation3d(0, 0, Units.degreesToRadians(270))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        28, 
                        new Pose3d(
                            Units.inchesToMeters(180.08),
                            Units.inchesToMeters(24.85),
                            Units.inchesToMeters(35.00),
                            new Rotation3d(0, 0, Units.degreesToRadians(180))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        29, 
                        new Pose3d(
                            Units.inchesToMeters(0.54),
                            Units.inchesToMeters(25.62),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        30, 
                        new Pose3d(
                            Units.inchesToMeters(0.54),
                            Units.inchesToMeters(42.62),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        31, 
                        new Pose3d(
                            Units.inchesToMeters(0.55),
                            Units.inchesToMeters(146.86),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    APRIL_TAG_POSE.add(new AprilTag(
                        32, 
                        new Pose3d(
                            Units.inchesToMeters(0.55),
                            Units.inchesToMeters(163.86),
                            Units.inchesToMeters(21.75),
                            new Rotation3d(0, 0, Units.degreesToRadians(0))
                        )
                    ));

                    return APRIL_TAG_POSE;
            }
        }
}
