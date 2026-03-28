package frc.lib.util;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import java.lang.Math;

public class Calculator {
    
    public static double getdistanceFromFieldElement(Supplier<Pose2d> m_pose, Pose2d fieldElement) {
        Pose2d robotPose = m_pose.get(); 
        Pose2d elementPose = FlippingUtil.applyForAlliance(fieldElement);

        return Math.sqrt(
            Math.pow((elementPose.getX() - robotPose.getX()), 2) +
            Math.pow((elementPose.getY() - robotPose.getY()), 2)
        );

    }
}
