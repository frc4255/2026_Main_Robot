package frc.lib.util;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.FieldLayout;
import frc.lib.util.FlippingUtil;
import java.lang.Math;

public class Calculator {
    
    public static double getdistanceFromFieldElement(Supplier<Pose2d> m_pose, Pose2d fieldElement) {
        Pose2d robotPose = m_pose.get(); 
        Pose2d elementPose;

        if (DriverStation.getAlliance().isPresent()) {
            elementPose = DriverStation.getAlliance().get() == Alliance.Blue ? 
            fieldElement : FlippingUtil.flipFieldPose(fieldElement); //TODO make sure this works
        } else {
            elementPose = new Pose2d();
        }

        return Math.sqrt(
            Math.pow((elementPose.getX() - robotPose.getX()), 2) +
            Math.pow((elementPose.getY() - robotPose.getY()), 2)
        );

    }
}
