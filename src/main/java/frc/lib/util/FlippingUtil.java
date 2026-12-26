package frc.lib.util;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.FieldLayout;

public class FlippingUtil {
  private FlippingUtil() {}
    
  /**
   * Mirror a blue-reference field position onto the red side by flipping only X.
   * Y stays unchanged so field-relative logic remains alliance-independent.
   */
  public static Translation2d flipFieldPosition(Translation2d pos) {
    return new Translation2d(FieldLayout.FIELD_LENGTH - pos.getX(), pos.getY());
  }

  /**
   * Mirror a field rotation across the field's X mirror line.
   */
  public static Rotation2d flipFieldRotation(Rotation2d rotation) {
    return new Rotation2d(-rotation.getCos(), rotation.getSin());
  }

  /**
   * Mirror a blue-reference field pose onto the red side by flipping X.
   */
  public static Pose2d flipFieldPose(Pose2d pose) {
    return new Pose2d(
        flipFieldPosition(pose.getTranslation()), flipFieldRotation(pose.getRotation()));
  }

  /** Returns true when Driver Station reports red alliance. */
  public static boolean isRedAlliance() {
    return DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
  }

  /** Returns the alliance-correct translation from a blue-reference input. */
  public static Translation2d applyForAlliance(Translation2d bluePosition) {
    return isRedAlliance() ? flipFieldPosition(bluePosition) : bluePosition;
  }

  /** Returns the alliance-correct pose from a blue-reference input. */
  public static Pose2d applyForAlliance(Pose2d bluePose) {
    return isRedAlliance() ? flipFieldPose(bluePose) : bluePose;
  }

  public static double flipX(double pose) {
    return FieldLayout.FIELD_LENGTH - pose;
  }

  public static double flipY(double pose) {
    return FieldLayout.FIELD_WIDTH - pose;
  }
}
