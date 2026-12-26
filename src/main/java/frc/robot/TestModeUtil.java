package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;

/** Helper for detecting when the robot is in real-hardware Test mode. */
public final class TestModeUtil {
    private TestModeUtil() {}

    public static boolean isRealTest() {
        return RobotBase.isReal() && DriverStation.isTest();
    }
}
