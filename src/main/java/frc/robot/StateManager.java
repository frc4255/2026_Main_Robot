package frc.robot;

public class StateManager {
    public enum RobotStateMachine {
        NORMAL,
        SHOOTING,
        SHUTTLE,
        DEFENSE
    }

    private RobotStateMachine currentState = RobotStateMachine.NORMAL;

    public StateManager() {
    }

    public RobotStateMachine getCurrentState() {
        return currentState;
    }

    public void setRobotState(RobotStateMachine newState) {
        currentState = newState;
    }
}