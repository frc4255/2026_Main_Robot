package frc.robot;

public class StateManager {
    public enum RobotStateMachine {
        NORMAL,
        SHUTTLE,
        FULLFIELD,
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