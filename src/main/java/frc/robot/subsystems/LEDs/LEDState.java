package frc.robot.subsystems.LEDs;

public enum LEDState {
    /** Disabled, no Driver Station connection — red larson. */
    DISABLED_NO_DS,
    /** Disabled, Driver Station connected — green larson. */
    DISABLED_DS_CONNECTED,
    /** Enabled, idle in alliance zone — green solid. */
    IDLE,
    /** Enabled, intaking — green solid (same as idle, intake is default posture). */
    INTAKING,
    /** Enabled, in alliance zone and shooting — green strobe. */
    ALLIANCE_SHOOTING,
    /** Enabled, in shuttle zone — blue solid. */
    SHUTTLE_ZONE,
    /** Enabled, in shuttle zone and shooting — blue strobe. */
    SHUTTLE_SHOOTING,
    /** Flywheel spinning up, not yet ready. */
    SPINNING_UP,
    /** Flywheel at speed, ready to fire. */
    READY_TO_SHOOT,
    /** Ejecting fuel — red solid. */
    EJECTING,
    /** Intake stowed — dim white. */
    STOWED,
    /** Shuttle override forced — blue solid override. */
    SHUTTLE_MODE,
    /** Autonomous mode — rainbow animation. */
    AUTO,
    /** Low battery / brownout warning — red fast strobe. */
    LOW_BATTERY,
    /** Hardware error / motor fault — red solid. */
    ERROR,
    /** Legacy: generic disabled state. */
    DISABLED,
    /** Legacy: generic shooting state. */
    SHOOTING
}
