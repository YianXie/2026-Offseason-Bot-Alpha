package frc.robot.constants.subsystems;

public final class ElevatorConstants {
    /* All constants here are guesses and estimates */

    /** 3 moving stages including carriage */
    public static final int STAGE_FACTOR = 3;

    /** Assume pulley circumference = 4.0 inches */
    public static final double PULLEY_CIRCUMFERENCE_INCHES = 4.0;

    /** Assume gear ratio = 10.0 (estimates from ReCalc) */
    public static final double GEAR_RATIO = 10.0;

    /* Height limits */
    public static final double MIN_HEIGHT_INCHES = 0.0;
    public static final double MAX_HEIGHT_INCHES = 60.0;

    /** The mass of the carriage in KG */
    public static final double CARRIAGE_MASS_KG = 15.0;

    /* Device IDs */
    public static final int LEADER_DEVICE_ID = 5;
    public static final int FOLLOWER_DEVICE_ID = 6;

    /** Current limits */
    public static final double STATOR_CURRENT_LIMIT = 80.0;
    public static final double SUPPLY_CURRENT_LIMIT = 40.0;

    /**
     * Set the supply limit to 30.0 amps after exceeding SUPPLY_CURRENT_LIMIT for
     * 1.0s
     */
    public static final double SUPPLY_CURRENT_LOWER_LIMIT = 30.0;

    /** If exceeds 1.0 seconds, drop to SUPPLY_CURRENT_LOWER_LIMIT */
    public static final double SUPPLY_CURRENT_LOWER_TIME = 1.0;

    /** Apply 3 volts when manually jogging the elevator */
    public static final double MANUAL_JOG_VOLTS = 3.0;

    /* Feedback & Feedforward */
    public static final double KP = 0.550;
    public static final double KD = 0.0;
    public static final double KA = 0.02;
    public static final double KV = 1.193;
    public static final double KS = 0.0005;
    public static final double KG = 0.6095;

    /* MotionMagic */
    public static final double MOTION_MAGIC_CRUISE_VELOCITY = 6.0;
    public static final double MOTION_MAGIC_ACCELERATION = 20.0;

    /**
     * <code>atGoal()</code> can only be true if the height is within plus-minus
     * this inches away from goal
     */
    public static final double AT_GOAL_TOLERANCE_INCHES = 0.5;

    /** Debounce time required for <code>atGoal()</code> to be true */
    public static final double AT_GOAL_DEBOUNCE_TIME = 0.1;

    /** Timeout for go to state command in seconds */
    public static final double GO_TO_STATE_TIMEOUT_SEC = 2.0;

    /**
     * <code>atGoal()</code> can only be true if the carriage is moving less than or
     * equal to this speed
     */
    public static final double MAX_AT_GOAL_CARRIAGE_SPEED_INCH_PER_SEC = 2.0;

    /** Voltage to apply to the motor when homing */
    public static final double HOMING_VOLTAGE = -0.4;

    /**
     * Minimum carriage velocity in inches/sec required for <code>atHome()</code>
     * to be true
     */
    public static final double MAX_AT_HOME_CARRIAGE_VELOCITY_INCH_PER_SEC = 0.2;

    /** Debounce time required for <code>atHome()</code> to be true */
    public static final double AT_HOME_DEBOUNCE_TIME = 0.2;

    /** Timeout for the home command in seconds */
    public static final double AT_HOME_COMMAND_TIMEOUT_SEC = 6.5;

    /* Mechanism2d */
    public static final double MECH_WIDTH = 30.0;
    public static final double MECH_HEIGHT = 80.0;
    public static final double BASE_CARRIAGE_HEIGHT = 15.0;
}
