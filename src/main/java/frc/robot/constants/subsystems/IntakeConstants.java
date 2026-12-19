package frc.robot.constants.subsystems;

public final class IntakeConstants {
    /* All constants here are guesses and estimates */

    // Motor
    public static final int DEVICE_ID = 2;
    public static final double MOI = 0.01;
    public static final double GEAR_RATIO = 5.0;
    public static final double STATOR_CURRENT_LIMIT = 60.0;
    public static final double SUPPLY_CURRENT_LIMIT = 40.0;
    public static final double SUPPLY_CURRENT_LOWER_LIMIT = 30.0;
    public static final double SUPPLY_CURRENT_LOWER_TIME = 1.0;
    public static final double INTAKE_VOLTS = 8.0;
    public static final double EJECT_VOLTS = -8.0;
    public static final double HOLD_VOLTS = 1.0;

    // Beam break sensor
    public static final int BEAM_BREAK_CHANNEL = 1;
    public static final double BEAM_BREAK_DEBOUNCE_SECONDS = 0.15;
    public static final boolean BEAM_BREAK_FALSE_WHEN_BROKEN = true;
}
