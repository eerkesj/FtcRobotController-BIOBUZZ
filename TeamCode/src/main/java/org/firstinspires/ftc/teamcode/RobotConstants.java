package org.firstinspires.ftc.teamcode;

/**
 * Team 30392 Lion's Spark — BIOBUZZ starter.
 *
 * One place for hardware names, hub ports, and the numbers you tune on the robot.
 * Field poses live in {@link util.FieldWaypoints}. The flywheel distance table lives
 * in {@link util.ShotMap}. Pedro's Pinpoint offsets and path gains live in
 * {@code pedro/Constants.java}.
 *
 * <p>Configuration names below must match the Driver Hub exactly. Ports are the
 * design-doc plan (section 8.1). The names, not the port numbers, are what the
 * code looks up. If a name is missing, init fails with a message that includes it.
 *
 * <pre>
 * Control Hub motors:  0 frontLeft, 1 backLeft, 2 intake, 3 flywheelLeft
 * Control Hub servos:  0 transfer, 1 lift, 2 feed, 3 gate, 4 lip, 5 ledTurret
 * Control Hub I2C:     bus 1 pinpoint, bus 2 colorMouthLeft, bus 3 colorMouthRight
 * Control Hub digital: 0 turretZero
 * Expansion motors:    0 frontRight, 1 backRight, 2 flywheelRight, 3 turret
 * Expansion servos:    0 ledRear, 1 nectarArm (optional), 2 defenseLatch (optional)
 * Expansion I2C:       bus 0 colorStage1, bus 1 colorTurretEntry
 * USB:                 limelight
 * </pre>
 *
 * The four REV color sensors share I2C address 0x52, so each one needs its own bus.
 */
public final class RobotConstants {
    private RobotConstants() {}

    // ---- hardware map names (must match the Driver Hub) ----
    public static final String FRONT_LEFT = "frontLeft";
    public static final String BACK_LEFT = "backLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_RIGHT = "backRight";
    public static final String INTAKE = "intake";
    public static final String FLYWHEEL_LEFT = "flywheelLeft";
    public static final String FLYWHEEL_RIGHT = "flywheelRight";
    public static final String TURRET = "turret";
    public static final String PINPOINT = "pinpoint";
    public static final String COLOR_MOUTH_LEFT = "colorMouthLeft";
    public static final String COLOR_MOUTH_RIGHT = "colorMouthRight";
    public static final String COLOR_STAGE1 = "colorStage1";
    public static final String COLOR_TURRET_ENTRY = "colorTurretEntry";
    public static final String TURRET_ZERO = "turretZero";
    public static final String TRANSFER = "transfer";
    public static final String LIFT = "lift";
    public static final String FEED = "feed";
    public static final String GATE = "gate";
    public static final String LIP = "lip";
    public static final String LED_TURRET = "ledTurret";
    public static final String LED_REAR = "ledRear";
    public static final String LIMELIGHT = "limelight";
    public static final String NECTAR_ARM = "nectarArm";
    public static final String DEFENSE_LATCH = "defenseLatch";

    // ---- drive / Pedro (directions are a starting guess) ----
    /** TODO(robot): flip these on blocks until a positive forward command drives forward. */
    public static final boolean REVERSE_FRONT_LEFT = true;
    public static final boolean REVERSE_BACK_LEFT = true;
    public static final boolean REVERSE_FRONT_RIGHT = false;
    public static final boolean REVERSE_BACK_RIGHT = false;

    /** Stick axis smaller than this is treated as "released". */
    public static final double STICK_DEADBAND = 0.08;

    /**
     * Heading-hold gain while the driver translates and the rotate stick is released.
     * Error is in radians. TODO(tune): raise it until the robot holds a heading
     * without oscillating. This is intentionally gentle.
     */
    public static final double HEADING_HOLD_KP = 0.8;
    public static final double HEADING_HOLD_MAX_POWER = 0.35;

    /**
     * Stage A (left bumper): turret stays locked and the ROBOT turns toward the
     * Limelight target. Gain is power per degree of horizontal offset.
     * TODO(tune). The AprilTag drive sample used about 0.02 as a starting point.
     */
    public static final double STAGE_A_TURN_KP = 0.02;
    public static final double STAGE_A_MAX_TURN = 0.35;

    /**
     * If the robot drives along a path facing the wrong way, set this true.
     * Pedro 3.0.2 had a report (issue 181) that {@code Path.linear(start, end)}
     * ran the heading backwards. The official docs still say {@code linear(start, end)}.
     */
    public static final boolean SWAP_PATH_HEADING_ENDS = false;

    // ---- flywheel (underhand, two Spikes on one shaft) ----
    /** TODO(robot): confirm on the bench. The right motor is reversed so both sides pull the same way. */
    public static final boolean REVERSE_RIGHT_FLYWHEEL = true;

    /**
     * Spike encoder counts per shaft revolution, from the vendor page.
     * TODO(robot): verify. Turn the wheel 10 turns by hand and divide the tick change by 10.
     */
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;

    /**
     * Starting velocity PIDF. P = 20 and F = 11.7 are the design doc's calculated
     * guesses for a 6,000 rpm, 28-tick Spike (F ≈ 32767 / 2800 ticks per second).
     * Brogan Pratt's flywheel tutorial starts at P = 265, F = 14.1 on a different motor.
     * TODO(tune): use that tutorial's D-pad method. These are not a measured tune.
     * F is scaled by 12 / battery volts each loop.
     */
    public static final double FLYWHEEL_P = 20.0;
    public static final double FLYWHEEL_F = 11.7;

    /** Fire only after RPM has stayed inside this fraction of the target. Design goal: 2% for 100 ms. */
    public static final double FLYWHEEL_RPM_BAND = 0.02;
    public static final double FLYWHEEL_BAND_MS = 100.0;
    public static final double RPM_TRIM_STEP = 50.0;

    /**
     * TODO(servo): gate positions, 0.0 to 1.0. The design note used 0.0 closed and
     * 0.35 open as placeholders. Measure yours and write them here.
     */
    public static final double GATE_CLOSED = 0.0;
    public static final double GATE_OPEN = 0.35;
    /** TODO(tune): long enough for one ball, short enough that a second ball stays behind the gate. */
    public static final double GATE_OPEN_SECONDS = 0.35;
    public static final double GATE_RESET_SECONDS = 0.20;
    /** TODO(servo): lip position used when the distance map is not running. */
    public static final double LIP_STOW = 0.5;
    /** TODO(tune): feed-roller power while the gate is open. */
    public static final double FEED_POWER = 0.8;

    /**
     * Safety so an auto shoot state ends even if the wheel never reaches the band.
     * TODO(tune): longer than a real 4-ball burst (the design goal is about 1.6 s)
     * and short enough that a missed shot does not burn the whole auto.
     */
    public static final double SHOOT_TIMEOUT_SECONDS = 4.0;

    /**
     * Extra fire condition from the design: only shoot when the robot is slower
     * than this, in inches per second. Left OFF until the Pinpoint offsets are
     * measured, because an untuned localizer reports a noisy speed and would
     * block every shot. Set REQUIRE_ROBOT_SLOW true after that tune.
     */
    public static final boolean REQUIRE_ROBOT_SLOW = false;
    public static final double SHOOT_MAX_SPEED_IN_PER_SEC = 2.0;

    /** The turret must be on target before the gate opens. Set false only for a bench test of the wheel. */
    public static final boolean REQUIRE_TURRET_ON_TARGET = true;

    /**
     * TODO(shot): optional teleop distance, in inches, used only when the Limelight
     * distance formula is still disabled (camera and target heights are 0).
     * 0 means "do not spin the wheel from the map; the D-pad trim still works."
     */
    public static final double BENCH_SHOT_DISTANCE_IN = 0.0;

    // ---- turret ----
    /** TODO(robot): flip if a positive power turns the turret the wrong way. */
    public static final boolean REVERSE_TURRET = false;
    /**
     * TODO(robot): +1 or -1. Homing drives this direction until the zero switch trips.
     * Use the stick-button home in TeleOp and flip this if it drives away from the magnet.
     */
    public static final double TURRET_HOME_SIGN = 1.0;
    public static final double TURRET_HOME_POWER = 0.15;
    public static final double TURRET_HOME_TIMEOUT_SECONDS = 1.5;
    /**
     * TODO(robot): read the digital channel with a magnet on it and write the value
     * {@code getState()} returns when the switch is tripped. Many magnetic switches
     * read false when the magnet is present.
     */
    public static final boolean TURRET_ZERO_PRESSED_STATE = false;

    /**
     * Pratt's turret tutorial gains, per degree of horizontal offset: kP 0.014, kD 0.000001.
     * TODO(tune): they were not tuned on this turret, this motor, or this Limelight.
     * Power stays at {@link #TURRET_MAX_POWER_UNTUNED} until you set TURRET_GAINS_TUNED.
     */
    public static final double TURRET_KP = 0.014;
    public static final double TURRET_KD = 0.000001;
    public static final boolean TURRET_GAINS_TUNED = false;
    public static final double TURRET_MAX_POWER_UNTUNED = 0.25;
    public static final double TURRET_MAX_POWER_TUNED = 0.6;
    /** Inside this many degrees, the vision PID commands zero power. Pratt's tutorial used 0.2. */
    public static final double TURRET_DEADBAND_DEG = 0.2;
    /** "On target" for the fire gate. The design asked for about 1.5 degrees. */
    public static final double TURRET_ON_TARGET_DEG = 1.5;
    public static final double TURRET_TRIM_STEP_DEG = 1.0;

    /**
     * TODO(robot): ticks of the turret encoder per degree of turret rotation.
     * 0 disables encoder soft limits and encoder hold. The design doc guessed
     * ~8.5 from gear ratios that were not verified. Do not type 8.5 here until
     * you turn the turret 90 degrees against a protractor and divide.
     */
    public static final double TURRET_TICKS_PER_DEGREE = 0.0;
    /**
     * Software limit, in degrees either side of the zero switch.
     * The planned physical hard stop is about +/-170 deg (340 deg of travel) and
     * was not on the robot when this was written. 160 sits inside that plan.
     * TODO(robot): measure the real stop and set this number inside it.
     * Soft limits do nothing until TURRET_TICKS_PER_DEGREE is measured.
     */
    public static final double TURRET_SOFT_LIMIT_DEG = 160.0;
    /** Hold-last-position gain, power per encoder tick, used after the target disappears. */
    public static final double TURRET_HOLD_KP = 0.01;
    /** TODO(vision): Limelight pipeline index for the AprilTag aim pipeline. */
    public static final int LIMELIGHT_PIPELINE = 0;
    /**
     * TODO(vision): AprilTag id of the hive target we aim at.
     * -1 means "use the target the Limelight is already tracking" ({@code getTx()}).
     * The tag id was not verified. Do not guess one.
     */
    public static final int HIVE_TAG_ID = -1;

    /**
     * Distance-from-ty is disabled while either height is 0.
     * TODO(vision): measure the Limelight lens height and the real hive opening.
     * The design doc's cell height (about 53-66 in) was not checked against the manual.
     */
    public static final double CAMERA_HEIGHT_IN = 0.0;
    public static final double TARGET_HEIGHT_IN = 0.0;
    public static final double CAMERA_PITCH_DEG = 0.0;

    /** Set true only after the zero-switch polarity and home direction are confirmed. */
    public static final boolean HOME_TURRET_AT_AUTO_START = false;

    // ---- intake / G407 / G408 ----
    /** TODO(robot): flip if the intake sucks when the driver asks it to spit. */
    public static final boolean REVERSE_INTAKE = false;
    public static final int MAX_BALLS = 4;
    /** Balls already in the robot at the start of auto. Change this if the preload is not 4. */
    public static final int AUTO_PRELOAD_COUNT = 4;
    /** TODO(tune): REV color sensor gain. Higher sees farther and also sees more noise. */
    public static final float COLOR_GAIN = 2.0f;
    /**
     * TODO(tune): a ball is "there" when normalized alpha or the brightest channel
     * exceeds these. Watch telemetry with a pollen and with an empty mouth, then set
     * the number between those two readings.
     */
    public static final double BALL_PRESENT_ALPHA = 0.05;
    public static final double BALL_PRESENT_VALUE = 0.08;
    /**
     * TODO(tune): hue limits from the design note. Calibrate under event lighting
     * with a real red nectar, a real blue nectar, and a pollen.
     * Red wraps around 0 degrees. Blue is a narrow band on purpose so pollen is
     * less likely to be called nectar; widen it if blue nectar is missed.
     */
    public static final float MIN_COLOR_SATURATION = 0.5f;
    public static final float RED_HUE_MAX = 20f;
    public static final float RED_HUE_WRAP = 340f;
    public static final float BLUE_HUE_MIN = 200f;
    public static final float BLUE_HUE_MAX = 250f;

    public static final double TRANSFER_POWER = 0.8;
    public static final double LIFT_POWER = 0.8;
    /** Reverse power used to spit an opposing nectar back out. The design sketch used 0.4. */
    public static final double REJECT_POWER = 0.4;

    // ---- match clock (opmode clock, which starts when you press Play) ----
    /** TeleOp length used for the endgame reminders. This is not the field timer. */
    public static final double TELEOP_PERIOD_SECONDS = 120.0;
    /** G410: nectar may go into a flower only in the last 60 seconds. */
    public static final double FLOWER_WINDOW_SECONDS_LEFT = 60.0;
    public static final double PARK_REMINDER_SECONDS_LEFT = 15.0;
    /** Reminder rumble when the driver is pushing and the robot is barely moving. Not a contact sensor. */
    public static final double PIN_REMINDER_SECONDS = 2.0;

    // ---- optional mechanisms, off until the hardware is on the robot ----
    public static final boolean ENABLE_NECTAR_PLACER = false;
    public static final boolean ENABLE_DEFENSE_LATCH = false;
    /**
     * TODO(servo): both values are 0 so enabling the flag without measuring
     * does not move the servo. Write the stow and place positions you measured.
     */
    public static final double NECTAR_STOW = 0.0;
    public static final double NECTAR_PLACE = 0.0;
    public static final double DEFENSE_HOLD = 0.0;
    public static final double DEFENSE_RELEASE = 0.0;

    // ---- goBILDA RGB pucks ----
    /**
     * TODO(leds): replace every value with goBILDA's PWM color chart for the RGB
     * indicator (servo position 0.0-1.0). The numbers below are spaced by 0.10 so
     * a servo tester shows that the code is changing the command. They are not colors.
     * Intended meaning, once the chart is pasted: turret puck is green when the shot
     * is ready, yellow while aiming or spinning, red when blocked, flashing red on a
     * rejected nectar. Rear puck shows the ball count.
     */
    public static final double LED_OFF = 0.00;
    public static final double LED_RED = 0.10;
    public static final double LED_YELLOW = 0.20;
    public static final double LED_GREEN = 0.30;
    public static final double LED_BLUE = 0.40;
    public static final double LED_PURPLE = 0.50;
    public static final double LED_WHITE = 0.60;
}
