package org.firstinspires.ftc.teamcode.pedro.teleop.constants;

import com.acmerobotics.dashboard.config.Config;

/**
 * Shared tunables for teleop subsystems.
 * Edit here (or via FTC Dashboard) — do not re-declare these values in OpModes.
 */
@Config
public class Constants {

    // ---- Drive ----
    public static double DRIVE_POWER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double TURN_MULTIPLIER = 0.7;

    // ---- Goal heading align (hold Y) ----
    /** Field midline Y (inches): below → audience goal, above → scoring goal. */
    public static double FIELD_MID_Y = 72.0;
    public static double HEADING_ALIGN_KP = 0.025;
    public static double HEADING_ALIGN_MAX = 0.7;
    public static double HEADING_ALIGN_DEADBAND_DEG = 2.0;
    /** +1 / -1 if closed-loop turn is mirrored vs stick turn. */
    public static double HEADING_ALIGN_SIGN = -1.0;

    // ---- Intake ----
    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_TRIGGER_DEADZONE = 0.1;

    // ---- Transfer ----
    public static double TRANSFER_SHOOT_POWER = 1.0;
    public static double TRANSFER_REVERSE_POWER = 1.0;

    // ---- Flower flap ----
    public static double FLOWER_FLAP_UP = 0.0;
    public static double FLOWER_FLAP_DOWN = 0.45;
    public static double FLOWER_FLAP_TOLERANCE = 0.05;

    // ---- Shooter (bang-bang) ----
    public static double SHOOTER_TARGET_VELOCITY = 1635;
    public static double SHOOTER_HYSTERESIS = 0;
    public static double SHOOTER_ON_POWER = 1.0;
    public static double SHOOTER_BURST_OFFSET = 40.0;
    public static double SHOOTER_TARGET_STEP = 25;
    public static double SHOOTER_HYSTERESIS_STEP = 5;

    public static double SHOOTER_VOLTAGE_READ_SEC = 0.04;
    public static double SHOOTER_VOLTAGE_TAU_SEC = 0.10;

    public static double SHOOTER_SPEED_SMOOTH_SEC = 0.05;
    public static double SHOOTER_READY_TOL = 0.015;
    public static double SHOOTER_READY_SEC = 0.06;

    public static double SHOOTER_SHOT_DROP = 0.03;
    public static double SHOOTER_SHOT_WINDOW_SEC = 0.15;
    public static double SHOOTER_SHOT_REARM = 0.012;
    public static double SHOOTER_SHOT_WATCH_AFTER_FEED_SEC = 0.3;
    public static double SHOOTER_BURST_GAP_SEC = 1.0;

    // ---- Turret (dual positional servos; 0.5 = forward) ----
    // Axon MAX: 255° over 0..1; gearing 1.02 → 260.1° turret. Limits 0.2..0.8 ≈ ±78°.
    public static final double TURRET_SERVO_RANGE_DEG = 255.0;
    public static final double TURRET_GEAR_RATIO = 1.02;
    public static double TURRET_DEGREE_TO_SERVO = 1.0 / (TURRET_SERVO_RANGE_DEG * TURRET_GEAR_RATIO);
    public static double TURRET_MIN_ANGLE = -0.5 / TURRET_DEGREE_TO_SERVO;
    public static double TURRET_MAX_ANGLE = 0.5 / TURRET_DEGREE_TO_SERVO;
    public static double TURRET_POS_AT_MIN_ANGLE = 1.0;
    public static double TURRET_POS_AT_MAX_ANGLE = 0.0;
    public static double TURRET_OFFSET = 0.0;
    public static double TURRET_POSITION_OFFSET = 0.0;
    public static double TURRET_CENTER = 0.5;
    public static double TURRET_MIN = 0.2;
    public static double TURRET_MAX = 0.8;
    public static double TURRET_STEP = 0.005;
    public static double TURRET_MAX_STEP_POS = 0.02;
    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    // ---- Start pose / goal (field inches) ----
    public static double GOAL_X = 58.5;
    public static double GOAL_Y = 58.0;
    public static double START_X = 12.0;
    public static double START_Y = 96.0;
    public static double START_HEADING_DEG = 90.0;

    public static double RED_GOAL_X = 58.5;
    public static double BLUE_GOAL_X = 85.5;
    public static double AUDIENCE_GOAL_Y = 58.0;
    public static double SCORING_GOAL_Y = 86.0;
    public static double RED_GOAL_Y = AUDIENCE_GOAL_Y;
    public static double BLUE_GOAL_Y = AUDIENCE_GOAL_Y;

    /** BIOBUZZ teleop default start (post-auto park). */
    public static double RED_TELEOP_START_X = 12.0;
    public static double RED_TELEOP_START_Y = 96.0;
    public static double RED_TELEOP_START_HEADING_DEG = 90.0;
    public static double BLUE_TELEOP_START_X = 132.0;
    public static double BLUE_TELEOP_START_Y = 48.0;
    public static double BLUE_TELEOP_START_HEADING_DEG = 270.0;

    /** BIOBUZZ teleop Back/Share corner reset. Blue = 144 − red. */
    public static double RED_TELEOP_RESET_X = 6.25;
    public static double RED_TELEOP_RESET_Y = 10.5;
    public static double RED_TELEOP_RESET_HEADING_DEG = 270.0;
    public static double BLUE_TELEOP_RESET_X = 144.0 - 6.25;
    public static double BLUE_TELEOP_RESET_Y = 144.0 - 10.5;
    public static double BLUE_TELEOP_RESET_HEADING_DEG = 90.0;

    /** LimelightAutoAim near/far wall starts. */
    public static double RED_START_NEAR_X = 60.0;
    public static double RED_START_NEAR_Y = 8.0;
    public static double RED_START_NEAR_HEADING_DEG = 90.0;
    public static double RED_START_FAR_X = 84.0;
    public static double RED_START_FAR_Y = 136.0;
    public static double RED_START_FAR_HEADING_DEG = 270.0;

    public static double BLUE_START_OFFSET_X = 24.0;
}
