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
    /** Below target - hyst → ON_POWER; above target + hyst → coast. */
    public static double SHOOTER_TARGET_VELOCITY = 1635;
    public static double SHOOTER_HYSTERESIS = 0;
    public static double SHOOTER_ON_POWER = 1.0;
    /** Extra ticks/s on target while feeding. */
    public static double SHOOTER_BURST_OFFSET = 40.0;
    /** Dpad U/D target step (teleop / bang-bang tuner). */
    public static double SHOOTER_TARGET_STEP = 25;
    /** Dpad L/R hysteresis step (teleop / bang-bang tuner). */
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

    // ---- Turret (dual positional servos, same command; no wrap) ----
    // Axon MAX servo: 255 deg over its full 0..1 command range. The gearing turns the turret
    // 1.02 deg per servo deg, so the full 0..1 range is 255 * 1.02 = 260.1 deg of turret.
    // 0.5 faces straight forward. The code limits (TURRET_MIN / TURRET_MAX = 0.2 / 0.8) allow
    // +/- 0.3 * 260.1 = +/- 78 deg (156 deg total).
    /** Servo rotation (deg) over the full 0..1 command range. */
    public static final double TURRET_SERVO_RANGE_DEG = 255.0;
    /** Turret degrees per servo degree (gearing). */
    public static final double TURRET_GEAR_RATIO = 1.02;
    /** Servo position units per turret degree: 1 / 260.1. */
    public static double TURRET_DEGREE_TO_SERVO = 1.0 / (TURRET_SERVO_RANGE_DEG * TURRET_GEAR_RATIO);
    /** Turret angle at servo 1.0 / 0.0 (deg), centred on 0.5 = straight forward: +/- 130.05. */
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
    // Hive openings: audience face at Y=58, scoring/opposite-audience face at Y=86.
    // Active GOAL_* is updated by alliance + near/far select.
    /** Active goal / start — updated by alliance + near/far select. */
    public static double GOAL_X = 58.5;
    public static double GOAL_Y = 58.0;
    public static double START_X = 60.0;
    public static double START_Y = 8.0;
    public static double START_HEADING_DEG = 90.0;

    public static double RED_GOAL_X = 58.5;
    public static double BLUE_GOAL_X = 85.5;
    /** Audience-side cell opening (near wall / low Y). */
    public static double AUDIENCE_GOAL_Y = 58.0;
    /** Scoring / opposite-audience cell opening (far wall / high Y). */
    public static double SCORING_GOAL_Y = 86.0;
    public static double RED_GOAL_Y = AUDIENCE_GOAL_Y;
    public static double BLUE_GOAL_Y = AUDIENCE_GOAL_Y;

    /** Red near wall: (60, 8) @ 90°. Far wall: (60, 136) @ 270°. */
    public static double RED_START_NEAR_X = 60.0;
    public static double RED_START_NEAR_Y = 8.0;
    public static double RED_START_NEAR_HEADING_DEG = 90.0;
    public static double RED_START_FAR_X = 60.0;
    public static double RED_START_FAR_Y = 136.0;
    public static double RED_START_FAR_HEADING_DEG = 270.0;

    /** Blue = red + 24 in X (same Y / heading). */
    public static double BLUE_START_OFFSET_X = 24.0;

    // ---- Limelight ↔ Pedro field frame ----
    // Limelight FTC botpose is field-center origin (inches after toUnit).
    // PedroPathing uses corner origin on a 144" field → add 72.
    /** Inches added to Limelight X/Y to reach Pedro corner-origin. */
    public static double LL_FIELD_ORIGIN_OFFSET_IN = 72.0;
    /**
     * Pedro heading (deg) + this = Limelight yaw for {@code updateRobotOrientation}.
     * Default 90: Pedro 90° (+Y) ↔ Limelight 180° (blue right / red left).
     */
    public static double LL_YAW_OFFSET_DEG = 90.0;
    /** Camera mount on robot: inches forward of robot center (robot frame). */
    public static double LL_CAMERA_FORWARD_IN = 0.0;
    /** Camera mount on robot: inches to the right of robot center (robot frame). */
    public static double LL_CAMERA_RIGHT_IN = 0.0;
    /**
     * Prefer BIOBUZZ hive-tag geometry pose (Fig 9-15 offsets from CELL opening)
     * over MegaTag2 botpose when upright alliance tags are visible.
     */
    public static boolean USE_HIVE_TAG_GEOMETRY = true;
    /** Alias used by {@code VisionOdometryFusion}. */
    public static boolean KF_USE_HIVE_TAG_GEOMETRY = true;

    // ---- Pose Kalman (Limelight + Pedro odometry) ----
    public static boolean POSE_FUSION_ENABLED = true;
    /** Initial / reset variance (in²). */
    public static double KF_P0 = 25.0;
    public static double KF_P_MAX = 400.0;
    /** Process noise per second (in²/s) — odometry drift while moving. */
    public static double KF_Q_PER_SEC = 4.0;
    /** Extra process noise per inch traveled (in²/in). */
    public static double KF_Q_PER_IN = 0.05;
    /** Measurement noise by tag count (in²). */
    public static double KF_R_3PLUS = 4.0;
    public static double KF_R_2 = 12.0;
    public static double KF_R_1 = 36.0;
    /** Reject vision if |innovation| exceeds max(this, GATE_SIGMAS·σ). */
    public static double KF_GATE_SIGMAS = 3.0;
    public static double KF_GATE_MIN_IN = 8.0;
    /** Hard reject if vision is farther than this from odometry (inches). */
    public static double KF_MAX_JUMP_IN = 30.0;
    /** Skip vision updates above this translational speed (in/s). */
    public static double KF_MAX_SPEED_IN_S = 12.0;
    /** Consecutive gated rejects before a hard snap to vision. */
    public static int KF_REJECT_RESET_FRAMES = 4;
    public static double KF_P_RESET = 4.0;
    /** Minimum tags in the MegaTag pose to accept an update. */
    public static int KF_MIN_TAGS = 1;
}
