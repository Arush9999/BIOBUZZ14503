package org.firstinspires.ftc.teamcode.pedro.teleop.constants;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants {

    public static double DRIVE_POWER = 1.0;
    public static double STRAFE_MULTIPLIER = 1.1;
    public static double TURN_MULTIPLIER = 0.7;

    /** Below this Y uses the audience goal; above uses the scoring goal. */
    public static double FIELD_MID_Y = 72.0;
    public static double HEADING_ALIGN_KP = 0.025;
    public static double HEADING_ALIGN_MAX = 0.7;
    public static double HEADING_ALIGN_DEADBAND_DEG = 2.0;
    /** Flip if closed-loop turn is mirrored vs stick turn. */
    public static double HEADING_ALIGN_SIGN = -1.0;

    public static double INTAKE_POWER = 1.0;
    public static double INTAKE_TRIGGER_DEADZONE = 0.1;

    public static double TRANSFER_SHOOT_POWER = 1.0;
    public static double TRANSFER_REVERSE_POWER = 1.0;

    public static double FLOWER_FLAP_UP = 0.0;
    public static double FLOWER_FLAP_DOWN = 0.45;
    public static double FLOWER_FLAP_TOLERANCE = 0.05;

    public static double SHOOTER_TARGET_VELOCITY = 1530;
    public static double SHOOTER_HYSTERESIS = 0;
    public static double SHOOTER_ON_POWER = 1.0;
    public static double SHOOTER_BURST_OFFSET = 40.0;

    public static double SHOOTER_SPEED_SMOOTH_SEC = 0.05;
    public static double SHOOTER_READY_TOL = 0.015;
    public static double SHOOTER_READY_SEC = 0.06;

    public static double MELON_ON_POWER = 1.0;

    public static double TURRET_OFFSET = 0.0;
    public static double TURRET_POSITION_OFFSET = 0.0;
    /** Forward. 180° clockwise from here is {@link #TURRET_MIN}. */
    public static double TURRET_CENTER = 0.65;
    /** 180° clockwise from center. */
    public static double TURRET_MIN = 0.1;
    /** 90° counterclockwise from center. Same scale as center → 180° CW. */
    public static double TURRET_MAX = 0.925;
    public static double TURRET_STEP = 0.005;
    public static double TURRET_MAX_STEP_POS = 0.06;
    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    /** Travel is 90° CCW through 180° CW. Negative angle is CCW. */
    public static double turretMinAngle() {
        return -90.0;
    }

    public static double turretMaxAngle() {
        return 180.0;
    }

    /** Servo units per degree. 0.65 → 0.1 is 180° clockwise. */
    public static double turretServoPerDegree() {
        return (TURRET_CENTER - TURRET_MIN) / 180.0;
    }

    /**
     * Linear map from center 0.65.
     * Negative angle is CCW toward 0.925. Positive angle is CW toward 0.1.
     */
    public static double angleToServo(double angleDeg) {
        double angle = angleDeg;
        if (angle < turretMinAngle()) {
            angle = turretMinAngle();
        } else if (angle > turretMaxAngle()) {
            angle = turretMaxAngle();
        }
        return TURRET_CENTER - angle * turretServoPerDegree();
    }

    public static double servoToAngle(double pos) {
        double position = pos;
        if (position > TURRET_MAX) {
            position = TURRET_MAX;
        } else if (position < TURRET_MIN) {
            position = TURRET_MIN;
        }
        return (TURRET_CENTER - position) / turretServoPerDegree();
    }

    public static double GOAL_X = 59.25;
    public static double GOAL_Y = 56.24;
    public static double START_X = 12.0;
    public static double START_Y = 96.0;
    public static double START_HEADING_DEG = 90.0;

    /**
     * Pedro XY of the upright CELL opening center.
     * Manual: hive at field center, 25.5 in hive CTC, 30° tilt.
     * CAD mouth plane + opening Z midpoint, converted into 0–144 Pedro inches.
     */
    public static double RED_GOAL_X = 59.25;
    public static double BLUE_GOAL_X = 84.75;
    public static double AUDIENCE_GOAL_Y = 56.24;
    public static double SCORING_GOAL_Y = 87.76;

    public static double RED_TELEOP_START_X = 12.0;
    public static double RED_TELEOP_START_Y = 96.0;
    public static double RED_TELEOP_START_HEADING_DEG = 90.0;
    public static double BLUE_TELEOP_START_X = 132.0;
    public static double BLUE_TELEOP_START_Y = 48.0;
    public static double BLUE_TELEOP_START_HEADING_DEG = 270.0;

    public static double RED_TELEOP_RESET_X = 6.25;
    public static double RED_TELEOP_RESET_Y = 10.5;
    public static double RED_TELEOP_RESET_HEADING_DEG = 270.0;
    public static double BLUE_TELEOP_RESET_X = 144.0 - 6.25;
    public static double BLUE_TELEOP_RESET_Y = 144.0 - 10.5;
    public static double BLUE_TELEOP_RESET_HEADING_DEG = 90.0;

    /** Camera mount: inches forward of robot center (robot frame). */
    public static double CAMERA_FORWARD_IN = 0.0;
    /** Camera mount: inches to the right of robot center (robot frame). */
    public static double CAMERA_RIGHT_IN = 0.0;

    // ---- Pose Kalman (Arducam hive tags + Pedro odometry) ----
    public static boolean POSE_FUSION_ENABLED = true;
    public static double KF_P0 = 25.0;
    public static double KF_P_MAX = 400.0;
    public static double KF_Q_PER_SEC = 4.0;
    public static double KF_Q_PER_IN = 0.05;
    public static double KF_R_3PLUS = 4.0;
    public static double KF_R_2 = 12.0;
    public static double KF_R_1 = 36.0;
    public static double KF_GATE_SIGMAS = 3.0;
    public static double KF_GATE_MIN_IN = 8.0;
    public static double KF_MAX_JUMP_IN = 30.0;
    public static double KF_MAX_SPEED_IN_S = 48.0;
    public static int KF_REJECT_RESET_FRAMES = 4;
    public static double KF_P_RESET = 4.0;
    public static int KF_MIN_TAGS = 1;
}
