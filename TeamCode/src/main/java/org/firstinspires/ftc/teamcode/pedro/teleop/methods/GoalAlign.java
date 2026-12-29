package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

public final class GoalAlign {

    private GoalAlign() {}

    public static double goalX(boolean redAlliance) {
        return redAlliance ? Constants.RED_GOAL_X : Constants.BLUE_GOAL_X;
    }

    /** Audience hive while robot Y is below midfield; scoring hive after crossing Y=72. */
    public static double goalY(double robotY) {
        return robotY < Constants.FIELD_MID_Y
                ? Constants.AUDIENCE_GOAL_Y
                : Constants.SCORING_GOAL_Y;
    }

    public static boolean isAudienceSide(double robotY) {
        return robotY < Constants.FIELD_MID_Y;
    }

    public static void applyActiveGoal(double robotY, boolean redAlliance) {
        double gx = goalX(redAlliance);
        double gy = goalY(robotY);
        Constants.GOAL_X = gx;
        Constants.GOAL_Y = gy;
    }

    public static double headingToGoalDeg(double robotX, double robotY, boolean redAlliance) {
        return Math.toDegrees(Math.atan2(
                goalY(robotY) - robotY,
                goalX(redAlliance) - robotX));
    }

    /**
     * Turn power to face {@code targetHeadingDeg} (field frame).
     * Drivetrain +turn is CW; heading error is CCW-positive → apply {@link Constants#HEADING_ALIGN_SIGN}.
     */
    public static double turnPower(double currentHeadingRad, double targetHeadingDeg) {
        double errorDeg = normalizeDeg(targetHeadingDeg - Math.toDegrees(currentHeadingRad));
        if (Math.abs(errorDeg) <= Constants.HEADING_ALIGN_DEADBAND_DEG) {
            return 0.0;
        }
        return Range.clip(
                errorDeg * Constants.HEADING_ALIGN_KP * Constants.HEADING_ALIGN_SIGN,
                -Constants.HEADING_ALIGN_MAX,
                Constants.HEADING_ALIGN_MAX);
    }

    public static double normalizeDeg(double deg) {
        while (deg > 180.0) {
            deg -= 360.0;
        }
        while (deg < -180.0) {
            deg += 360.0;
        }
        return deg;
    }
}
