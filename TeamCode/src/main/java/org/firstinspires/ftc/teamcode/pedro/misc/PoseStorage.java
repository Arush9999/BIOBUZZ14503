package org.firstinspires.ftc.teamcode.pedro.misc;

import com.pedropathing.math.Pose;

/**
 * Carries the robot's field pose (and alliance) from Autonomous into TeleOp.
 *
 * Starting TeleOp from where autonomous really ended (a red auto ends near (12,96), a blue one
 * near (132,48)) keeps the turret's odometry aim correct from the first loop. Without it TeleOp
 * would start from the fixed near/far start constants and the aim would be off by tens of
 * degrees.
 *
 * How it is used:
 *  - Every Autonomous OpMode calls {@link #save} each loop and again in stop(), so the last known
 *    pose is kept even if auto is cut short.
 *  - TeleOp.init() calls {@link #isFreshFor} and, if true, starts from the saved pose instead of
 *    the start constants. The D-pad near/far select in init_loop still overrides it.
 *
 * Static state survives between OpModes in the same app process. A saved pose therefore expires
 * after {@link #MAX_AGE_MS} so a pose from an earlier practice run is never reused by mistake,
 * and it is only used for the SAME alliance it was saved for.
 *
 * Coordinate frame: the saved pose is in the AUTO'S frame. Blue autos are an exact 180-degree
 * rotation of red (x' = 144 - x, y' = 144 - y, heading + 180), so the blue goal in that frame is
 * the rotated red goal. TeleOp applies that when it uses a handoff (see BIOBUZZ_TeleOp).
 */
public final class PoseStorage {

    /** Auto end -> TeleOp start is seconds in a match; allow a generous window for scrimmages. */
    public static final long MAX_AGE_MS = 5 * 60 * 1000L;

    private static boolean valid = false;
    private static double x;
    private static double y;
    private static double headingDeg;
    private static boolean red = true;
    private static long savedAtMs = 0L;

    private PoseStorage() {}

    /** Call from an Autonomous OpMode every loop and in stop(). */
    public static void save(Pose pose, boolean redAlliance) {
        x = pose.x();
        y = pose.y();
        headingDeg = Math.toDegrees(pose.heading());
        red = redAlliance;
        savedAtMs = System.currentTimeMillis();
        valid = true;
    }

    /** True if a pose for this alliance was saved recently enough to trust. */
    public static boolean isFreshFor(boolean redAlliance) {
        return valid
                && red == redAlliance
                && (System.currentTimeMillis() - savedAtMs) <= MAX_AGE_MS;
    }

    /** Forget the saved pose. */
    public static void clear() {
        valid = false;
    }

    public static double x() { return x; }
    public static double y() { return y; }
    public static double headingDeg() { return headingDeg; }
}
