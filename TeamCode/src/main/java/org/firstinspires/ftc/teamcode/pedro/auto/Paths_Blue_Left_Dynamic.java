package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;

/**
 * Blue mirror of Paths_Red_Left_Dynamic
 * (Setup / A / B_Setup / B1 / B2).
 * x' = 144 - x, y' = 144 - y, heading' = (heading + 180) % 360.
 */
public class Paths_Blue_Left_Dynamic {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Setup ---
    private final Pose start = poseFactory.of(90.5, 137.5, 0);
    private final Pose d1 = poseFactory.of(90.5, 136, 0);
    private final Pose d2 = poseFactory.of(120, 137.5, 0);
    private final Pose d3 = poseFactory.of(134.5, 137.5, 0);
    private final Pose d4 = poseFactory.of(108, 136, 0);
    private final Pose d2Control = poseFactory.of(90.5, 137.5, 180);
    private final Pose d4Control = poseFactory.of(134.5, 136, 180);

    // --- A (tipped) ---
    private final Pose o1p1 = poseFactory.of(96, 14, 180);
    private final Pose o1p2 = poseFactory.of(96, 24, 270);
    private final Pose o1p3 = poseFactory.of(96, 17, 270);
    private final Pose o1p4 = poseFactory.of(96, 24, 270);
    private final Pose o1p5 = poseFactory.of(96, 14, 180);
    private final Pose o1p6 = poseFactory.of(132, 48, 180);
    private final Pose o1p1Control = poseFactory.of(128, 72, 180);
    private final Pose o1p6Control = poseFactory.of(132, 14, 180);

    // --- B_Setup (not tipped) ---
    private final Pose o2p1 = poseFactory.of(90.5, 136, 0);
    private final Pose o2p2 = poseFactory.of(131, 96, 0);
    private final Pose o2p3 = poseFactory.of(108, 136, 0);
    private final Pose o2p2Control1 = poseFactory.of(108, 132, 180);
    private final Pose o2p2Control2 = poseFactory.of(108, 96, 180);
    private final Pose o2p3Control = poseFactory.of(108, 96, 180);

    // --- B2 (still not tipped) ---
    private final Pose o2ap1 = poseFactory.of(90.5, 136, 0);
    private final Pose o2ap2 = poseFactory.of(132, 48, 0);
    private final Pose o2ap2Control = poseFactory.of(132, 136, 180);

    // --- B1 (tipped after B_Setup) ---
    private final Pose o2bp1 = poseFactory.of(96, 14, 180);
    private final Pose o2bp2 = poseFactory.of(132, 48, 180);
    private final Pose o2bp1Control = poseFactory.of(128, 72, 180);
    private final Pose o2bp2Control = poseFactory.of(132, 14, 180);

    public Pose startPose() {
        return start;
    }

    // Dynamic
    public Path path1() {
        return line(start, d1).constant(d1)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path path2() {
        return curve(d1, d2Control, d2).constant(d2);
    }

    public Path path3() {
        return line(d2, d3).constant(d3);
    }

    public Path path4() {
        return curve(d3, d4Control, d4).constant(d4);
    }

    // Option 1
    public Path option1Path1() {
        return curve(d4, o1p1Control, o1p1).linear(d4, o1p1);
    }

    public Path option1Path2() {
        return line(o1p1, o1p2).linear(o1p1, o1p2);
    }

    public Path option1Path3() {
        return line(o1p2, o1p3).constant(o1p3);
    }

    public Path option1Path4() {
        return line(o1p3, o1p4).reverseTangent();
    }

    public Path option1Path5() {
        return line(o1p4, o1p5).linear(o1p4, o1p5);
    }

    public Path option1Path6() {
        return curve(o1p5, o1p6Control, o1p6).reverseTangent();
    }

    // Option 2
    public Path option2Path1() {
        return line(d4, o2p1).constant(o2p1);
    }

    public Path option2Path2() {
        return curve(o2p1, o2p2Control1, o2p2Control2, o2p2).constant(o2p2);
    }

    public Path option2Path3() {
        return curve(o2p2, o2p3Control, o2p3).constant(o2p3);
    }

    // Option 2a
    public Path option2aPath1() {
        return line(o2p3, o2ap1).constant(o2ap1);
    }

    public Path option2aPath2() {
        return curve(o2ap1, o2ap2Control, o2ap2).tangent();
    }

    // Option 2b
    public Path option2bPath1() {
        return curve(o2p3, o2bp1Control, o2bp1).linear(o2p3, o2bp1);
    }

    public Path option2bPath2() {
        return curve(o2bp1, o2bp2Control, o2bp2).reverseTangent();
    }

    public Path route() {
        return path(path1(), path2(), path3(), path4());
    }
}
