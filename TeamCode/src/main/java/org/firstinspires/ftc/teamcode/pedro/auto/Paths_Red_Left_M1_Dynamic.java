package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;

/**
 * Paths from Red_Left_M1_Dynamic*.pp.json
 * (Dynamic + option1 / option2 / option2a / option2b).
 */
public class Paths_Red_Left_M1_Dynamic {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Dynamic ---
    private final Pose start = poseFactory.of(53.5, 6.5, 180);
    private final Pose d1 = poseFactory.of(53.5, 12, 180);
    private final Pose d2 = poseFactory.of(24, 6.5, 180);
    private final Pose d3 = poseFactory.of(9.5, 6.5, 180);
    private final Pose d4 = poseFactory.of(36, 12, 180);
    private final Pose d2Control = poseFactory.of(53.5, 6.5, 0);
    private final Pose d4Control = poseFactory.of(9.5, 12, 0);

    // --- Option 1 (tipped) ---
    private final Pose o1p1 = poseFactory.of(48, 130, 0);
    private final Pose o1p2 = poseFactory.of(48, 120, 90);
    private final Pose o1p3 = poseFactory.of(48, 127, 90);
    private final Pose o1p4 = poseFactory.of(48, 120, 90);
    private final Pose o1p5 = poseFactory.of(48, 130, 0);
    private final Pose o1p6 = poseFactory.of(12, 96, 0);
    private final Pose o1p1Control = poseFactory.of(16, 72, 0);
    private final Pose o1p6Control = poseFactory.of(12, 130, 0);

    // --- Option 2 (not tipped) ---
    private final Pose o2p1 = poseFactory.of(53.5, 12, 180);
    private final Pose o2p2 = poseFactory.of(17, 48, 180);
    private final Pose o2p3 = poseFactory.of(36, 12, 180);
    private final Pose o2p2Control1 = poseFactory.of(36, 12, 0);
    private final Pose o2p2Control2 = poseFactory.of(36, 48, 0);
    private final Pose o2p3Control = poseFactory.of(36, 48, 0);

    // --- Option 2a (still not tipped) ---
    private final Pose o2ap1 = poseFactory.of(53.5, 12, 180);
    private final Pose o2ap2 = poseFactory.of(12, 96, 180);
    private final Pose o2ap2Control = poseFactory.of(12, 12, 0);

    // --- Option 2b (tipped after option 2) ---
    private final Pose o2bp1 = poseFactory.of(48, 130, 0);
    private final Pose o2bp2 = poseFactory.of(12, 96, 0);
    private final Pose o2bp1Control = poseFactory.of(16, 72, 0);
    private final Pose o2bp2Control = poseFactory.of(12, 130, 0);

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
