package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;

/** Paths from Blue_Right_Colab.pp.json */
public class Paths_Blue_Right_Colab {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(78, 6.5, 90);
    private final Pose point1 = poseFactory.of(94, 30, 0);
    private final Pose point2 = poseFactory.of(94, 16, 270);
    private final Pose point3 = poseFactory.of(94, 30, 0);
    private final Pose point4 = poseFactory.of(94, 13, 90);
    private final Pose point5 = poseFactory.of(132, 20, 0);
    private final Pose point1Control = poseFactory.of(78, 30, 90);
    private final Pose point5Control = poseFactory.of(132, 13, 90);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return curve(start, point1Control, point1).linear(start, point1)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path path2() {
        return line(point1, point2).constant(point2);
    }

    public Path path3() {
        return line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return line(point3, point4).constant(point4);
    }

    public Path path5() {
        return curve(point4, point5Control, point5).tangent();
    }

    public Path route() {
        return path(path1(), path2(), path3(), path4(), path5());
    }
}
