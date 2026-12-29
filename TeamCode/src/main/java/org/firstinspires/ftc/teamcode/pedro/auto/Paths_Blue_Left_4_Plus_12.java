package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Blue mirror of Paths_Red_Left_4_Plus_12.
 * x' = 144 - x, y' = 144 - y, heading' = (heading + 180) % 360. */
public class Paths_Blue_Left_4_Plus_12 {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(90.5, 137.5, 0);
    private final Pose point1 = poseFactory.of(120, 137.5, 0);
    private final Pose point2 = poseFactory.of(134.5, 137.5, 0);
    private final Pose point3 = poseFactory.of(96, 19, 270);
    private final Pose point3Control1 = poseFactory.of(120, 120, 0);
    private final Pose point3Control2 = poseFactory.of(120, 48, 0);
    private final Pose point4 = poseFactory.of(96, 32, 270);
    private final Pose point5 = poseFactory.of(96, 19, 270);
    private final Pose point6 = poseFactory.of(96, 32, 270);
    private final Pose point7 = poseFactory.of(120, 96, 0);
    private final Pose point7Control = poseFactory.of(120, 48, 0);
    private final Pose point8 = poseFactory.of(128  , 96, 0);
    private final Pose point9 = poseFactory.of(120, 96, 0);
    private final Pose point10 = poseFactory.of(108, 16, 90);
    private final Pose point10Control = poseFactory.of(120, 48, 0);
    private final Pose point11 = poseFactory.of(132, 24, 90);
    private final Pose point11Control = poseFactory.of(132, 16, 0);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return line(start, point1).tangent();
    }

    public Path path2() {
        return line(point1, point2).tangent();
    }

    public Path path3() {
        return curve(point2, point3Control1, point3Control2, point3).linear(point2, point3);
    }

    public Path path4() {
        return line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return line(point4, point5).tangent();
    }

    public Path path6() {
        return line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return curve(point6, point7Control, point7).linear(point6, point7);
    }

    public Path path8() {
        return line(point7, point8).tangent();
    }

    public Path path9() {
        return line(point8, point9).reverseTangent();
    }

    public Path path10() {
        return curve(point9, point10Control, point10).linear(point9, point10);
    }

    public Path path11() {
        return curve(point10, point11Control, point11).constant(point11);
    }
}
