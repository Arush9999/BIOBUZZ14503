package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;

/** Paths from Red_Left_4_Plus_12.pp.json */
public class Paths_Red_Left_4_Plus_12 {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.5, 6.5, 180);
    private final Pose point1 = poseFactory.of(53.5, 8, 180);
    private final Pose point2 = poseFactory.of(24, 6.5, 180);
    private final Pose point3 = poseFactory.of(9.5, 6.5, 180);
    private final Pose point4 = poseFactory.of(24, 32, 90);
    private final Pose point5 = poseFactory.of(48, 128, 0);
    private final Pose point6 = poseFactory.of(48, 115, 90);
    private final Pose point7 = poseFactory.of(48, 127, 90);
    private final Pose point8 = poseFactory.of(48, 115, 90);
    private final Pose point9 = poseFactory.of(48, 128, 0);
    private final Pose point10 = poseFactory.of(24, 48, 180);
    private final Pose point11 = poseFactory.of(13, 48, 180);
    private final Pose point12 = poseFactory.of(24, 48, 180);
    private final Pose point13 = poseFactory.of(48, 128, 0);
    private final Pose point14 = poseFactory.of(12, 96, 0);
    private final Pose point2Control = poseFactory.of(53.5, 6.5, 0);
    private final Pose point4Control = poseFactory.of(24, 12, 0);
    private final Pose point5Control = poseFactory.of(24, 128, 0);
    private final Pose point10Control = poseFactory.of(24, 128, 0);
    private final Pose point13Control = poseFactory.of(24, 128, 0);
    private final Pose point14Control = poseFactory.of(12, 128, 0);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return line(start, point1).constant(point1)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path path2() {
        return curve(point1, point2Control, point2).constant(point2);
    }

    public Path path3() {
        return line(point2, point3).tangent();
    }

    public Path path4() {
        return curve(point3, point4Control, point4).linear(point3, point4);
    }

    public Path path5() {
        return curve(point4, point5Control, point5).linear(point4, point5);
    }

    public Path path6() {
        return line(point5, point6).linear(point5, point6);
    }

    public Path path7() {
        return line(point6, point7).constant(point7);
    }

    public Path path8() {
        return line(point7, point8).reverseTangent();
    }

    public Path path9() {
        return line(point8, point9).linear(point8, point9);
    }

    public Path path10() {
        return curve(point9, point10Control, point10).linear(point9, point10);
    }

    public Path path11() {
        return line(point10, point11).tangent();
    }

    public Path path12() {
        return line(point11, point12).reverseTangent();
    }

    public Path path13() {
        return curve(point12, point13Control, point13).linear(point12, point13);
    }

    public Path path14() {
        return curve(point13, point14Control, point14).reverseTangent();
    }

    public Path route() {
        return path(
                path1(), path2(), path3(), path4(), path5(),
                path6(), path7(), path8(), path9(), path10(),
                path11(), path12(), path13(), path14());
    }
}
