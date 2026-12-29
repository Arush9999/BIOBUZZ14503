package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

/** Blue mirror of Paths_Red_Left_Dynamic.
 * x' = 144 - x, y' = 144 - y, heading' = (heading + 180) % 360. */
public class Paths_Blue_Left_Dynamic {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(90.5, 137.5, 0);
    private final Pose seq1Point1 = poseFactory.of(120, 137.5, 0);
    private final Pose seq1Point2 = poseFactory.of(134.5, 137.5, 0);
    private final Pose seq1Point3 = poseFactory.of(120, 132, 0);
    private final Pose seq1Point3Control = poseFactory.of(134.5, 132, 0);

    private final Pose seq2aPoint1 = poseFactory.of(96, 19, 270);
    private final Pose seq2aPoint1Control = poseFactory.of(120, 60, 0);
    private final Pose seq2aPoint2 = poseFactory.of(96, 32, 270);
    private final Pose seq2aPoint3 = poseFactory.of(96, 19, 270);
    private final Pose seq2aPoint4 = poseFactory.of(96, 32, 270);
    private final Pose seq2aPoint5 = poseFactory.of(120, 96, 0);
    private final Pose seq2aPoint5Control = poseFactory.of(120, 48, 0);
    private final Pose seq2aPoint6 = poseFactory.of(128, 96, 0);
    private final Pose seq2aPoint7 = poseFactory.of(120, 96, 0);
    private final Pose seq2aPoint8 = poseFactory.of(108, 16, 90);
    private final Pose seq2aPoint8Control = poseFactory.of(120, 48, 0);
    private final Pose seq2aPoint9 = poseFactory.of(132, 24, 90);
    private final Pose seq2aPoint9Control = poseFactory.of(132, 16, 0);

    private final Pose seq2bPoint1 = poseFactory.of(90.5, 137.5, 0);
    private final Pose seq2bPoint1Control = poseFactory.of(90.5, 132, 0);
    private final Pose seq2bPoint2 = poseFactory.of(120, 96, 0);
    private final Pose seq2bPoint2Control1 = poseFactory.of(90.5, 120, 0);
    private final Pose seq2bPoint2Control2 = poseFactory.of(120, 112, 0);
    private final Pose seq2bPoint3 = poseFactory.of(128, 96, 0);
    private final Pose seq2bPoint4 = poseFactory.of(120, 96, 0);
    private final Pose seq2bPoint5 = poseFactory.of(96, 19, 270);
    private final Pose seq2bPoint5Control = poseFactory.of(120, 48, 0);
    private final Pose seq2bPoint6 = poseFactory.of(96, 32, 270);
    private final Pose seq2bPoint7 = poseFactory.of(96, 19, 270);
    private final Pose seq2bPoint8 = poseFactory.of(96, 32, 270);
    private final Pose seq2bPoint9 = poseFactory.of(132, 24, 90);
    private final Pose seq2bPoint9Control = poseFactory.of(96, 23.893, 0);

    public Pose startPose() {
        return start;
    }

    public Path seq1Path1() {
        return line(start, seq1Point1).tangent();
    }

    public Path seq1Path2() {
        return line(seq1Point1, seq1Point2).tangent();
    }

    public Path seq1Path3() {
        return curve(seq1Point2, seq1Point3Control, seq1Point3).constant(seq1Point3);
    }

    public Path seq2aPath1() {
        return curve(seq1Point3, seq2aPoint1Control, seq2aPoint1).linear(seq1Point3, seq2aPoint1);
    }

    public Path seq2aPath2() {
        return line(seq2aPoint1, seq2aPoint2).reverseTangent();
    }

    public Path seq2aPath3() {
        return line(seq2aPoint2, seq2aPoint3).tangent();
    }

    public Path seq2aPath4() {
        return line(seq2aPoint3, seq2aPoint4).reverseTangent();
    }

    public Path seq2aPath5() {
        return curve(seq2aPoint4, seq2aPoint5Control, seq2aPoint5).linear(seq2aPoint4, seq2aPoint5);
    }

    public Path seq2aPath6() {
        return line(seq2aPoint5, seq2aPoint6).tangent();
    }

    public Path seq2aPath7() {
        return line(seq2aPoint6, seq2aPoint7).reverseTangent();
    }

    public Path seq2aPath8() {
        return curve(seq2aPoint7, seq2aPoint8Control, seq2aPoint8).linear(seq2aPoint7, seq2aPoint8);
    }

    public Path seq2aPath9() {
        return curve(seq2aPoint8, seq2aPoint9Control, seq2aPoint9).reverseTangent();
    }

    public Path seq2bPath1() {
        return curve(seq1Point3, seq2bPoint1Control, seq2bPoint1).constant(seq2bPoint1);
    }

    public Path seq2bPath2() {
        return curve(seq2bPoint1, seq2bPoint2Control1, seq2bPoint2Control2, seq2bPoint2).constant(seq2bPoint2);
    }

    public Path seq2bPath3() {
        return line(seq2bPoint2, seq2bPoint3).tangent();
    }

    public Path seq2bPath4() {
        return line(seq2bPoint3, seq2bPoint4).reverseTangent();
    }

    public Path seq2bPath5() {
        return curve(seq2bPoint4, seq2bPoint5Control, seq2bPoint5).linear(seq2bPoint4, seq2bPoint5);
    }

    public Path seq2bPath6() {
        return line(seq2bPoint5, seq2bPoint6).reverseTangent();
    }

    public Path seq2bPath7() {
        return line(seq2bPoint6, seq2bPoint7).tangent();
    }

    public Path seq2bPath8() {
        return line(seq2bPoint7, seq2bPoint8).reverseTangent();
    }

    public Path seq2bPath9() {
        return curve(seq2bPoint8, seq2bPoint9Control, seq2bPoint9).linear(seq2bPoint8, seq2bPoint9);
    }
}
