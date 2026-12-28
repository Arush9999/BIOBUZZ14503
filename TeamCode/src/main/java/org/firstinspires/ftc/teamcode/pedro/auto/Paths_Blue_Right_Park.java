package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;

/** Paths from Park.pp.json */
public class Paths_Blue_Right_Park {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(78, 6.5, 90);
    private final Pose park = poseFactory.of(130, 24, 180);
    private final Pose parkControl = poseFactory.of(79.66, 21.44, 90);

    public Pose startPose() {
        return start;
    }

    public Path path1() {
        return curve(start, parkControl, park).linear(start, park)
                .with(Constants.foresightConfig.maxPathSpeed.at(1.0));
    }

    public Path route() {
        return path(path1());
    }
}
