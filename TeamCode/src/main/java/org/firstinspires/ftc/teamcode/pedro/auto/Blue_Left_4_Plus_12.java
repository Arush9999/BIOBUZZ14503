package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

@Autonomous(name = "Blue_Left_4_Plus_12", group = "Auto")
public class Blue_Left_4_Plus_12 extends OpMode {

    private static final double SLOW_SPEED = 0.25;
    private static final long PRELOAD_SPINUP_MS = 3500;
    private static final long PRELOAD_SHOT_MS = 1500;
    private static final long SHOT_MS = 1500;
    private static final long PRE_SHOT_WAIT_MS = 1000;
    private static final long FLAP_WAIT_MS = 100;
    private static final long PATH_WAIT_MS = 1000;
    private static final double TURRET_PRELOAD_POS = 0.375;
    private static final double TURRET_MIDDLE_POS = 0.15;
    private static final double TURRET_LAST_POS = 0.75;
    private static final double SHOOTER_MIDDLE_VELOCITY = 1545;
    private static final double SHOOTER_LAST_VELOCITY = 1560;

    private final Paths_Blue_Left_4_Plus_12 paths = new Paths_Blue_Left_4_Plus_12();
    private Follower follower;
    private FlowerFlap flowerFlap;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private double transferPower = 0;
    private boolean shooterOn = false;

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(paths.startPose());
        flowerFlap = new FlowerFlap(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(SHOOTER_TARGET_VELOCITY);
        turret = new Turret(hardwareMap);
        turret.setPosition(TURRET_PRELOAD_POS);

        telemetry.addLine("Blue_Left_4_Plus_12");
        telemetry.addData("Target vel", "%.0f", SHOOTER_TARGET_VELOCITY);
        telemetry.update();
    }

    @Override
    public void start() {
        intake.setPower(INTAKE_POWER);
        schedule(sequential(
                preloadShot(),

                follow(follower, paths.path1()),
                follow(follower, paths.path2().with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED))),
                follow(follower, paths.path3()),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.path4()),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.path5()),
                waitMs(PATH_WAIT_MS),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.path6()),
                follow(follower, paths.path7()),
                follow(follower, paths.path8()),
                waitMs(PATH_WAIT_MS),
                follow(follower, paths.path9()),
                follow(follower, paths.path10()),
                shotAfterPath(TURRET_LAST_POS, SHOOTER_LAST_VELOCITY),

                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.path11())
        ));
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        intake.setPower(INTAKE_POWER);
        transfer.setPower(transferPower);
        if (shooterOn) {
            shooter.setRunning(true);
            shooter.update();
        }

        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Shooter", "%.0f / %.0f", shooter.getShooter().getVelocity(), shooter.getTargetVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
    }

    private Command preloadShot() {
        return sequential(
                instant(() -> {
                    transferPower = -TRANSFER_REVERSE_POWER;
                    turret.setPosition(TURRET_PRELOAD_POS);
                    shooterOn = true;
                    shooter.setTargetVelocity(SHOOTER_TARGET_VELOCITY);
                    shooter.setRunning(true);
                    shooter.update();
                }),
                waitMs(PRELOAD_SPINUP_MS),
                instant(this::transferForward),
                waitMs(PRELOAD_SHOT_MS),
                instant(this::transferReverse)
        );
    }

    private Command shotAfterPath(double turretPos, double shooterVelocity) {
        return sequential(
                instant(() -> {
                    shooter.setRunning(true);
                    shooter.setTargetVelocity(shooterVelocity);
                    turret.setPosition(turretPos);
                }),
                waitMs(PRE_SHOT_WAIT_MS),
                instant(this::transferForward),
                waitMs(SHOT_MS),
                instant(this::transferReverse)
        );
    }

    private void transferForward() {
        transferPower = TRANSFER_SHOOT_POWER;
    }

    private void transferReverse() {
        transferPower = -TRANSFER_REVERSE_POWER;
    }
}
