package org.firstinspires.ftc.teamcode.pedro.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.INTAKE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

@Autonomous(name = "Blue_Left_Dynamic", group = "Auto")
public class Blue_Left_Dynamic extends OpMode {

    private static final double PATH_SPEED = 1;
    private static final double SLOW_SPEED = 0.25;
    private static final double PICKUP_SPEED = 0.5;
    private static final long PRELOAD_SPINUP_MS = 3500;
    private static final long PRELOAD_SHOT_MS = 1500;
    private static final long SHOT_MS = 1500;
    private static final long PRE_SHOT_WAIT_MS = 1000;
    private static final long INTAKE_WAIT_MS = 100;
    private static final long FLAP_WAIT_MS = 100;
    private static final long INTAKE_PATH_TIMEOUT_MS = 1000;
    private static final long HIVE_TIP_TIMEOUT_MS = 1000;
    private static final double TURRET_PRELOAD_POS = 0.22;
    private static final double TURRET_NEAR_POS = 0.22;   // blue (90.5, 136)
    private static final double TURRET_FAR_POS = 0.26;     // blue (96, 14)
    private static final double NEAR_SHOT_VELOCITY = 1635;
    private static final double FAR_SHOT_VELOCITY = 1620;

    private final Paths_Blue_Left_Dynamic paths = new Paths_Blue_Left_Dynamic();
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private FlowerFlap flowerFlap;
    private LimelightVision vision;
    private double intakePower = 0;
    private double transferPower = 0;
    private boolean hiveTipped = false;

    @Override
    public void init() {
        Scheduler.reset();
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY = 1635;

        follower = Constants.create(hardwareMap);
        follower.setPose(paths.startPose());
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(SHOOTER_TARGET_VELOCITY);
        turret = new Turret(hardwareMap);
        turret.setPosition(TURRET_PRELOAD_POS);
        flowerFlap = new FlowerFlap(hardwareMap);
        vision = new LimelightVision(hardwareMap, false);

        telemetry.addLine("Blue_Left_Dynamic");
        telemetry.addData("Target vel", "%.0f", SHOOTER_TARGET_VELOCITY);
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        schedule(sequential(
                shooter.spinUpCommand(SHOOTER_TARGET_VELOCITY),
                follow(follower, paths.path1()),
                preloadShot(),

                // Tip intake
                follow(follower, paths.path2().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                follow(follower, paths.path3().with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED))),
                waitMs(INTAKE_WAIT_MS),

                follow(follower, paths.path4().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                waitMs(1000),
                checkHiveTip(HIVE_TIP_TIMEOUT_MS),
                conditional(() -> hiveTipped, option1(), option2())
        ));
    }

    @Override
    public void loop() {
        vision.update();
        shooter.setRunning(true);
        shooter.update();
        follower.update();
        Scheduler.execute();
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        telemetry.addData("Pose", follower.pose());
        telemetry.addData("Following", follower.following());
        telemetry.addData("Hive tipped", hiveTipped);
        telemetry.addData("Camera", vision.hasValidFrame());
        telemetry.addData("Cell0 tags", vision.getVisibleTagCount(0));
        telemetry.addData("Intake", intakePower);
        telemetry.addData("Transfer", transferPower);
        telemetry.addData("Shooter", shooter.isRunning() ? "ON" : "OFF");
        telemetry.addData("targetVelocity", shooter.getTargetVelocity());
        telemetry.addData("actualVelocity", shooter.getShooter().getVelocity());
        telemetry.addData("Flower flap", flowerFlap.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
        vision.stop();
    }

    /** Hive tipped when cell-0 tags are not visible (start-of-match cell). */
    private Command checkHiveTip(long timeoutMs) {
        return sequential(
                instant(() -> hiveTipped = true),
                race(
                        waitUntil(() -> vision.getVisibleTagCount(0) > 0),
                        waitMs(timeoutMs)
                ),
                instant(() -> hiveTipped = vision.getVisibleTagCount(0) == 0)
        );
    }

    private Command option1() {
        return sequential(
                instant(() -> { turret.setPosition(TURRET_FAR_POS); shooter.setTargetVelocity(FAR_SHOT_VELOCITY); }),
                follow(follower, paths.option1Path1().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                shotAfterPath(TURRET_FAR_POS, FAR_SHOT_VELOCITY),

                // Gate pickup
                follow(follower, paths.option1Path2().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                followWithTimeout(
                        paths.option1Path3().with(Constants.foresightConfig.maxPathSpeed.at(PICKUP_SPEED)),
                        INTAKE_PATH_TIMEOUT_MS),
                waitMs(INTAKE_WAIT_MS),
                follow(follower, paths.option1Path4().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),
                instant(() -> { turret.setPosition(TURRET_FAR_POS); shooter.setTargetVelocity(FAR_SHOT_VELOCITY); }),
                follow(follower, paths.option1Path5().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                shotAfterPath(TURRET_FAR_POS, FAR_SHOT_VELOCITY),

                follow(follower, paths.option1Path6().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED)))
        );
    }

    private Command option2() {
        return sequential(
                follow(follower, paths.option2Path1().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                shotAfterPath(TURRET_NEAR_POS, NEAR_SHOT_VELOCITY),

                // Gate pickup
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.option2Path2().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                waitMs(INTAKE_WAIT_MS),
                follow(follower, paths.option2Path3().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                waitMs(1000),
                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),

                checkHiveTip(HIVE_TIP_TIMEOUT_MS),
                conditional(() -> hiveTipped, option2b(), option2a())
        );
    }

    private Command option2a() {
        return sequential(
                follow(follower, paths.option2aPath1().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                shotAfterPath(TURRET_NEAR_POS, NEAR_SHOT_VELOCITY),
                follow(follower, paths.option2aPath2().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED)))
        );
    }

    private Command option2b() {
        return sequential(
                instant(() -> { turret.setPosition(TURRET_FAR_POS); shooter.setTargetVelocity(FAR_SHOT_VELOCITY); }),
                follow(follower, paths.option2bPath1().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED))),
                shotAfterPath(TURRET_FAR_POS, FAR_SHOT_VELOCITY),
                follow(follower, paths.option2bPath2().with(Constants.foresightConfig.maxPathSpeed.at(PATH_SPEED)))
        );
    }

    /**
     * Follows until parametric end or timeout. Stops the follower at the current pose on timeout
     * so the next path can start from where we are (Ivy race alone does not stop Pedro).
     */
    private Command followWithTimeout(Path path, long timeoutMs) {
        final long[] startNs = new long[1];
        return Command.build()
                .setStart(() -> {
                    startNs[0] = System.nanoTime();
                    follower.follow(path);
                })
                .setDone(() -> follower.atParametricEnd()
                        || (System.nanoTime() - startNs[0]) >= timeoutMs * 1_000_000L)
                .setEnd(end -> {
                    if (!follower.atParametricEnd()) {
                        follower.hold(follower.pose());
                    }
                });
    }

    private Command preloadShot() {
        return sequential(
                instant(() -> {
                    intakePower = INTAKE_POWER;
                    transferPower = -TRANSFER_REVERSE_POWER;
                    turret.setPosition(TURRET_PRELOAD_POS);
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

    private Command shotAfterPath(double turretPos, double velocity) {
        return sequential(
                instant(() -> shooter.setTargetVelocity(velocity)),
                waitMs(PRE_SHOT_WAIT_MS),
                instant(() -> turret.setPosition(turretPos)),
                transferOnWait(SHOT_MS)
        );
    }

    private Command transferOnWait(long ms) {
        return sequential(
                instant(this::transferForward),
                waitMs(ms),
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
