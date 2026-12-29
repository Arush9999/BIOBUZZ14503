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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

@Autonomous(name = "Blue_Left_Dynamic", group = "Auto")
public class Blue_Left_Dynamic extends OpMode {

    private static final double SLOW_SPEED = 0.25;
    private static final long PRELOAD_SPINUP_MS = 3500;
    private static final long PRELOAD_SHOT_MS = 1500;
    private static final long SHOT_MS = 1500;
    private static final long PRE_SHOT_WAIT_MS = 1000;
    private static final long FLAP_WAIT_MS = 100;
    private static final long PATH_WAIT_MS = 1000;
    private static final long HIVE_TIP_TIMEOUT_MS = 1000;
    private static final long CHECK_WAIT_MS = 5000;
    private static final double TURRET_PRELOAD_POS = 0.375;
    private static final double TURRET_CHECK_POS = 0.275;
    private static final double TURRET_MIDDLE_POS = 0.15;
    private static final double TURRET_LAST_POS = 0.75;
    private static final double SHOOTER_MIDDLE_VELOCITY = 1545;
    private static final double SHOOTER_LAST_VELOCITY = 1560;

    private final Paths_Blue_Left_Dynamic paths = new Paths_Blue_Left_Dynamic();
    private Follower follower;
    private FlowerFlap flowerFlap;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private ArducamVision vision;
    private double transferPower = 0;
    private boolean shooterOn = false;
    private boolean hiveTipped = false;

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
        vision = new ArducamVision(hardwareMap, false);

        telemetry.addLine("Blue_Left_Dynamic");
        telemetry.addData("Target vel", "%.0f", SHOOTER_TARGET_VELOCITY);
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        intake.setPower(INTAKE_POWER);
        schedule(sequential(
                preloadShot(),
                follow(follower, paths.seq1Path1()),
                follow(follower, paths.seq1Path2().with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED))),
                follow(follower, paths.seq1Path3()),
                instant(() -> turret.setPosition(TURRET_CHECK_POS)),
                waitMs(CHECK_WAIT_MS),
                checkHiveTip(HIVE_TIP_TIMEOUT_MS),
                conditional(() -> hiveTipped, sequence2a(), sequence2b())
        ));
    }

    @Override
    public void loop() {
        vision.update();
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
        telemetry.addData("Hive tipped", hiveTipped);
        telemetry.addData("Blue tags", allianceTagCount());
        telemetry.addData("Shooter", "%.0f / %.0f", shooter.getShooter().getVelocity(), shooter.getTargetVelocity());
        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
        vision.close();
    }

    /** Hive tipped when no blue alliance tags are visible. */
    private Command checkHiveTip(long timeoutMs) {
        return sequential(
                instant(() -> hiveTipped = true),
                race(
                        waitUntil(() -> allianceTagCount() > 0),
                        waitMs(timeoutMs)
                ),
                instant(() -> hiveTipped = allianceTagCount() == 0)
        );
    }

    /** Blue vision is constructed with redAlliance=false, so these counts ignore red tags. */
    private int allianceTagCount() {
        return vision.getVisibleTagCount(0) + vision.getVisibleTagCount(1);
    }

    private Command sequence2a() {
        return sequential(
                follow(follower, paths.seq2aPath1()),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2aPath2()),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2aPath3()),
                waitMs(PATH_WAIT_MS),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2aPath4()),
                follow(follower, paths.seq2aPath5()),
                follow(follower, paths.seq2aPath6()),
                waitMs(PATH_WAIT_MS),
                follow(follower, paths.seq2aPath7()),
                follow(follower, paths.seq2aPath8()),
                shotAfterPath(TURRET_LAST_POS, SHOOTER_LAST_VELOCITY),

                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2aPath9())
        );
    }

    private Command sequence2b() {
        return sequential(
                follow(follower, paths.seq2bPath1()),
                follow(follower, paths.seq2bPath2()),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2bPath3()),
                waitMs(PATH_WAIT_MS),
                follow(follower, paths.seq2bPath4()),
                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),

                follow(follower, paths.seq2bPath5()),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2bPath6()),
                flowerFlap.downCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2bPath7()),
                waitMs(PATH_WAIT_MS),
                shotAfterPath(TURRET_MIDDLE_POS, SHOOTER_MIDDLE_VELOCITY),

                follow(follower, paths.seq2bPath8()),
                flowerFlap.upCommand(),
                waitMs(FLAP_WAIT_MS),
                follow(follower, paths.seq2bPath9())
        );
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
