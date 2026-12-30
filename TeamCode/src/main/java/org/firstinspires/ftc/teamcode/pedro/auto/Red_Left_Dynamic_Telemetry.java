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

@Autonomous(name = "Red_Left_Dynamic_Telemetry", group = "Auto")
public class Red_Left_Dynamic_Telemetry extends OpMode {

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

    private final Paths_Red_Left_Dynamic paths = new Paths_Red_Left_Dynamic();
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

    // DEBUG-TELEMETRY (camera diagnosis, remove or trim later): loop timing and
    // hive-check window stats. Display only; they don't change what the auto does.
    private long lastLoopNs = 0L;
    private double loopMs = 0.0;
    private double maxLoopMs = 0.0;
    private boolean checkWindowActive = false;
    private int checkLoops = 0;
    private int checkValidLoops = 0;
    private int checkNewFrames = 0;
    private int checkLoopsWithTags = 0;
    private int checkMaxTags = 0;
    private final int[] checkUprightLoops = new int[2];
    private int checkTagsAtDecision = -1;
    private int checkUprightCellAtDecision = -2;
    private String checkPoseAtDecision = "-";
    // END DEBUG-TELEMETRY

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
        vision = new ArducamVision(hardwareMap, true);

        telemetry.addLine("Red_Left_Dynamic_Telemetry");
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
        // DEBUG-TELEMETRY: loop time, since a slow loop makes camera frames go stale (>100 ms).
        long nowNs = System.nanoTime();
        if (lastLoopNs != 0L) {
            loopMs = (nowNs - lastLoopNs) / 1.0e6;
            maxLoopMs = Math.max(maxLoopMs, loopMs);
        }
        lastLoopNs = nowNs;
        // END DEBUG-TELEMETRY

        vision.update();

        // DEBUG-TELEMETRY: record what the camera sees during the hive-check window.
        if (checkWindowActive) {
            int tags = allianceTagCount();
            checkLoops++;
            if (vision.hasValidFrame()) {
                checkValidLoops++;
            }
            if (vision.hasNewFrame()) {
                checkNewFrames++;
            }
            if (tags > 0) {
                checkLoopsWithTags++;
            }
            checkMaxTags = Math.max(checkMaxTags, tags);
            for (int cell = 0; cell < 2; cell++) {
                if (vision.isUprightCell(cell)) {
                    checkUprightLoops[cell]++;
                }
            }
        }
        // END DEBUG-TELEMETRY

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
        telemetry.addData("Red tags", allianceTagCount());
        telemetry.addData("Shooter", "%.0f / %.0f", shooter.getShooter().getVelocity(), shooter.getTargetVelocity());

        // DEBUG-TELEMETRY: camera and hive-check diagnostics. Remove this block when done.
        telemetry.addData("Loop ms (now / max)", "%.1f / %.1f", loopMs, maxLoopMs);
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Turret pos", "%.3f", turret.getPosition());
        telemetry.addData("Check window", checkWindowActive ? "ACTIVE" : "idle");
        telemetry.addData("Check loops valid / new frame / with tags / total", "%d / %d / %d / %d",
                checkValidLoops, checkNewFrames, checkLoopsWithTags, checkLoops);
        telemetry.addData("Check loops cell0 up / cell1 up", "%d / %d",
                checkUprightLoops[0], checkUprightLoops[1]);
        telemetry.addData("Check max tags", checkMaxTags);
        telemetry.addData("At decision: tags / upright cell", "%d / %d",
                checkTagsAtDecision, checkUprightCellAtDecision);
        telemetry.addData("At decision: pose", checkPoseAtDecision);
        vision.addTelemetry(telemetry); // camera state, FPS, frame age, valid/new, cells, exposure
        // END DEBUG-TELEMETRY

        telemetry.update();
    }

    @Override
    public void stop() {
        intake.stop();
        transfer.stop();
        shooter.stop();
        vision.close();
    }

    /** Hive tipped when no red alliance tags are visible. */
    private Command checkHiveTip(long timeoutMs) {
        return sequential(
                instant(() -> {
                    hiveTipped = true;
                    // DEBUG-TELEMETRY: start recording the check window.
                    checkWindowActive = true;
                    // END DEBUG-TELEMETRY
                }),
                race(
                        waitUntil(() -> allianceTagCount() > 0),
                        waitMs(timeoutMs)
                ),
                instant(() -> {
                    hiveTipped = allianceTagCount() == 0;
                    // DEBUG-TELEMETRY: freeze what the camera saw when the decision was made.
                    checkWindowActive = false;
                    checkTagsAtDecision = allianceTagCount();
                    checkUprightCellAtDecision = vision.getUprightCell();
                    checkPoseAtDecision = String.valueOf(follower.pose());
                    // END DEBUG-TELEMETRY
                })
        );
    }

    /** Red vision is constructed with redAlliance=true, so these counts ignore blue tags. */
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
