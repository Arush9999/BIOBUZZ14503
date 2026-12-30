package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.auto.Paths_Blue_Left_Dynamic;
import org.firstinspires.ftc.teamcode.pedro.auto.Paths_Red_Left_Dynamic;
import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.ArducamVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.TagGeometry;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.vision.VisionPortal;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Maps where the camera can see a hive cell, and saves every camera frame to a CSV log.
 *
 * <p>Use: put the robot at the Dynamic auto start pose, pick alliance and cell in init, press
 * Start, then drive around the auto route. The turret keeps aiming at the cell from odometry.
 * Mark whether the hive is really tipped (gamepad Y) so the log has the ground truth.
 *
 * <p>Init: D-pad left = BLUE, right = RED. D-pad up / down = cell 0 / cell 1.
 * Run:  sticks drive. Y = toggle hive label TIPPED / NOT TIPPED. A = pause / resume logging.
 *       Hold X = turret stops aiming (holds its position).
 *
 * <p>Log: /sdcard/FIRST/hive_view_logs/hive_view_&lt;date_time&gt;.csv, one row per new camera
 * frame. Pull it with {@code adb pull /sdcard/FIRST/hive_view_logs/}.
 */
@TeleOp(name = "Hive_View_Calibration", group = "Testing")
public class Hive_View_Calibration extends OpMode {

    private static final String LOG_DIR = "hive_view_logs";
    /** Turret counts as settled once its command hasn't moved more than this for SETTLE_MS. */
    private static final double SETTLE_DEG = 1.0;
    private static final long SETTLE_MS = 150;
    private static final long FLUSH_MS = 1000;
    private static final double BIN_IN = 10.0;
    private static final int BINS = 12;

    private List<LynxModule> hubs;
    private Follower follower;
    private Drivetrain drive;
    private Turret turret;
    private ArducamVision vision;
    private String visionError = null;

    private boolean redAlliance = true;
    private int targetCell = 1;
    private double targetX;
    private double targetY;

    private boolean labelTipped = false;
    private boolean logging = true;
    private boolean prevY = false;
    private boolean prevA = false;

    private BufferedWriter log;
    private String logPath = "-";
    private String logError = null;
    private long rows = 0;
    private long lastFlushMs = 0;
    private long startMs = 0;

    private long lastLoopNs = 0;
    private double loopMs = 0;
    private double lastHeadingDeg = Double.NaN;
    private double headingRateDps = 0;
    private double lastTurretCmdDeg = Double.NaN;
    private long turretStillSinceMs = 0;

    // Live summary while labeled NOT TIPPED: per distance bin, fresh frames and frames with tags.
    private final int[] binFrames = new int[BINS];
    private final int[] binSeen = new int[BINS];

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        follower = Constants.create(hardwareMap);
        drive = new Drivetrain(hardwareMap);
        turret = new Turret(hardwareMap);
        try {
            vision = new ArducamVision(hardwareMap, redAlliance);
        } catch (RuntimeException e) {
            vision = null;
            visionError = e.getMessage();
        }
        applySelection();
    }

    @Override
    public void init_loop() {
        clearCache();
        boolean changed = false;
        if (gamepad1.dpad_left && redAlliance) {
            redAlliance = false;
            changed = true;
        } else if (gamepad1.dpad_right && !redAlliance) {
            redAlliance = true;
            changed = true;
        }
        if (gamepad1.dpad_up && targetCell != 0) {
            targetCell = 0;
            changed = true;
        } else if (gamepad1.dpad_down && targetCell != 1) {
            targetCell = 1;
            changed = true;
        }
        if (changed) {
            applySelection();
        }
        if (vision != null) {
            vision.update();
        }

        telemetry.addLine("Hive_View_Calibration");
        telemetry.addLine("D-pad L/R = BLUE/RED, U/D = cell 0/1");
        telemetry.addData("Alliance / cell", "%s / %d", redAlliance ? "RED" : "BLUE", targetCell);
        telemetry.addData("Start pose", follower.pose());
        telemetry.addData("Target cell XY", "%.1f, %.1f", targetX, targetY);
        addVisionTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        if (vision != null) {
            vision.start();
        }
        startMs = System.currentTimeMillis();
        openLog();
    }

    @Override
    public void loop() {
        clearCache();
        long nowNs = System.nanoTime();
        long nowMs = System.currentTimeMillis();
        if (lastLoopNs != 0) {
            loopMs = (nowNs - lastLoopNs) / 1.0e6;
        }

        follower.update();
        if (vision != null) {
            vision.update();
        }

        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, true);
        if (!gamepad1.x) {
            turret.aimAt(follower, targetX, targetY, true);
        }

        if (gamepad1.y && !prevY) {
            labelTipped = !labelTipped;
        }
        if (gamepad1.a && !prevA) {
            logging = !logging;
        }
        prevY = gamepad1.y;
        prevA = gamepad1.a;

        Pose pose = follower.pose();
        double headingDeg = Math.toDegrees(pose.heading());
        if (!Double.isNaN(lastHeadingDeg) && loopMs > 0) {
            headingRateDps = normalizeDeg(headingDeg - lastHeadingDeg) / (loopMs / 1000.0);
        }
        lastHeadingDeg = headingDeg;
        lastLoopNs = nowNs;

        double turretDeg = org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants
                .servoToAngle(turret.getPosition());
        if (Double.isNaN(lastTurretCmdDeg) || Math.abs(turretDeg - lastTurretCmdDeg) > SETTLE_DEG) {
            lastTurretCmdDeg = turretDeg;
            turretStillSinceMs = nowMs;
        }
        long turretStillMs = nowMs - turretStillSinceMs;
        double distIn = Math.hypot(targetX - pose.x(), targetY - pose.y());

        boolean streaming = vision != null
                && vision.getVisionPortal().getCameraState() == VisionPortal.CameraState.STREAMING;
        boolean valid = vision != null && vision.hasValidFrame();
        boolean newFrame = vision != null && vision.hasNewFrame();
        boolean fresh = streaming && valid && newFrame;
        int tags0 = vision != null ? vision.getVisibleTagCount(0) : 0;
        int tags1 = vision != null ? vision.getVisibleTagCount(1) : 0;
        int targetTags = targetCell == 0 ? tags0 : tags1;

        if (fresh && !labelTipped) {
            int bin = Math.min(BINS - 1, (int) (distIn / BIN_IN));
            binFrames[bin]++;
            if (targetTags > 0) {
                binSeen[bin]++;
            }
        }

        if (logging && newFrame) {
            writeRow(nowMs, pose, headingDeg, distIn, turretDeg, turretStillMs,
                    streaming, valid, fresh, tags0, tags1, targetTags);
        }
        if (log != null && nowMs - lastFlushMs > FLUSH_MS) {
            flushLog();
            lastFlushMs = nowMs;
        }

        telemetry.addData("Label (Y)", labelTipped ? "TIPPED" : "NOT TIPPED");
        telemetry.addData("Logging (A)", logging ? "ON" : "PAUSED");
        telemetry.addData("Log", logError != null ? "ERROR: " + logError : logPath);
        telemetry.addData("Rows", rows);
        telemetry.addData("Alliance / cell", "%s / %d", redAlliance ? "RED" : "BLUE", targetCell);
        telemetry.addData("Pose", "%.1f, %.1f @ %.1f°", pose.x(), pose.y(), headingDeg);
        telemetry.addData("Dist to cell (in)", "%.1f", distIn);
        telemetry.addData("Turret deg / limited / still ms", "%.1f / %s / %d",
                turretDeg, turret.isAimLimited(), turretStillMs);
        telemetry.addData("Heading rate (deg/s)", "%.0f", headingRateDps);
        telemetry.addData("Tags target (cell0 / cell1)", "%d (%d / %d)", targetTags, tags0, tags1);
        telemetry.addData("Loop (ms)", "%.1f", loopMs);
        telemetry.addLine("Seen % by distance (NOT TIPPED frames):");
        for (int i = 0; i < BINS; i++) {
            if (binFrames[i] > 0) {
                telemetry.addData(String.format(Locale.US, "  %3d-%3d in", (int) (i * BIN_IN),
                                (int) ((i + 1) * BIN_IN)),
                        "%3.0f%% of %d", 100.0 * binSeen[i] / binFrames[i], binFrames[i]);
            }
        }
        addVisionTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        closeLog();
        if (vision != null) {
            vision.close();
        }
    }

    private void applySelection() {
        Pose start = redAlliance
                ? new Paths_Red_Left_Dynamic().startPose()
                : new Paths_Blue_Left_Dynamic().startPose();
        follower.setPose(start);
        if (vision != null) {
            vision.setRedAlliance(redAlliance);
        }
        double[] opening = TagGeometry.openingFieldXy(targetCell, redAlliance);
        targetX = opening[0];
        targetY = opening[1];
    }

    private void clearCache() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    private void addVisionTelemetry() {
        if (vision != null) {
            vision.addTelemetry(telemetry);
        } else {
            telemetry.addData("Arducam", "FAILED: %s", visionError);
        }
    }

    private void openLog() {
        try {
            File dir = new File(AppUtil.ROOT_FOLDER, LOG_DIR);
            if (!dir.isDirectory() && !dir.mkdirs()) {
                throw new IOException("cannot create " + dir);
            }
            String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File file = new File(dir, "hive_view_" + stamp + ".csv");
            log = new BufferedWriter(new FileWriter(file));
            logPath = file.getAbsolutePath();
            log.write("# alliance=" + (redAlliance ? "RED" : "BLUE") + " cell=" + targetCell
                    + " cell_xy=" + targetX + "," + targetY + "\n");
            log.write("t_ms,label,x,y,heading_deg,dist_in,turret_pos,turret_deg,aim_limited,"
                    + "turret_still_ms,heading_rate_dps,streaming,valid,fresh,fps,"
                    + "cell0_tags,cell1_tags,target_tags,cell0_up,cell1_up,upright_cell,loop_ms\n");
        } catch (IOException | RuntimeException e) {
            log = null;
            logError = e.getMessage();
        }
    }

    private void writeRow(long nowMs, Pose pose, double headingDeg, double distIn, double turretDeg,
                          long turretStillMs, boolean streaming, boolean valid, boolean fresh,
                          int tags0, int tags1, int targetTags) {
        if (log == null) {
            return;
        }
        try {
            log.write(String.format(Locale.US,
                    "%d,%s,%.2f,%.2f,%.1f,%.1f,%.4f,%.1f,%b,%d,%.0f,%b,%b,%b,%.1f,%d,%d,%d,%b,%b,%d,%.1f\n",
                    nowMs - startMs, labelTipped ? "TIPPED" : "NOT_TIPPED",
                    pose.x(), pose.y(), headingDeg, distIn,
                    turret.getPosition(), turretDeg, turret.isAimLimited(), turretStillMs,
                    headingRateDps, streaming, valid, fresh,
                    vision != null ? vision.getVisionPortal().getFps() : 0.0,
                    tags0, tags1, targetTags,
                    vision != null && vision.isUprightCell(0),
                    vision != null && vision.isUprightCell(1),
                    vision != null ? vision.getUprightCell() : -1,
                    loopMs));
            rows++;
        } catch (IOException e) {
            logError = e.getMessage();
        }
    }

    private void flushLog() {
        try {
            log.flush();
        } catch (IOException e) {
            logError = e.getMessage();
        }
    }

    private void closeLog() {
        if (log == null) {
            return;
        }
        try {
            log.close();
        } catch (IOException e) {
            logError = e.getMessage();
        }
        log = null;
    }

    private static double normalizeDeg(double deg) {
        double d = deg % 360.0;
        if (d > 180.0) {
            d -= 360.0;
        } else if (d < -180.0) {
            d += 360.0;
        }
        return d;
    }
}
