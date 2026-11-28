package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * SHOOTER REGRESSION TUNER — BIOBUZZ, FIXED HOOD (DECODE)
 *
 * Collect (distance, RPM) points where shots reliably score, then run:
 *     python3 fit_shooter.py shooter_regression.csv <launch_angle_deg> <rise_in>
 *
 * Procedure per data point:
 *   1. Park robot at a distance (start close, step back ~6-12 in each time).
 *   2. Spin up (B). Adjust RPM with dpad.
 *   3. Feed (right trigger) 3-5 balls. Adjust until ~4/5 go in.
 *   4. Press A to record. Distance is read from the Limelight automatically.
 *   5. Move robot, repeat. Aim for 8-15 points across your full shooting range.
 *   6. Press Y to save CSV  ->  /sdcard/FIRST/shooter_regression.csv
 *      Pull with:  adb pull /sdcard/FIRST/shooter_regression.csv
 *
 * Controls (gamepad1):
 *   B                 flywheel on/off
 *   dpad up/down      RPM +/- 100 (coarse)
 *   dpad right/left   RPM +/- 25  (fine)
 *   right/left bumper RPM +/- 10  (extra fine)
 *   right trigger     feeder
 *   A                 record point (only when RPM is at target and goal tag visible)
 *   X                 delete last point
 *   Y                 save CSV
 */
@TeleOp(name = "Shooter Regression Tuner", group = "Tuning")
public class ShooterRegressionTuner extends LinearOpMode {

    // ===================== CONFIG — EDIT THESE =====================
    // Hardware names (must match your Robot Configuration)
    static final String SHOOTER = "shooter";
    static final String FEEDER = "transfer";       // feeder/transfer motor, or null
    static final String LIMELIGHT = "limelight";

    // goBILDA 5203 bare motor = 28 ticks/rev at the motor shaft.
    // If the flywheel is geared, RPM shown = MOTOR rpm (fine for regression, just be consistent).
    static final double TICKS_PER_REV = 28.0;
    static final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(10, 0, 0, 13); // TODO tune first

    // Limelight geometry: distance = (hTag - hCam) / tan(mountAngle + ty)
    static final double CAMERA_HEIGHT_IN = 10.0;    // TODO measure: lens center to floor
    static final double TAG_HEIGHT_IN = 29.5;       // TODO verify: goal tag center to floor
    static final double MOUNT_ANGLE_DEG = 20.0;     // TODO measure: camera tilt up from horizontal
    static final double CAMERA_TO_SHOOTER_IN = 0.0; // offset if camera isn't at the shooter
    static final int[] GOAL_TAG_IDS = {20, 24};     // DECODE goals (blue 20, red 24) — verify
    static final int LIMELIGHT_PIPELINE = 0;

    // Starting value / step sizes
    static double targetRpm = 3000;
    static final double RPM_COARSE = 100, RPM_FINE = 25, RPM_XFINE = 10;
    static final double RPM_MAX = 6000;
    static final double RPM_TOLERANCE = 50;         // must be within this to record
    static final int DIST_AVG_SAMPLES = 15;         // average distance over N frames
    // ===============================================================

    private DcMotorEx shooter;
    private DcMotor feeder;
    private Limelight3A limelight;

    private final List<double[]> points = new ArrayList<>(); // {dist, targetRpm, actualRpm}
    private final double[] distBuf = new double[DIST_AVG_SAMPLES];
    private int distIdx = 0, distCount = 0;

    @Override
    public void runOpMode() {
        shooter = initShooter(SHOOTER, false); // set true if the wheel spins backwards
        if (FEEDER != null) feeder = hardwareMap.get(DcMotor.class, FEEDER);

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.setPollRateHz(100);
        limelight.start();

        boolean flywheelOn = false;
        boolean pUp = false, pDown = false, pLeft = false, pRight = false;
        boolean pRB = false, pLB = false, pA = false, pB = false, pX = false, pY = false;
        String status = "Ready";

        telemetry.addLine("Shooter Regression Tuner (fixed hood) ready. Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---------- Inputs (rising-edge) ----------
            if (gamepad1.dpad_up && !pUp)         targetRpm += RPM_COARSE;
            if (gamepad1.dpad_down && !pDown)     targetRpm -= RPM_COARSE;
            if (gamepad1.dpad_right && !pRight)   targetRpm += RPM_FINE;
            if (gamepad1.dpad_left && !pLeft)     targetRpm -= RPM_FINE;
            if (gamepad1.right_bumper && !pRB)    targetRpm += RPM_XFINE;
            if (gamepad1.left_bumper && !pLB)     targetRpm -= RPM_XFINE;
            targetRpm = Math.max(0, Math.min(RPM_MAX, targetRpm));

            if (gamepad1.b && !pB) flywheelOn = !flywheelOn;

            // ---------- Outputs ----------
            double targetTps = flywheelOn ? rpmToTps(targetRpm) : 0;
            shooter.setVelocity(targetTps);
            if (feeder != null) feeder.setPower(gamepad1.right_trigger);

            double actualRpm = tpsToRpm(shooter.getVelocity());
            boolean atSpeed = flywheelOn && Math.abs(actualRpm - targetRpm) <= RPM_TOLERANCE;

            // ---------- Distance ----------
            Double rawDist = readDistance();
            if (rawDist != null) pushDist(rawDist);
            else { distCount = 0; distIdx = 0; } // reset average when tag lost
            Double avgDist = distCount >= DIST_AVG_SAMPLES / 2 ? avgDist() : null;

            // ---------- Record / delete / save ----------
            if (gamepad1.a && !pA) {
                if (avgDist == null)  status = "NOT recorded: no goal tag";
                else if (!atSpeed)    status = "NOT recorded: flywheel not at speed";
                else {
                    points.add(new double[]{avgDist, targetRpm, actualRpm});
                    status = String.format(Locale.US, "Recorded #%d: %.1f in -> %.0f rpm",
                            points.size(), avgDist, targetRpm);
                    RobotLog.ii("ShooterTuner", status);
                }
            }
            if (gamepad1.x && !pX && !points.isEmpty()) {
                points.remove(points.size() - 1);
                status = "Deleted last point";
            }
            if (gamepad1.y && !pY) status = saveCsv();

            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
            pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
            pRB = gamepad1.right_bumper; pLB = gamepad1.left_bumper;
            pA = gamepad1.a; pB = gamepad1.b; pX = gamepad1.x; pY = gamepad1.y;

            // ---------- Telemetry ----------
            telemetry.addData("Status", status);
            telemetry.addData("Flywheel", flywheelOn ? (atSpeed ? "AT SPEED" : "spinning up") : "OFF");
            telemetry.addData("Target RPM", "%.0f", targetRpm);
            telemetry.addData("Actual RPM", "%.0f", actualRpm);
            telemetry.addData("Distance (in)", avgDist == null ? "NO TAG"
                    : String.format(Locale.US, "%.1f", avgDist));
            telemetry.addLine("--- dist_in, rpm ---");
            for (int i = Math.max(0, points.size() - 10); i < points.size(); i++) {
                double[] p = points.get(i);
                telemetry.addLine(String.format(Locale.US, "%2d: %.1f, %.0f", i + 1, p[0], p[1]));
            }
            telemetry.addData("Points", points.size());
            telemetry.update();
        }

        shooter.setVelocity(0);
        limelight.stop();
        if (!points.isEmpty()) saveCsv(); // auto-save on stop
    }

    private DcMotorEx initShooter(String name, boolean reversed) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        return m;
    }

    /** Horizontal distance (in) from shooter to goal tag, or null if no goal tag visible. */
    private Double readDistance() {
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid()) return null;
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            for (int id : GOAL_TAG_IDS) {
                if (f.getFiducialId() == id) {
                    double angle = Math.toRadians(MOUNT_ANGLE_DEG + f.getTargetYDegrees());
                    if (angle <= 0.01) return null;
                    return (TAG_HEIGHT_IN - CAMERA_HEIGHT_IN) / Math.tan(angle) + CAMERA_TO_SHOOTER_IN;
                }
            }
        }
        return null;
    }

    private void pushDist(double d) {
        distBuf[distIdx] = d;
        distIdx = (distIdx + 1) % DIST_AVG_SAMPLES;
        distCount = Math.min(distCount + 1, DIST_AVG_SAMPLES);
    }

    private double avgDist() {
        double s = 0;
        for (int i = 0; i < distCount; i++) s += distBuf[i];
        return s / distCount;
    }

    private String saveCsv() {
        try {
            File f = new File(AppUtil.FIRST_FOLDER, "shooter_regression.csv");
            try (FileWriter w = new FileWriter(f, false)) {
                w.write("distance_in,target_rpm,actual_rpm\n");
                for (double[] p : points) {
                    w.write(String.format(Locale.US, "%.2f,%.0f,%.0f\n", p[0], p[1], p[2]));
                }
            }
            RobotLog.ii("ShooterTuner", "Saved " + points.size() + " points to " + f.getAbsolutePath());
            return "Saved " + points.size() + " pts -> " + f.getAbsolutePath();
        } catch (Exception e) {
            return "SAVE FAILED: " + e.getMessage();
        }
    }

    private static double rpmToTps(double rpm) { return rpm * TICKS_PER_REV / 60.0; }
    private static double tpsToRpm(double tps) { return tps * 60.0 / TICKS_PER_REV; }
}
