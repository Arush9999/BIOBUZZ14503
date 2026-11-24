package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.VisionTurretAim;

/**
 * Vision turret aim test with the full scoring chain on the sticks.
 *
 * GP1 (PS5):
 *   Sticks      = drive (left = move/strafe, right X = turn)
 *   R2 / L2     = intake in / out (transfer runs reverse while intake is active)
 *   R1          = shoot (feeds once the flywheel is at speed, or after FEED_GATE_TIMEOUT_SEC)
 *   Options     = shooter on/off (ON at start)
 *   Dpad L/R    = red / blue alliance (vision tags)
 *   Cross (A)   = toggle vision auto-aim
 *   Square (X)  = recenter turret
 * GP2:
 *   Right stick X = manual turret nudge (only while auto-aim is off)
 *
 * Note: Cross is auto-aim toggle here, so there is no "feed anyway" override.
 */
@TeleOp(name = "Vision Turret Aim V2", group = "tests")
public class VisionTurretAimTest2 extends OpMode {

    private LimelightVision vision;
    private Turret turret;
    private VisionTurretAim aim;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;

    private boolean redAlliance = true;
    private boolean aimEnabled = true;
    private boolean lastA = false;
    private boolean lastOptions = false;

    // Feed state (same gating idea as BIOBUZZ_TeleOp).
    private boolean feeding = false;
    private boolean waitingForSpeed = false;
    private long feedRequestNs = 0L;
    private double transferPower = 0.0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(
                telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        vision = new LimelightVision(hardwareMap, redAlliance);
        turret = new Turret(hardwareMap);   // starts at TURRET_CENTER
        aim = new VisionTurretAim(vision, turret);

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(Constants.SHOOTER_TARGET_VELOCITY);

        telemetry.addLine("Vision Turret Aim ready");
        telemetry.addLine("Sticks drive | R2/L2 intake | R1 shoot | Options shooter");
        telemetry.addLine("DPAD L/R alliance | Cross aim | Square center | GP2 RX nudge");
        telemetry.update();
    }

    @Override
    public void start() {
        vision.start();
        shooter.setRunning(true);
    }

    @Override
    public void loop() {
        // ---- Alliance select ----
        if (gamepad1.dpad_left && !redAlliance) {
            redAlliance = true;
            vision.setAlliance(true);
        }
        if (gamepad1.dpad_right && redAlliance) {
            redAlliance = false;
            vision.setAlliance(false);
        }

        // ---- Aim toggle / recenter ----
        if (gamepad1.a && !lastA) aimEnabled = !aimEnabled;
        lastA = gamepad1.a;
        if (gamepad1.x) turret.center();

        // ---- Shooter toggle ----
        if (gamepad1.options && !lastOptions) shooter.toggle();
        lastOptions = gamepad1.options;

        // ---- Drive ----
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // ---- Intake + transfer + shooter ----
        intake.run(gamepad1.right_trigger, gamepad1.left_trigger);
        updateFeed();
        shooter.update();

        // ---- Turret ----
        vision.update();   // must come before aim.update()

        if (aimEnabled) {
            aim.update();  // vision-only; pass a Follower here for odometry fallback
        } else {
            // Manual nudge on GP2 so it doesn't fight the drive turn stick.
            turret.nudge(-gamepad2.right_stick_x * 0.01);
        }

        // ---- Telemetry ----
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Auto Aim", aimEnabled ? "ON" : "OFF");
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / target", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Shooter power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Intake", "%.2f", intake.getIntake().getPower());
        telemetry.addData("Transfer", "%.2f", transferPower);
        aim.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);

        telemetry.addLine("Sticks drive | R2/L2 intake | R1 shoot | Options shooter");
        telemetry.addLine("DPAD L/R: alliance | Cross: toggle aim | Square: center | GP2 RX: nudge");
        telemetry.update();
    }

    @Override
    public void stop() {
        vision.stop();
        intake.stop();
        transfer.stop();
        shooter.stop();
        drive.stop();
    }

    /**
     * R1 starts a burst only when the wheel is at speed (or the gate times out), then keeps
     * feeding while held. Otherwise transfer runs reverse while intaking, else stops.
     */
    private void updateFeed() {
        boolean intakeActive = intake.isActive(gamepad1.right_trigger, gamepad1.left_trigger);
        boolean wantFeed = gamepad1.right_bumper;
        long now = System.nanoTime();

        if (!wantFeed) {
            feeding = false;
            waitingForSpeed = false;
        } else if (!feeding) {
            if (!waitingForSpeed) {
                waitingForSpeed = true;
                feedRequestNs = now;
            }
            double waited = (now - feedRequestNs) / 1.0e9;
            boolean gateOpen = !shooter.isRunning()
                    || shooter.atSpeed()
                    || waited >= Constants.FEED_GATE_TIMEOUT_SEC;
            if (gateOpen) {
                feeding = true;
                waitingForSpeed = false;
            }
        }

        shooter.setFeeding(feeding && shooter.isRunning());

        if (feeding) {
            transferPower = Constants.TRANSFER_SHOOT_POWER;
        } else if (intakeActive) {
            transferPower = -Constants.TRANSFER_REVERSE_POWER;
        } else {
            transferPower = 0.0;
        }
        transfer.setPower(transferPower);
    }

    private String shooterStatus() {
        if (!shooter.isRunning()) return "OFF";
        if (feeding) return "FEEDING";
        if (waitingForSpeed) return "WAITING FOR SPEED";
        return shooter.atSpeed() ? "READY" : "SPINNING UP";
    }
}