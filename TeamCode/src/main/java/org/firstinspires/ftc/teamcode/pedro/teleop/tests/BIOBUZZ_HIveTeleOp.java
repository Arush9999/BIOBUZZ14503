package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.FEED_GATE_TIMEOUT_SEC;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.INTAKE_TRIGGER_DEADZONE;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.HiveTurretAimIvy;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

/**
 * Simple BIOBUZZ teleop: drive, intake, transfer, shooter + HiveTurretAimIvy (as in IvyAimTest).
 * Shooter is OFF at play and only spins up when you press Y. Hive aim is ON at play.
 * No odometry: if the hive is lost the turret holds where it is.
 *
 * Logitech controller (gamepad1, switch on the back set to "X"):
 *   Left stick      = drive / strafe
 *   Right stick X   = turn
 *   RT / LT         = intake in / out  (transfer runs backward while intaking)
 *   Y               = shooter on / off
 *   B               = shooter off (safety stop)
 *   RB (hold)       = shoot: feeds once the wheel is at speed
 *   A + RB          = feed now, don't wait for speed
 *   X               = hive aim on / off
 *   LB              = center turret (aim OFF only)
 *   DPAD L / R      = red / blue alliance
 *
 * Optional gamepad2: right stick X nudges the turret while aim is OFF.
 */

@TeleOp(name = "BIOBUZZ Hive TeleOp", group = "BIOBUZZ")
public class BIOBUZZ_HIveTeleOp extends OpMode {

    // ---- Bang-bang / feed (same values as BIOBUZZ_TeleOp) ----
    private static final double TARGET_VELOCITY = 1825; // ticks/s
    private static final double HYSTERESIS = 5;         // ticks/s each side
    private static final double ON_POWER = 1.0;
    private static final double BURST_OFFSET = 40.0;    // extra ticks/s while feeding
    private static final double FEED_POWER = 1.0;

    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Turret turret;
    private LimelightVision vision;
    private HiveTurretAimIvy hiveAim;

    private boolean redAlliance = true;
    private boolean aimEnabled = true;

    private boolean lastY = false;
    private boolean lastX = false;

    private int telemetryCount = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0.0;

    // Feed state
    private boolean feeding = false;
    private boolean waitingForSpeed = false;
    private long feedRequestNs = 0L;
    private double transferPower = 0.0;

    @Override
    public void init() {
        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);

        applyBangBangDefaults();
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(TARGET_VELOCITY);
        shooter.setRunning(false);

        turret = new Turret(hardwareMap);
        vision = new LimelightVision(hardwareMap, redAlliance);
        hiveAim = new HiveTurretAimIvy(vision, turret); // vision-only, no Follower
        hiveAim.setActive(aimEnabled);

        telemetry.addLine("BIOBUZZ SIMPLE TELEOP (Logitech)");
        telemetry.addLine("Sticks drive | RT/LT intake | Y shooter on/off | B shooter off");
        telemetry.addLine("RB shoot | A+RB feed now | X aim | LB center | DPAD L/R alliance");
        telemetry.update();
    }

    /** Push hardcoded values into Constants so {@link Shooter} uses them. */
    private void applyBangBangDefaults() {
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY =
                TARGET_VELOCITY;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS =
                HYSTERESIS;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_ON_POWER =
                ON_POWER;
        org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_BURST_OFFSET =
                BURST_OFFSET;
    }

    @Override
    public void start() {
        shooter.setRunning(false); // stays off until Y
        vision.start();
        loopTimer.reset();

        schedule(parallel(
                // Same as IvyAimTest: read -> measure in order, adjust alongside.
                hiveAim.senseCommand(),
                hiveAim.adjustCommand(),
                infinite(this::handleAimButtons),
                drive.teleOpCommand(
                        () -> -gamepad1.left_stick_y,
                        () -> gamepad1.left_stick_x,
                        () -> gamepad1.right_stick_x
                ),
                intake.teleOpCommand(
                        () -> gamepad1.right_trigger,
                        () -> gamepad1.left_trigger
                ),
                infinite(this::handleShooterButtons),
                infinite(this::updateFeed),
                infinite(this::showTelemetry)
        ));
    }

    @Override
    public void loop() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        shooter.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        vision.stop();
        intake.stop();
        transfer.stop();
        shooter.stop();
        drive.stop();
    }

    /** X = aim on/off, DPAD L/R = alliance, LB = center (aim off), gamepad2 stick = nudge. */
    private void handleAimButtons() {
        if (gamepad1.x && !lastX) {
            aimEnabled = !aimEnabled;
            hiveAim.setActive(aimEnabled);
        }
        lastX = gamepad1.x;

        if (gamepad1.dpad_left && !redAlliance) {
            redAlliance = true;
            vision.setAlliance(true);
        }
        if (gamepad1.dpad_right && redAlliance) {
            redAlliance = false;
            vision.setAlliance(false);
        }

        if (!aimEnabled) {
            if (gamepad1.left_bumper) {
                turret.center();
            }
            turret.nudge(-gamepad2.right_stick_x * 0.01);
        }
    }

    /** Y toggles the shooter, B always turns it off. */
    private void handleShooterButtons() {
        if (gamepad1.y && !lastY) {
            shooter.setRunning(!shooter.isRunning());
        }
        lastY = gamepad1.y;

        if (gamepad1.b && shooter.isRunning()) {
            shooter.setRunning(false);
        }
    }

    /**
     * RB feeds only when the shooter is ON and at speed (or A is held, or the gate times out).
     * With the shooter OFF, RB does nothing, so balls aren't pushed into a stopped wheel.
     */
    private void updateFeed() {
        boolean intakeActive = gamepad1.right_trigger > INTAKE_TRIGGER_DEADZONE
                || gamepad1.left_trigger > INTAKE_TRIGGER_DEADZONE;
        boolean wantFeed = gamepad1.right_bumper && shooter.isRunning();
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
            if (shooter.atSpeed() || gamepad1.a || waited >= FEED_GATE_TIMEOUT_SEC) {
                feeding = true;
                waitingForSpeed = false;
            }
        }

        shooter.setFeeding(feeding);

        if (feeding) {
            transferPower = FEED_POWER;
        } else if (intakeActive) {
            transferPower = -TRANSFER_REVERSE_POWER;
        } else {
            transferPower = 0.0;
        }
        transfer.setPower(transferPower);
    }

    private String shooterStatus() {
        if (!shooter.isRunning()) {
            return "OFF (press Y)";
        }
        if (feeding) {
            return "FEEDING";
        }
        if (waitingForSpeed) {
            return "WAITING FOR SPEED";
        }
        return shooter.atSpeed() ? "READY" : "SPINNING UP";
    }

    private void showTelemetry() {
        // Telemetry is slow, so only send it every 8th loop (same as IvyAimTest).
        if (telemetryCount++ % 8 != 0) {
            return;
        }

        telemetry.addData("Loop ms", "%.1f", loopMs);
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / target", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Transfer", "%.2f", transferPower);
        telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());

        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Hive Aim", aimEnabled ? "ON" : "OFF");
        hiveAim.addTelemetry(telemetry);
        telemetry.addData("Valid Frame", vision.hasValidFrame());
        telemetry.addData("New Frame", vision.hasNewFrame());
        telemetry.addData("Cell tags 0 / 1", "%d / %d",
                vision.getVisibleTagCount(0), vision.getVisibleTagCount(1));

        telemetry.addLine("Y shooter | B off | RB shoot | A+RB feed now");
        telemetry.addLine("X aim | LB center | DPAD L/R alliance");
        telemetry.update();
    }
}
