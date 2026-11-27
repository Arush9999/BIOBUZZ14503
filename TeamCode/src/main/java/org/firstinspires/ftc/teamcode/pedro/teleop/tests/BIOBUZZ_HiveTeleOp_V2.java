package org.firstinspires.ftc.teamcode.pedro.teleop;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.FEED_GATE_TIMEOUT_SEC;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.INTAKE_TRIGGER_DEADZONE;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_STEP;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.HiveTurretAimIvy;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.LimelightVision;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

/**
 * BIOBUZZ_TeleOp without odometry. Everything is the same (controls, bang-bang, feed, shooter ON
 * at play, flower flap, turret modes) except:
 *   - No Follower: no follower.update(), no pose, no goal constants.
 *   - AUTO AIM uses HiveTurretAimIvy (Limelight) instead of turret.update(follower).
 *   - Share no longer resets the pose; it only clears trim (same as before minus the pose).
 *   - Starts in AUTO AIM. GP1 Triangle is the only turret-mode control (AUTO AIM <-> FORWARD),
 *     and trim moved to GP1 Dpad L/R, so everything works with one gamepad.
 *
 * PS5 layout (Driver Station: Options + Cross to link). Logitech works too:
 *   Cross = A, Circle = B, Square = X, Triangle = Y, Options = Start, Share = Back, PS = Guide.
 */
@TeleOp(name = "BIOBUZZ Hive TeleOp V2", group = "BIOBUZZ")
public class BIOBUZZ_HiveTeleOp_V2 extends OpMode {

    // ---- Bang-bang / feed (hardcoded; update after tester tuning) ----
    private static final double TARGET_VELOCITY = 1825; // ticks/s
    private static final double HYSTERESIS = 5;         // ticks/s each side
    private static final double ON_POWER = 1.0;
    private static final double BURST_OFFSET = 40.0;    // extra ticks/s while feeding
    private static final double FEED_POWER = 1.0;

    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;
    private LimelightVision vision;
    private HiveTurretAimIvy hiveAim;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetTrim = false;
    private boolean lastAllianceToggle = false;
    private boolean lastAutoAimToggle = false;
    private boolean redAlliance = true;
    /** true = AUTO AIM (hive, default at play), false = FORWARD. Toggled by GP1 Triangle only. */
    private boolean autoAim = true;

    // Feed state
    private boolean feeding = false;
    private boolean waitingForSpeed = false;
    private long feedRequestNs = 0L;
    private double transferPower = 0.0;

    @Override
    public void init() {
        Scheduler.reset();
        // Dashboard too, so HiveTurretAimIvy @Config values can be tuned live.
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerFlap = new FlowerFlap(hardwareMap);
        applyBangBangDefaults();
        shooter = new Shooter(hardwareMap);
        shooter.setTargetVelocity(TARGET_VELOCITY);
        turret = new Turret(hardwareMap);
        turret.clearTrim();
        turret.setPosition(0.5);

        vision = new LimelightVision(hardwareMap, redAlliance);
        hiveAim = new HiveTurretAimIvy(vision, turret); // vision-only, no Follower
        applyAim();

        telemetry.addLine("BIOBUZZ SIMPLE TELEOP - no odometry");
        telemetry.addLine("Shooter turns ON at play | Turret starts in AUTO AIM");
        addControls();
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  on %.2f  burst %.0f  feed %.2f",
                TARGET_VELOCITY, HYSTERESIS, ON_POWER, BURST_OFFSET, FEED_POWER);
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
        shooter.setRunning(true);
        vision.start();
        schedule(parallel(
                drive.teleOpCommand(
                        () -> -gamepad1.left_stick_y,
                        () -> gamepad1.left_stick_x,
                        () -> gamepad1.right_stick_x
                ),
                intake.teleOpCommand(
                        () -> gamepad1.right_trigger,
                        () -> gamepad1.left_trigger
                ),
                // Same as IvyAimTest: read -> measure in order, adjust alongside.
                hiveAim.senseCommand(),
                hiveAim.adjustCommand(),
                infinite(this::updateFeed),
                infinite(this::updateTurretAim),
                infinite(this::handleButtons),
                infinite(this::showTelemetry)
        ));
    }

    @Override
    public void loop() {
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

    /** Hive aim owns the turret only in AUTO AIM mode. */
    private void applyAim() {
        hiveAim.setActive(autoAim);
    }

    /**
     * R1 starts a burst only when the wheel is at speed. Once started it keeps feeding while R1
     * is held, at full transfer power.
     */
    private void updateFeed() {
        boolean intakeActive = gamepad1.right_trigger > INTAKE_TRIGGER_DEADZONE
                || gamepad1.left_trigger > INTAKE_TRIGGER_DEADZONE;
        boolean wantFeed = gamepad1.right_bumper; // R1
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
                    || gamepad1.cross
                    || waited >= FEED_GATE_TIMEOUT_SEC;
            if (gateOpen) {
                feeding = true;
                waitingForSpeed = false;
            }
        }

        shooter.setFeeding(feeding && shooter.isRunning());

        if (feeding) {
            transferPower = FEED_POWER;
        } else if (intakeActive) {
            transferPower = -TRANSFER_REVERSE_POWER;
        } else {
            transferPower = 0.0;
        }
        transfer.setPower(transferPower);
    }

    private void handleButtons() {
        boolean shooterToggle = gamepad1.options;
        if (shooterToggle && !lastShooterToggle) {
            shooter.toggle();
        }
        lastShooterToggle = shooterToggle;

        boolean flowerToggle = gamepad1.left_bumper; // L1
        if (flowerToggle && !lastFlowerFlap) {
            flowerFlap.toggle();
        }
        lastFlowerFlap = flowerToggle;

        if (gamepad1.square && !lastAllianceToggle) {
            redAlliance = !redAlliance;
            vision.setAlliance(redAlliance);
            turret.clearTrim();
            if (!autoAim) {
                turret.holdForward();
            }
        }
        lastAllianceToggle = gamepad1.square;

        // Triangle is the ONLY turret-mode control: AUTO AIM <-> FORWARD.
        if (gamepad1.triangle && !lastAutoAimToggle) {
            autoAim = !autoAim;
            turret.clearTrim();
            if (!autoAim) {
                turret.holdForward();
            }
            applyAim();
        }
        lastAutoAimToggle = gamepad1.triangle;

        // Share used to reset the odometry pose; without odometry it only clears trim.
        boolean resetTrim = gamepad1.share;
        if (resetTrim && !lastResetTrim) {
            turret.clearTrim();
            if (!autoAim) {
                turret.holdForward();
            }
        }
        lastResetTrim = resetTrim;
    }

    /** GP1 Dpad L/R trims the turret. FORWARD mode holds forward; AUTO AIM is hive aim. */
    private void updateTurretAim() {
        if (gamepad1.dpad_right) {
            turret.nudgeTrim(TURRET_STEP);
        }
        if (gamepad1.dpad_left) {
            turret.nudgeTrim(-TURRET_STEP);
        }

        if (!autoAim) {
            turret.holdForward();
        }
        // AUTO AIM: HiveTurretAimIvy moves the turret (scheduled in start()).
    }

    private String shooterStatus() {
        if (!shooter.isRunning()) {
            return "OFF";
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
        telemetry.addLine("===== BIOBUZZ SIMPLE TELEOP =====");
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / target", "%.0f / %.0f", shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Shot speeds", shooter.shotSpeedsText());
        telemetry.addData("Shot spread", "%.1f %% (first to last %.1f %%)",
                shooter.getShotSpreadPercent(), shooter.getShotDropPercent());
        telemetry.addData("Recovery s", shooter.shotRecoveryText());
        telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
        telemetry.addData("Shooter power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  burst %.0f  feed %.2f",
                TARGET_VELOCITY, HYSTERESIS, BURST_OFFSET, FEED_POWER);
        telemetry.addData("Transfer", "%.2f", transferPower);
        telemetry.addData("Loop", "%.0f ms", shooter.getLoopMs());
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Turret mode", autoAim ? "AUTO AIM (hive)" : "FORWARD");
        telemetry.addData("Flower flap", "%.2f", flowerFlap.getPosition());
        telemetry.addData("Turret pos / trim", "%.3f / %.3f",
                turret.getPosition(), turret.getTrimPos());
        hiveAim.addTelemetry(telemetry);
        telemetry.addData("Cell tags 0 / 1", "%d / %d",
                vision.getVisibleTagCount(0), vision.getVisibleTagCount(1));
        addControls();
        telemetry.update();
    }

    /** Full control list. PS5 name first, Logitech name in brackets. */
    private void addControls() {
        telemetry.addLine("----- CONTROLS (PS5 [Logitech]) -----");
        telemetry.addLine("GP1 Left stick = drive / strafe");
        telemetry.addLine("GP1 Right stick X = turn");
        telemetry.addLine("GP1 R2 [RT] = intake in");
        telemetry.addLine("GP1 L2 [LT] = intake out");
        telemetry.addLine("GP1 R1 [RB] hold = transfer (waits for speed)");
        telemetry.addLine("GP1 Cross [A] + R1 = transfer feeds anyway");
        telemetry.addLine("GP1 L1 [LB] = flower flap");
        telemetry.addLine("GP1 Options [Start] = shooter on/off");
        telemetry.addLine("GP1 Square [X] = red / blue");
        telemetry.addLine("GP1 Triangle [Y] = auto aim <-> forward");
        telemetry.addLine("GP1 Dpad L/R = turret trim (forward mode)");
        telemetry.addLine("GP1 Share [Back] = clear turret trim");
        telemetry.addLine("Gamepad 2 not needed");
    }
}