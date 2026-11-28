package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_BURST_OFFSET;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS_STEP;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_ON_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_STEP;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_TARGET_VELOCITY;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_HEADING_DEG;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_X;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.START_Y;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TRANSFER_SHOOT_POWER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_CENTER;
import static org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.TURRET_STEP;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.misc.Constants;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Drivetrain;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.FlowerFlap;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Intake;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Shooter;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Transfer;
import org.firstinspires.ftc.teamcode.pedro.teleop.methods.Turret;

/**
 * BIOBUZZ teleop controls + live bang-bang tuning.
 * Dpad Up/Down = target speed · Dpad Left/Right = hysteresis.
 * Copy final values back into Constants after tuning.
 */
@TeleOp(name = "Shooter BangBang TeleOp Test", group = "Testing")
public class Shooter_BangBang_TeleOp_Test extends OpMode {

    private Follower follower;
    private Drivetrain drive;
    private Intake intake;
    private Transfer transfer;
    private FlowerFlap flowerFlap;
    private Shooter shooter;
    private Turret turret;

    private boolean lastShooterToggle = false;
    private boolean lastFlowerFlap = false;
    private boolean lastResetPose = false;
    private boolean lastTurretCenterA = false;
    private boolean lastTurretCenterY = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastLeft = false;
    private boolean lastRight = false;

    private boolean feeding = false;
    private double transferPower = 0.0;

    @Override
    public void init() {
        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));

        drive = new Drivetrain(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flowerFlap = new FlowerFlap(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        turret.clearTrim();
        turret.setPosition(TURRET_CENTER);

        telemetry.addLine("SHOOTER BANGBANG TELEOP TEST");
        telemetry.addLine("Same controls as BIOBUZZ TeleOp");
        telemetry.addLine("Dpad U/D = target ±" + (int) SHOOTER_TARGET_STEP);
        telemetry.addLine("Dpad L/R = hysteresis ±" + (int) SHOOTER_HYSTERESIS_STEP);
        addControls();
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  on %.2f  burst %.0f",
                SHOOTER_TARGET_VELOCITY, SHOOTER_HYSTERESIS, SHOOTER_ON_POWER, SHOOTER_BURST_OFFSET);
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setRunning(true);
        turret.setPosition(TURRET_CENTER);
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
                infinite(this::updateFeed),
                infinite(this::updateManualTurret),
                infinite(this::handleButtons),
                infinite(this::showTelemetry)
        ));
    }

    @Override
    public void loop() {
        follower.update();
        shooter.update();
        Scheduler.execute();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        intake.stop();
        transfer.stop();
        shooter.stop();
        drive.stop();
    }

    private void updateFeed() {
        boolean intakeActive = intake.isActive(gamepad1.right_trigger, gamepad1.left_trigger);
        feeding = gamepad1.right_bumper;

        shooter.setFeeding(feeding && shooter.isRunning());

        if (feeding) {
            transferPower = TRANSFER_SHOOT_POWER;
        } else if (intakeActive) {
            transferPower = -TRANSFER_REVERSE_POWER;
        } else {
            transferPower = 0.0;
        }
        transfer.setPower(transferPower);
    }

    private void handleButtons() {
        boolean shooterToggle = gamepad1.start || gamepad1.options;
        if (shooterToggle && !lastShooterToggle) {
            shooter.toggle();
        }
        lastShooterToggle = shooterToggle;

        boolean flowerToggle = gamepad1.left_bumper;
        if (flowerToggle && !lastFlowerFlap) {
            flowerFlap.toggle();
        }
        lastFlowerFlap = flowerToggle;

        boolean resetPose = gamepad1.back || gamepad1.share;
        if (resetPose && !lastResetPose) {
            follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
        }
        lastResetPose = resetPose;

        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;

        if (up && !lastUp) {
            shooter.setTargetVelocity(shooter.getTargetVelocity() + SHOOTER_TARGET_STEP);
        }
        if (down && !lastDown) {
            shooter.setTargetVelocity(Math.max(0, shooter.getTargetVelocity() - SHOOTER_TARGET_STEP));
        }
        if (right && !lastRight) {
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS +=
                    SHOOTER_HYSTERESIS_STEP;
        }
        if (left && !lastLeft) {
            org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants.SHOOTER_HYSTERESIS =
                    Math.max(0, SHOOTER_HYSTERESIS - SHOOTER_HYSTERESIS_STEP);
        }

        lastUp = up;
        lastDown = down;
        lastLeft = left;
        lastRight = right;
    }

    private void updateManualTurret() {
        if (gamepad1.x) {
            turret.nudge(-TURRET_STEP);
        }
        if (gamepad1.b) {
            turret.nudge(TURRET_STEP);
        }

        boolean centerA = gamepad1.a;
        boolean centerY = gamepad1.y;
        if ((centerA && !lastTurretCenterA) || (centerY && !lastTurretCenterY)) {
            turret.clearTrim();
            turret.setPosition(TURRET_CENTER);
        }
        lastTurretCenterA = centerA;
        lastTurretCenterY = centerY;
    }

    private String shooterStatus() {
        if (!shooter.isRunning()) {
            return "OFF";
        }
        if (feeding) {
            return "FEEDING";
        }
        return shooter.atSpeed() ? "READY" : "SPINNING UP";
    }

    private void showTelemetry() {
        Pose pose = follower.pose();

        telemetry.addLine("===== SHOOTER BANGBANG TELEOP TEST =====");
        telemetry.addData("Shooter", shooterStatus());
        telemetry.addData("Speed / tgt", "%.0f / %.0f",
                shooter.getVelocity(), shooter.getTargetVelocity());
        telemetry.addData("Hysteresis ±", "%.0f  (Dpad L/R)", SHOOTER_HYSTERESIS);
        telemetry.addData("Power", "%.2f (%s)", shooter.getLastPower(), shooter.getMode());
        telemetry.addData("Shot speeds", shooter.shotSpeedsText());
        telemetry.addData("Shot spread", "%.1f %% (drop %.1f %%)",
                shooter.getShotSpreadPercent(), shooter.getShotDropPercent());
        telemetry.addData("Recovery s", shooter.shotRecoveryText());
        telemetry.addData("Battery", "%.2f V", shooter.getBatteryVoltage());
        telemetry.addData("Bang-bang", "tgt %.0f  hyst ±%.0f  on %.2f  burst %.0f",
                SHOOTER_TARGET_VELOCITY, SHOOTER_HYSTERESIS, SHOOTER_ON_POWER, SHOOTER_BURST_OFFSET);
        telemetry.addData("Transfer", "%.2f", transferPower);
        telemetry.addData("Turret", "MANUAL  pos %.3f  deg %.1f",
                turret.getPosition(), turret.getAimDegrees());
        telemetry.addData("Pose", "%.1f, %.1f @ %.0f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        addControls();
        telemetry.update();
    }

    private void addControls() {
        telemetry.addLine("----- CONTROLS -----");
        telemetry.addLine("Sticks = drive | RT/LT = intake | RB = transfer | LB = flap");
        telemetry.addLine("Start = shooter | A/Y = turret 0.5 | X/B = turret nudge");
        telemetry.addLine("Dpad U/D = target speed | Dpad L/R = hysteresis");
        telemetry.addLine("Share = reset pose + turret center");
    }
}
