package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/** Manual positional test for both turret servos together. Full 0..1 range, no soft limits. */
@TeleOp(name = "Turret_Both_Servo_Test", group = "Testing")
public class Turret_Both_Servo_Test extends LinearOpMode {

    private static final double POS_STEP = 0.05;

    @Override
    public void runOpMode() throws InterruptedException {
        Servo turretL = hardwareMap.get(Servo.class, "turretL");
        Servo turretR = hardwareMap.get(Servo.class, "turretR");

        double position = 0.5;
        turretL.setPosition(position);
        turretR.setPosition(position);

        telemetry.addLine("Turret BOTH positional (NOT continuous) — PS5");
        telemetry.addLine("Cross/Circle = +/-0.05   Square = 0   Triangle = 1   Share = 0.5");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        boolean crossWasPressed = false;
        boolean circleWasPressed = false;
        boolean squareWasPressed = false;
        boolean triangleWasPressed = false;
        boolean shareWasPressed = false;

        while (opModeIsActive()) {
            if (gamepad1.square && !squareWasPressed) {
                position = 0.0;
            } else if (gamepad1.triangle && !triangleWasPressed) {
                position = 1.0;
            } else if (gamepad1.share && !shareWasPressed) {
                position = 0.5;
            } else if (gamepad1.cross && !crossWasPressed) {
                position = Range.clip(position + POS_STEP, 0.0, 1.0);
            } else if (gamepad1.circle && !circleWasPressed) {
                position = Range.clip(position - POS_STEP, 0.0, 1.0);
            }

            crossWasPressed = gamepad1.cross;
            circleWasPressed = gamepad1.circle;
            squareWasPressed = gamepad1.square;
            triangleWasPressed = gamepad1.triangle;
            shareWasPressed = gamepad1.share;

            turretL.setPosition(position);
            turretR.setPosition(position);

            telemetry.addLine("Turret BOTH positional (NOT continuous) — PS5");
            telemetry.addLine("Cross/Circle = +/-0.05   Square = 0   Triangle = 1   Share = 0.5");
            telemetry.addData("servo pos", "%.4f", position);
            telemetry.update();
        }
    }
}
