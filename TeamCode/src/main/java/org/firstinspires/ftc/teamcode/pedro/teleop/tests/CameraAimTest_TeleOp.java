package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.BIOBUZZ_TeleOp;

/**
 * Same as BIOBUZZ teleop (drive, shooter, transfer, intake, Y chassis align),
 * but the turret auto-aims at the hive from the Arducam.
 * Init: D-pad Left = Blue, Right = Red.
 */
@TeleOp(name = "Camera_Aim_Test", group = "Testing")
public class CameraAimTest_TeleOp extends BIOBUZZ_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return true;
    }

    @Override
    protected boolean selectAllianceInInit() {
        return true;
    }

    @Override
    protected boolean useTurretCameraAim() {
        return true;
    }
}
