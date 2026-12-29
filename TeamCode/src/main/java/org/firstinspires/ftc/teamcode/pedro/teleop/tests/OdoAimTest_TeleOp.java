package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.BIOBUZZ_TeleOp;

/**
 * Same as BIOBUZZ teleop (drive, shooter, transfer, intake, Y chassis align),
 * but starts at the corner reset pose and enables turret odometry auto-aim.
 * Init: D-pad Left = Blue, Right = Red.
 */
@TeleOp(name = "Odometry_Aim_Test", group = "Testing")
public class OdoAimTest_TeleOp extends BIOBUZZ_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return true;
    }

    @Override
    protected boolean selectAllianceInInit() {
        return true;
    }

    @Override
    protected boolean useTurretOdometryAim() {
        return true;
    }

    @Override
    protected boolean startAtResetPose() {
        return true;
    }
}
