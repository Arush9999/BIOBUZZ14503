package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "BIOBUZZ TeleOp Blue", group = "BIOBUZZ")
public class BIOBUZZ_TeleOp_Blue extends BIOBUZZ_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return false;
    }

    @Override
    protected boolean usePoseKalman() {
        return true;
    }

    @Override
    protected boolean useTurretOdometryAim() {
        return true;
    }
}
