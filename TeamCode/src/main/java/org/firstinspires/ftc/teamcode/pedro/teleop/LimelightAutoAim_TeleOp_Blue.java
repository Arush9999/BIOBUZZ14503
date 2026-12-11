package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight AutoAim TeleOp Blue", group = "BIOBUZZ")
public class LimelightAutoAim_TeleOp_Blue extends LimelightAutoAim_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
