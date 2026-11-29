package org.firstinspires.ftc.teamcode.pedro.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Kalman Filter TeleOp Blue", group = "Pose KF")
public class KalmanFilter_TeleOp_Blue extends KalmanFilter_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return false;
    }
}
