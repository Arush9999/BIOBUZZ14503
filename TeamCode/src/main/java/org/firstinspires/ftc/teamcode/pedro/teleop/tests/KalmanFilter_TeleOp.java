package org.firstinspires.ftc.teamcode.pedro.teleop.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.teleop.BIOBUZZ_TeleOp;

/**
 * Same as BIOBUZZ teleop, starting at the corner reset pose.
 * Pedro odometry is fused with Arducam hive-tag pose through a Kalman filter,
 * and the turret aims from that fused pose.
 * Init: D-pad Left = Blue, Right = Red.
 */
@TeleOp(name = "Kalman_Filter_Test", group = "Testing")
public class KalmanFilter_TeleOp extends BIOBUZZ_TeleOp {

    @Override
    protected boolean isRedAlliance() {
        return true;
    }

    @Override
    protected boolean selectAllianceInInit() {
        return true;
    }

    @Override
    protected boolean usePoseKalman() {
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
