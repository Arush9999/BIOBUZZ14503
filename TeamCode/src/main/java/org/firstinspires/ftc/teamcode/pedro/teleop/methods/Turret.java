package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/** Dual positional turret servos (same command; no wrap through rear). */
public class Turret {

    private final Servo turretL;
    private final Servo turretR;

    private double position = Constants.TURRET_CENTER;
    private double aimDegrees = 0.0;
    private boolean aimLimited = false;

    public Turret(HardwareMap hardwareMap) {
        turretL = hardwareMap.get(Servo.class, "turretL");
        turretR = hardwareMap.get(Servo.class, "turretR");
        setPosition(Constants.TURRET_CENTER);
    }

    public void setPosition(double requested) {
        position = Range.clip(requested, Constants.TURRET_MIN, Constants.TURRET_MAX);
        aimDegrees = positionToAngle(position);
        turretL.setPosition(position);
        turretR.setPosition(position);
    }

    public void holdForward() {
        setPosition(Constants.TURRET_CENTER);
    }

    public void nudge(double delta) {
        setPosition(position + delta);
    }

    public boolean isAimLimited() {
        return aimLimited;
    }

    public double getPosition() {
        return position;
    }

    public double getAimDegrees() {
        return aimDegrees;
    }

    /** Which way the turret points compared to the robot's front, in degrees (+ = turned left). */
    public double getFacingDegrees() {
        return normalizeAngle(-aimDegrees);
    }

    /** Turn the turret toward this angle from the robot's front (+ = left). */
    public void setFacingDegrees(double facingDeg) {
        setAngle(normalizeAngle(-facingDeg));
    }

    public void aimAt(Follower follower, double goalX, double goalY, boolean snap) {
        double targetPos = odometryTargetPosition(follower, goalX, goalY);
        if (snap) {
            aimLimited = targetPos <= Constants.TURRET_MIN || targetPos >= Constants.TURRET_MAX;
            setPosition(targetPos);
            return;
        }
        slewTo(targetPos);
    }

    private void setAngle(double angleDeg) {
        aimDegrees = Range.clip(angleDeg, Constants.turretMinAngle(), Constants.turretMaxAngle());
        setPosition(angleToServo(aimDegrees));
    }

    private double odometryTargetPosition(Follower follower, double goalX, double goalY) {
        Pose pose = follower.pose();
        double headingRad = pose.heading();
        double thetaRobot = Math.toDegrees(headingRad);

        double predictedX = pose.x()
                + Constants.TURRET_OFFSET_X * Math.cos(headingRad)
                - Constants.TURRET_OFFSET_Y * Math.sin(headingRad);
        double predictedY = pose.y()
                + Constants.TURRET_OFFSET_X * Math.sin(headingRad)
                + Constants.TURRET_OFFSET_Y * Math.cos(headingRad);

        double dx = goalX - predictedX;
        double dy = goalY - predictedY;

        double turretTarget = Math.toDegrees(Math.atan2(dy, dx)) - thetaRobot;
        turretTarget = normalizeAngle(turretTarget);
        turretTarget += Constants.TURRET_OFFSET;
        turretTarget = normalizeAngle(turretTarget);
        turretTarget = -turretTarget + Constants.TURRET_POSITION_OFFSET;

        return angleToServo(normalizeAngle(turretTarget));
    }

    private void slewTo(double targetPos) {
        aimLimited = targetPos <= Constants.TURRET_MIN || targetPos >= Constants.TURRET_MAX;
        slewPositionTo(targetPos);
    }

    private void slewPositionTo(double targetPos) {
        targetPos = Range.clip(targetPos, Constants.TURRET_MIN, Constants.TURRET_MAX);
        double delta = targetPos - position;
        delta = Range.clip(delta, -Constants.TURRET_MAX_STEP_POS, Constants.TURRET_MAX_STEP_POS);
        setPosition(position + delta);
    }

    private static double angleToServo(double angle) {
        return Constants.angleToServo(angle);
    }

    private static double positionToAngle(double pos) {
        return Constants.servoToAngle(pos);
    }

    private static double normalizeAngle(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }
}
