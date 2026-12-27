package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.loop;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

import java.util.List;
import java.util.Vector;
import java.util.function.DoubleSupplier;

public class Drivetrain {

    private final DcMotor LF;
    private final DcMotor LB;
    private final DcMotor RF;
    private final DcMotor RB;

    public Drivetrain(HardwareMap hardwareMap) {
        LF = hardwareMap.dcMotor.get("LF");
        LB = hardwareMap.dcMotor.get("LB");
        RF = hardwareMap.dcMotor.get("RF");
        RB = hardwareMap.dcMotor.get("RB");

        RF.setDirection(DcMotorSimple.Direction.REVERSE);
        RB.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor motor : new DcMotor[]{LF, LB, RF, RB}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setPower(0);
        }
    }

    public void drive(double forward, double strafe, double turn) {
        drive(forward, strafe, turn, true);
    }

    /** @param scaleManualTurn false when {@code turn} is already a closed-loop power. */
    public void drive(double forward, double strafe, double turn, boolean scaleManualTurn) {
        double x = strafe * Constants.STRAFE_MULTIPLIER;
        double rx = scaleManualTurn ? turn * Constants.TURN_MULTIPLIER : turn;

        double denominator = Math.max(Math.abs(forward) + Math.abs(x) + Math.abs(rx), 1);
        double frontLeftPower = (forward + x + rx) / denominator;
        double backLeftPower = (forward - x + rx) / denominator;
        double frontRightPower = (forward - x - rx) / denominator;
        double backRightPower = (forward + x - rx) / denominator;

        setPowers(
                frontLeftPower * Constants.DRIVE_POWER,
                backLeftPower * Constants.DRIVE_POWER,
                frontRightPower * Constants.DRIVE_POWER,
                backRightPower * Constants.DRIVE_POWER
        );
    }

    public void setPowers(double frontLeft, double backLeft, double frontRight, double backRight) {
        LF.setPower(frontLeft);
        LB.setPower(backLeft);
        RF.setPower(frontRight);
        RB.setPower(backRight);
    }

    public void stop() {
        setPowers(0, 0, 0, 0);
    }

    public DcMotor getLF() {
        return LF;
    }

    public DcMotor getLB() {
        return LB;
    }

    public DcMotor getRF() {
        return RF;
    }

    public DcMotor getRB() {
        return RB;
    }

    public Command teleOpCommand(DoubleSupplier forward, DoubleSupplier strafe, DoubleSupplier turn) {
        return infinite(() -> drive(
                forward.getAsDouble(),
                strafe.getAsDouble(),
                turn.getAsDouble()
        ));
    }

    public Command stopCommand() {
        return instant(this::stop);
    }

    public Vector2D calculateRepulsion(Pose2D robotPose, List<CircleObstacle> obstacles) {
        double totalFx = 0;
        double totalFy = 0;

        for (CircleObstacle obs : obstacles) {
            double dx = robotPose.getX(DistanceUnit.INCH) - obs.x;
            double dy = robotPose.getY(DistanceUnit.INCH) - obs.y;
            double distToCenter = Math.hypot(dx, dy);

            // Distance from robot edge (approx 9 in) to obstacle edge
            double surfaceDist = distToCenter - obs.radius - 9.0;

            if (surfaceDist < obs.influenceRadius) {
                // Clamp minimum distance to prevent division by zero or infinite spikes
                double safeDist = Math.max(surfaceDist, 1.0);

                double magnitude = obs.kRep * (1.0 / safeDist - 1.0 / obs.influenceRadius) / (safeDist * safeDist);

                // Normalize direction vector (away from obstacle)
                double ux = dx / distToCenter;
                double uy = dy / distToCenter;

                totalFx += magnitude * ux;
                totalFy += magnitude * uy;
            }
        }
        return Vector2D.cartesian(totalFx, totalFy);
    }

//no gaps like with circle
    // using this
    public Vector2D calculateBoxRepulsion(Pose2D robotPose, List<BoxObstacle> boxes, double robotRadius) {
        double x = robotPose.getX(DistanceUnit.INCH);
        double y = robotPose.getY(DistanceUnit.INCH);
        double totalFx = 0;
        double totalFy = 0;

        for (BoxObstacle box : boxes) {
            // closest point on the box to the robot center
            double cx = Math.max(box.minX, Math.min(x, box.maxX));
            double cy = Math.max(box.minY, Math.min(y, box.maxY));
            double dx = x - cx;
            double dy = y - cy;
            double dist = Math.hypot(dx, dy);

            double ux, uy;
            if (dist < 1e-6) {
                // Center is inside the box (odometry drift): push out through the nearest side.
                double toLeft = x - box.minX, toRight = box.maxX - x;
                double toBottom = y - box.minY, toTop = box.maxY - y;
                double min = Math.min(Math.min(toLeft, toRight), Math.min(toBottom, toTop));
                if (min == toLeft) { ux = -1; uy = 0; }
                else if (min == toRight) { ux = 1; uy = 0; }
                else if (min == toBottom) { ux = 0; uy = -1; }
                else { ux = 0; uy = 1; }
            } else {
                ux = dx / dist;
                uy = dy / dist;
            }

            double surfaceDist = dist - robotRadius;
            if (surfaceDist < box.influenceRadius) {
                double safeDist = Math.max(surfaceDist, 1.0);
                double magnitude = box.kRep * (1.0 / safeDist - 1.0 / box.influenceRadius) / (safeDist * safeDist);
                totalFx += magnitude * ux;
                totalFy += magnitude * uy;
            }
        }
        return Vector2D.cartesian(totalFx, totalFy);
    }

}
