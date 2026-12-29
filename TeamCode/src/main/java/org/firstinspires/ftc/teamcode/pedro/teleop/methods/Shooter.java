package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

/**
 * Bang-bang flywheel with hysteresis, ready check, and feed burst offset.
 *
 *   velocity &lt; target − HYSTERESIS → ON_POWER
 *   velocity &gt; target + HYSTERESIS → coast
 *   inside the band                 → hold last state
 */
public class Shooter {

    private final DcMotorEx shooter;

    private boolean running = false;
    private boolean feeding = false;
    private boolean bangOn = false;

    private double velocity = 0.0;
    private double smoothVelocity = 0.0;
    private boolean smoothSeeded = false;
    private double lastPower = 0.0;
    private double sentPower = Double.NaN;
    private double readyTime = 0.0;
    private long lastNs = 0L;
    private String mode = "OFF";

    public Shooter(HardwareMap hardwareMap) {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setDirection(DcMotorEx.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        sendPower(0.0);
    }

    public void setTargetVelocity(double velocity) {
        Constants.SHOOTER_TARGET_VELOCITY = Math.max(0, velocity);
    }

    public double getTargetVelocity() {
        return Constants.SHOOTER_TARGET_VELOCITY;
    }

    public void setRunning(boolean running) {
        this.running = running;
        if (running) {
            bangOn = true;
        } else {
            resetState();
            bangOn = false;
            lastPower = 0.0;
            mode = "OFF";
            sendPower(0.0);
        }
    }

    public void toggle() {
        setRunning(!running);
    }

    public boolean isRunning() {
        return running;
    }

    public void stop() {
        setRunning(false);
    }

    /**
     * Transfer is pushing balls in. Raises target by {@link Constants#SHOOTER_BURST_OFFSET}.
     */
    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    public void update() {
        long now = System.nanoTime();
        double dt = (lastNs == 0L) ? 0.02 : Range.clip((now - lastNs) / 1.0e9, 0.002, 0.1);
        lastNs = now;

        velocity = shooter.getVelocity();
        if (!smoothSeeded) {
            smoothVelocity = velocity;
            smoothSeeded = true;
        } else {
            double alpha = dt / (Math.max(Constants.SHOOTER_SPEED_SMOOTH_SEC, 0.0) + dt);
            smoothVelocity += alpha * (velocity - smoothVelocity);
        }

        double targetVelocity = Constants.SHOOTER_TARGET_VELOCITY;
        if (!running || targetVelocity <= 0) {
            mode = "OFF";
            bangOn = false;
            lastPower = 0.0;
            readyTime = 0.0;
            sendPower(0.0);
            return;
        }

        double target = targetVelocity
                + (feeding ? Math.max(0.0, Constants.SHOOTER_BURST_OFFSET) : 0.0);
        double hyst = Math.max(0.0, Constants.SHOOTER_HYSTERESIS);

        if (velocity < target - hyst) {
            bangOn = true;
        } else if (velocity > target + hyst) {
            bangOn = false;
        }

        mode = bangOn ? "FULL" : "COAST";
        lastPower = bangOn ? Range.clip(Constants.SHOOTER_ON_POWER, 0.0, 1.0) : 0.0;
        sendPower(lastPower);

        boolean inTolerance =
                Math.abs(target - smoothVelocity) <= Constants.SHOOTER_READY_TOL * target;
        readyTime = inTolerance ? readyTime + dt : 0.0;
    }

    /** Smoothed speed within READY_TOL of target for READY_SEC. */
    public boolean atSpeed() {
        return running && readyTime >= Constants.SHOOTER_READY_SEC;
    }

    public double getVelocity() {
        return velocity;
    }

    public double getLastPower() {
        return lastPower;
    }

    /** OFF, FULL, or COAST. */
    public String getMode() {
        return mode;
    }

    public DcMotorEx getShooter() {
        return shooter;
    }

    private void resetState() {
        readyTime = 0.0;
    }

    private void sendPower(double power) {
        if (power != sentPower) {
            shooter.setPower(power);
            sentPower = power;
        }
    }
}
