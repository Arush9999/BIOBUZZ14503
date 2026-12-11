package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * DualSense / PS4-compatible feedback for BIOBUZZ teleop:
 * blue blink on pose reset, green glow while aligning, rumble while intaking.
 */
public final class Ps5DriverFeedback {

    private static final long RESET_BLINK_MS = 800;

    private final Gamepad.LedEffect resetBlueBlink = new Gamepad.LedEffect.Builder()
            .addStep(0.0, 0.0, 1.0, 120)
            .addStep(0.0, 0.0, 0.0, 120)
            .addStep(0.0, 0.0, 1.0, 120)
            .addStep(0.0, 0.0, 0.0, 120)
            .addStep(0.0, 0.0, 1.0, 120)
            .addStep(0.0, 0.0, 0.0, 120)
            .build();

    private boolean ledGreen = false;
    private boolean wasIntaking = false;
    private long ledReadyAtMs = 0L;

    public void onReset(Gamepad gamepad) {
        if (gamepad == null) {
            return;
        }
        gamepad.runLedEffect(resetBlueBlink);
        ledReadyAtMs = System.currentTimeMillis() + RESET_BLINK_MS;
        ledGreen = false;
    }

    public void update(Gamepad gamepad, boolean aligning, boolean intaking) {
        if (gamepad == null) {
            return;
        }

        boolean ledFree = System.currentTimeMillis() >= ledReadyAtMs;
        if (ledFree) {
            if (aligning && !ledGreen) {
                gamepad.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                ledGreen = true;
            } else if (!aligning && ledGreen) {
                gamepad.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                ledGreen = false;
            }
        }

        if (intaking && !wasIntaking) {
            gamepad.rumble(0.35, 0.55, Gamepad.RUMBLE_DURATION_CONTINUOUS);
        } else if (!intaking && wasIntaking) {
            gamepad.stopRumble();
        }
        wasIntaking = intaking;
    }

    public void stop(Gamepad gamepad) {
        if (gamepad == null) {
            return;
        }
        gamepad.stopRumble();
        gamepad.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
        ledGreen = false;
        wasIntaking = false;
        ledReadyAtMs = 0L;
    }
}
