package org.firstinspires.ftc.teamcode.pedro.teleop.methods;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.teleop.constants.Constants;

public class Transfer {

    private final DcMotor transfer;
    private final CRServo melon;
    private double sentMelonPower = Double.NaN;

    public Transfer(HardwareMap hardwareMap) {
        transfer = hardwareMap.dcMotor.get("transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        melon = hardwareMap.get(CRServo.class, "melon");
        setMelon(false);
    }

    public void setPower(double power) {
        transfer.setPower(power);
        setMelon(power > 0.0);
    }

    public void stop() {
        setPower(0);
    }

    private void setMelon(boolean on) {
        double melonPower = on ? Constants.MELON_ON_POWER : 0.0;
        if (melonPower != sentMelonPower) {
            melon.setPower(melonPower);
            sentMelonPower = melonPower;
        }
    }

    public DcMotor getTransfer() {
        return transfer;
    }
}
