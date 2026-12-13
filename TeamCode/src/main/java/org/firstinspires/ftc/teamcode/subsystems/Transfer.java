package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Transfer implements Mechanism {
    private NextMotor transferMotor;

    public static double tP = 0.8;
    public static double uP = -0.6;
    public boolean isTransferring = false;

    public Transfer(HardwareMap hardwareMap) {
        transferMotor = new NextMotor("transfer");
        transferMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public Command transfer() {
        isTransferring = true;
        return infinite(() -> transferMotor.setThrottle(tP));
    }
    public Command untransfer() {
        isTransferring = false;
        return infinite(() -> transferMotor.setThrottle(uP));
    }
    public Command stop() {
        isTransferring = false;
        return instant(() -> transferMotor.setThrottle(0.0));
    }
}

