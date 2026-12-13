package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Intake implements Mechanism {
    private NextMotor intakeMotor;

    public static double iP = 0.8;
    public static double oP = -0.6;
    public boolean isIntaking = false;

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = new NextMotor("intake");
        intakeMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public Command intake() {
        isIntaking = true;
        return infinite(() -> intakeMotor.setThrottle(iP));
    }
    public Command outtake() {
        isIntaking = false;
        return infinite(() -> intakeMotor.setThrottle(oP));
    }
    public Command stop() {
        isIntaking = false;
        return instant(() -> intakeMotor.setThrottle(0.0));
    }

    public void periodic() {
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Intake/isIntaking", isIntaking);
    }

}

