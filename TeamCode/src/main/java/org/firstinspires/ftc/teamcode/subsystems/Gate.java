package org.firstinspires.ftc.teamcode.subsystems;

import static dev.nextftc.units.Units.Degrees;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.hardware.actuators.NextFeedbackServo;
import dev.nextftc.hardware.sensors.NextAnalogInput;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Gate implements Mechanism {
    private final NextFeedbackServo gateServo;
    public Gate(HardwareMap hardwareMap){
        gateServo = new NextFeedbackServo("gate", new NextAnalogInput("gateFeedback"));
    }

    public static double downPos = 0.0;
    public static double upPos   = 1.0;

    public static double downAngleDeg = 0.0;   // im not sure if it auto sets to zero where it starts. both these variables probably need to be tuned.
    public static double upAngleDeg   = 90.0;
    public static double tolerance    = 3.0; // if 3 ends up breaking it lower it.

    //public Command gateSwitch() { return instant(() -> (if )}
    public Command gateUp() { return instant(() -> gateServo.setPosition(upPos)); }
    public Command gateDown() { return instant(() -> gateServo.setPosition(downPos)); }

    public double getAngleDeg() {
        return gateServo.getAngle().into(Degrees);
    }

    public boolean isUp() {
        return Math.abs(getAngleDeg() - upAngleDeg) < tolerance;
    }

    public boolean isDown() {
        return Math.abs(getAngleDeg() - downAngleDeg) < tolerance;
    }

    public void periodic() {
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Gate/angleDeg", getAngleDeg());
    }
}