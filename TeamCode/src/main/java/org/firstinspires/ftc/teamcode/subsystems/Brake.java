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
public class Brake implements Mechanism {
    private final NextFeedbackServo brakeServo;
    private final NextFeedbackServo brakeServo2;
    public Brake(HardwareMap hardwareMap){
        brakeServo = new NextFeedbackServo("brake", new NextAnalogInput("brakeFeedback"));
        brakeServo2 = new NextFeedbackServo("brake2", new NextAnalogInput("brakeFeedback2"));

    }


    public static double downPos = 0.0;
    public static double upPos   = 1.0;

    public static double downAngleDeg = 0.0;   // im not sure if it auto sets to zero where it starts. both these variables probably need to be tuned.
    public static double upAngleDeg   = 90.0;
    public static double tolerance    = 1.5; // if 3 ends up breaking it lower it.
    public boolean isUp = true;

    // moves both servos at once
    private void setBrake(double pos) {
        brakeServo.setPosition(pos);
        brakeServo2.setPosition(pos);
    }

    //public Command gateSwitch() { return instant(() -> (if )}
    public Command brakeUp() {
        isUp = true;
        return instant(() -> setBrake(upPos));
    }
    public Command brakeDown() {
        isUp = false;
        return instant(() -> setBrake(downPos));
    }

    public double getAngleDeg() {
        return brakeServo.getAngle().into(Degrees);
    }

    public boolean isUp() {
        return Math.abs(getAngleDeg() - upAngleDeg) < tolerance;
    }

    public boolean isDown() {
        return Math.abs(getAngleDeg() - downAngleDeg) < tolerance;
    }

    public void periodic() {
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Brake/angle1Deg", getAngleDeg());
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Brake/angle2Deg", brakeServo2.getAngle().into(Degrees));
    }
}