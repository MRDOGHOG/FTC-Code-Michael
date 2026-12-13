package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;

import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
@Configurable
public class Ramp implements Mechanism {
    // TODO: change hardware name match the Robot Controller config
    private static final String RAMP_SERVO_NAME = "ramp";

    // TODO: measure positions (0.0 to 1.0)
    // TODO: Which end isUP is unknown. If the ramp moves the wrong way, swap these two.
    public static double RAMP_UP_POSITION = 0.0;
    public static double RAMP_DOWN_POSITION = 0.5;
    public boolean isUp = true;

    private final NextServo rampServo = new NextServo(RAMP_SERVO_NAME);

    public Command rampUp() {
        isUp = true;
        return instant(() -> rampServo.setPosition(RAMP_UP_POSITION));
    }

    public Command rampDown() {
        isUp = false;
        return instant(() -> rampServo.setPosition(RAMP_DOWN_POSITION));
    }

    public void periodic() {
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Ramp/isUp", isUp);
    }
}
