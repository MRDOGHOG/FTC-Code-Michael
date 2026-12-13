package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * One motor on the bench: the intake (or any motor). Plain FTC SDK: needs only this motor configured,
 * nothing else on the robot.
 *
 * Robot config: the motor's port named "intake" (same name the team's Intake.java uses).
 *
 * Gamepad 1:
 *   A            intake on / off
 *   B (hold)     run it backwards (to spit a ball out / clear a jam)
 *   DPAD UP/DOWN power +/- 0.05
 *   RIGHT TRIGGER  run at however far the trigger is pressed (overrides the rest while held)
 * Screen: power, current (amps: a jam shows as a big jump), and speed if the encoder cable is plugged in.
 */
@TeleOp(name = "Intake Motor Test", group = "Test")
public class IntakeMotorTest extends LinearOpMode {
    public static String NAME = "intake";

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, NAME);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Motor '" + NAME + "' found. Press START, then A to run it.");
        telemetry.update();
        waitForStart();

        boolean on = false, prevA = false, prevUp = false, prevDown = false;
        double power = 0.8, maxAmps = 0;
        while (opModeIsActive()) {
            if (gamepad1.a && !prevA) on = !on;
            if (gamepad1.dpad_up && !prevUp) power = Math.min(1, power + 0.05);
            if (gamepad1.dpad_down && !prevDown) power = Math.max(0.05, power - 0.05);
            prevA = gamepad1.a;
            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;

            double out;
            if (gamepad1.right_trigger > 0.05) out = gamepad1.right_trigger;
            else if (gamepad1.b) out = -power;
            else out = on ? power : 0;
            m.setPower(out);

            double amps = m.getCurrent(CurrentUnit.AMPS);
            maxAmps = Math.max(maxAmps, amps);
            telemetry.addData("power", "%.2f  (%s)", out, gamepad1.b ? "REVERSE" : on ? "ON" : "off");
            telemetry.addData("set power", "%.2f   (dpad up/down)", power);
            telemetry.addData("current", "%.2f A   (max %.2f A)", amps, maxAmps);
            telemetry.addData("speed", "%.0f ticks/s   (0 = no encoder cable)", m.getVelocity());
            telemetry.addLine("A on/off | hold B reverse | right trigger = variable");
            telemetry.update();
        }
        m.setPower(0);
    }
}
