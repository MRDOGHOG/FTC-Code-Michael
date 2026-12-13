package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.ivy.Scheduler;

import org.firstinspires.ftc.teamcode.robot.StarterRobot;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;
import dev.nextftc.robot.triggers.Trigger;

@NextTeleop(name = "StarterTeleop")
public class StarterTeleop extends NextOpMode {
    private final StarterRobot starterRobot;
    public StarterTeleop(StarterRobot starterRobot){
        super(starterRobot);
        this.starterRobot = starterRobot;

        Scheduler.reset();
    }

    @Override
    public void start() {
        Trigger.Companion.getDefaultEventLoop().clear();

        CommandGamepad gp1 = new CommandGamepad(gamepad1);
        CommandGamepad gp2 = new CommandGamepad(gamepad2);

        starterRobot.startDrive(gamepad1);
    }

    @Override
    public void periodic() { // runs every update after INIT
        Telemetry.log("running");
        // need add telemetry to other subsystems
        // TODO: re-enable once we get constants
        // telemetry.addData("Intake Speed", fissionRobot.getIntake().getSpeed());
        // telemetry.addData("Bucket Position", fissionRobot.getTransfer().getRampServo().getPosition());
        // telemetry.addData("Launcher Motor Velocity", fissionRobot.getLauncher().getLauncherMotor().getEncoderVelocity().into(RotationsPerMinute));

        telemetry.update();
    }

    @Override
    public void end() { // runs after STOP

    }

}
