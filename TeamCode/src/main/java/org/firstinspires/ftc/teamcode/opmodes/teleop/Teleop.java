package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.robot.FissionRobot;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

@NextTeleop(name = "Teleop")
public class Teleop extends NextOpMode {
    private final FissionRobot fissionRobot;
    public Teleop(FissionRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        fissionRobot = robot;
    }

    @Override
    public void start() { // runs after INIT
        fissionRobot.init().schedule();
        fissionRobot.startDrive(gamepad1);

        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        gp1.rightTrigger().isOver(0.2).onTrue(fissionRobot.launch());
    }

    @Override
    public void periodic() {
        if (fissionRobot.getFollower() != null) fissionRobot.getFollower().update(); // runs every update after INIT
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
