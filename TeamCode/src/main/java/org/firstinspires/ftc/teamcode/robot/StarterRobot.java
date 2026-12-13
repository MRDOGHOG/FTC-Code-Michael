package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.drive.DriveCommands;

public class StarterRobot implements NextRobot {
    private Follower follower;
    NextMotor frontLeft = new NextMotor("frontLeft");
    NextMotor frontRight = new NextMotor("frontRight");
    NextMotor backLeft = new NextMotor("backLeft");
    NextMotor backRight = new NextMotor("backRight");

    public StarterRobot() {
    }

    public Follower getFollower() {
        if (follower == null) {
            follower = Constants.create(RobotController.hardwareMap());
        }
        return follower;
    }

    public void startDrive(Gamepad gamepad) {
        DriveCommands.mecanumDriveFieldCentric(
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                gamepad,
                () -> getFollower() == null ? 0.0 : getFollower().pose().heading()
        ).schedule();
    }

    public void periodic() {}
}
