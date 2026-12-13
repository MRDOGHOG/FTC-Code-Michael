package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.robot.FissionRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

// was: extends AutoPath (always red), no annotation, and built a 2nd FissionRobot
@NextAutonomous(name = "BlueAuto", group = "Autonomous")
public class BlueAuto extends BaseAuto {
    public BlueAuto(FissionRobot robot) {
        super(robot, true);
    }
}
