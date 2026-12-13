package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.robot.FissionRobot;

import dev.nextftc.robot.opmode.NextAutonomous;

// EXTRA FIX: new - BaseAuto needs a class per side (NextFTC can't pass "boolean isBlue")
@NextAutonomous(name = "RedAuto", group = "Autonomous")
public class RedAuto extends BaseAuto {
    public RedAuto(FissionRobot robot) {
        super(robot, false);
    }
}
