package org.firstinspires.ftc.teamcode.robot;


import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;


import androidx.annotation.NonNull;


import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;


import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Brake;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Ramp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;


import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;


import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;
import dev.nextftc.robot.drive.DriveCommands;


// Reference: https://nextftc.dev/robot/nextrobot/
public class FissionRobot implements NextRobot {
    NextMotor frontLeft = new NextMotor("frontLeft");
    NextMotor frontRight = new NextMotor("frontRight");
    NextMotor backLeft = new NextMotor("backLeft");
    NextMotor backRight = new NextMotor("backRight");
    // Built on first use (see buildMechanisms), not here: NextFTC creates this robot once at app
    // startup, before any OpMode has a hardware map.
    private Brake brake;
    private Gate gate;
    private Intake intake;
    private Shooter shooter;
    private Transfer transfer;
    private Ramp ramp;
    private boolean mechanismsBuilt = false;
    private Follower follower;
    public FissionRobot() {}

    // NextRobot and Mechanism have no init hook, so build the mechanisms the first time an
    // OpMode touches them (its constructor, or getMechanisms() before start), like getFollower().
    private void buildMechanisms() {
        if (mechanismsBuilt) return;
        HardwareMap hardwareMap = RobotController.hardwareMap();
        brake = new Brake(hardwareMap);
        gate = new Gate(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        transfer = new Transfer(hardwareMap);
        ramp = new Ramp();
        mechanismsBuilt = true;
    }

    public Brake getBrake(){
        buildMechanisms();
        return brake;
    }
    public Gate getGate(){
        buildMechanisms();
        return gate;
    }
    public Intake getIntake(){
        buildMechanisms();
        return intake;
    }
    public Shooter getShooter(){
        buildMechanisms();
        return shooter;
    }
    public Transfer getTransfer(){
        buildMechanisms();
        return transfer;
    }
    public Ramp getRamp(){
        buildMechanisms();
        return ramp;
    }
    public Follower getFollower(){
        if(follower == null){
            follower = Constants.create(RobotController.hardwareMap());
        }
        return follower;
    }


    @NonNull
    @Override
    public Set<Mechanism> getMechanisms() {
        buildMechanisms();
        return new HashSet<>(Arrays.asList(brake, intake, shooter, transfer, ramp, gate));
    }


    public Command init(){
        buildMechanisms();
        return parallel(
                shooter.shoot(),
                brake.brakeUp(),
                transfer.stop(),
                intake.stop(),
                ramp.rampUp()
        );
    }


    public Command launch(){
        buildMechanisms();
        return sequential(
                shooter.shoot(),
                waitMs(800), // spin up before feeding
                brake.brakeDown(),
                // transfer() never finishes on its own; the deadline cancels it after 2 s
                deadline(waitMs(2000), transfer.transfer()), // Time to shoot
                parallel(
                        shooter.stop(),
                        transfer.stop()
                ),
                brake.brakeUp()
        );
    }
    // Don't know if this works; I'm basing it on example code.
    public void startDrive(Gamepad gamepad){
        DriveCommands.mecanumDriveFieldCentric(
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                gamepad,
                () -> getFollower().pose().heading()
        ).schedule();
    }

    public Command toggleIntake(){
        buildMechanisms();
        if(intake.isIntaking){
            return parallel(
                    intake.outtake(),
                    ramp.rampUp()
            );
        } else {
            return parallel(
                    intake.intake(),
                    ramp.rampDown()
            );
        }
    }

    public Command fullOuttake(){
        buildMechanisms();
        return parallel(
                intake.outtake(),
                transfer.untransfer(),
                ramp.rampUp()
        );
    }

    public Command toggleRamp(){
        buildMechanisms();
        if(ramp.isUp){
            return ramp.rampDown();
        } else {
            return ramp.rampUp();
        }
    }

    public Command toggleBrake(){
        buildMechanisms();
        if(brake.isUp){
            return brake.brakeDown();
        } else {
            return brake.brakeUp();
        }
    }


    // Called once per loop, before any of your mechanisms’ periodic() methods.
    // Use it for robot-wide logic that doesn’t belong to any single mechanism.
    public void periodic() {}


    // reset align(later),
}

