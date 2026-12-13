package org.firstinspires.ftc.teamcode.robot;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Brake;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.HashSet;
import java.util.Set;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

/*
 * To use the tester: remove @Disabled here, add @Disabled to FissionRobot, rebuild.
 * NEVER commit that flip. main must keep FissionRobot active.
 */
@Disabled
public class TesterRobot implements NextRobot {

    public enum Test {
        SHOOT_TUNE,
        INTAKE_TRANSFER,
        DRIVETRAIN,
        LOCALIZATION
    }

    private Test currentTest;

    private Intake intake;
    private Shooter shooter;
    private Transfer transfer;
    private Brake brake;
    private Follower follower;
    private NextMotor[] driveMotors;

    private static final String[] DRIVE_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    // Must match Constants
    private static final String[] DRIVE_DIRECTIONS = {"REVERSE", "FORWARD", "REVERSE", "FORWARD"};

    private boolean shooterOn = false;
    private boolean intaking = false;
    private boolean transferring = false;

    public TesterRobot() {}

    // ---------- Setup ----------
    public void setupTest(Test test) {
        currentTest = test;

        // clear the last test
        shooter = null; intake = null; transfer = null; brake = null;
        follower = null; driveMotors = null;
        shooterOn = false; intaking = false; transferring = false;

        HardwareMap hardwareMap = RobotController.hardwareMap();

        if (test == Test.SHOOT_TUNE) {
            shooter = new Shooter(hardwareMap);
            // Add these once they're on the robot:
            // transfer = new Transfer(hardwareMap);
            // brake = new Brake(hardwareMap);
        } else if (test == Test.INTAKE_TRANSFER) {
            intake = new Intake(hardwareMap);
            transfer = new Transfer(hardwareMap);
        } else if (test == Test.DRIVETRAIN) {
            driveMotors = new NextMotor[DRIVE_NAMES.length];
            for (int i = 0; i < DRIVE_NAMES.length; i++) {
                driveMotors[i] = new NextMotor(DRIVE_NAMES[i]);
            }
        } else if (test == Test.LOCALIZATION) {
            follower = Constants.create(hardwareMap);
        }
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        Set<Mechanism> mechanisms = new HashSet<>();
        if (shooter != null) mechanisms.add(shooter);
        if (intake != null) mechanisms.add(intake);
        if (transfer != null) mechanisms.add(transfer);
        if (brake != null) mechanisms.add(brake);
        return mechanisms;
    }

    public void stopAll() {
        if (shooter != null) setShooterTargetRpm(0);
        if (transfer != null) transfer.stop().schedule();
        if (intake != null) intake.stop().schedule();
        stopDriveMotors();
    }

    private static Command nothing() {
        return Commands.instant(() -> {});
    }

    // ---------- Shooter ----------
    public void setShooterTargetRpm(double rpm) {
        if (shooter == null) return;
        Shooter.targetRPM = rpm;
    }

    public double getShooterTargetRpm() {
        if (shooter == null) return 0;
        return Shooter.targetRPM;
    }

    public double getShooterRpm() {
        if (shooter == null) return 0;
        return shooter.getCurrentRPM();
    }

    public Command transferForward() {
        if (transfer == null) return nothing();
        return transfer.transfer();
    }

    public Command transferStop() {
        if (transfer == null) return nothing();
        return transfer.stop();
    }

    public boolean isBrakeUp() {
        return brake != null && brake.isUp;
    }

    public Command toggleBrake() {
        if (brake == null) return nothing();
        return Commands.lazy(() -> {
            if (brake.isUp) {
                return brake.brakeDown();
            } else {
                return brake.brakeUp();
            }
        });
    }

    // ---------- Toggles ----------
    public Command toggleShoot() {
        if (currentTest != Test.SHOOT_TUNE) return nothing();
        return Commands.lazy(() -> {
            if (shooterOn) {
                return sequential(Commands.instant(() -> shooterOn = false), shooter.stop());
            } else {
                return sequential(Commands.instant(() -> shooterOn = true), shooter.shoot());
            }
        });
    }

    public Command toggleIntake() {
        if (currentTest != Test.INTAKE_TRANSFER) return nothing();
        return Commands.lazy(() -> {
            if (intaking) {
                return sequential(Commands.instant(() -> intaking = false), intake.outtake());
            } else {
                return sequential(Commands.instant(() -> intaking = true), intake.intake());
            }
        });
    }

    public Command toggleTransfer() {
        if (currentTest != Test.INTAKE_TRANSFER) return nothing();
        return Commands.lazy(() -> {
            if (transferring) {
                return sequential(Commands.instant(() -> transferring = false), transfer.untransfer());
            } else {
                return sequential(Commands.instant(() -> transferring = true), transfer.transfer());
            }
        });
    }

    // ---------- Drivetrain ----------
    public String[] getDriveMotorNames() {
        return DRIVE_NAMES;
    }

    public String getDriveMotorDirection(int i) {
        return DRIVE_DIRECTIONS[i];
    }

    public void setDriveMotorThrottle(int i, double power) {
        if (driveMotors == null) return;
        driveMotors[i].setThrottle(power);
    }

    public void stopDriveMotors() {
        if (driveMotors == null) return;
        for (NextMotor m : driveMotors) m.setThrottle(0);
    }

    public Command fieldCentricDrive(Gamepad gamepad) {
        // TODO: copy FissionRobot.startDrive's body here, using a follower and gamepad
        return nothing();
    }

    // ---------- Pedro ----------
    public Follower getFollower() {
        if (follower == null) throw new IllegalStateException("This test has no follower");
        return follower;
    }
}