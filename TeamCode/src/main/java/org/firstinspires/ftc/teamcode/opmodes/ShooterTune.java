package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.TesterRobot;
import org.firstinspires.ftc.teamcode.robot.TesterRobot.Test;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/*
 * ShooterTune: tunes the shooter's speed control and measures what a shot does to it.
 * Uses: shooter (+ transfer and brake once they're on the robot). Nothing runs until you press a button.
 *
 * Gamepad 1:
 *   A             toggle shooter on/off (spins to TARGET_RPM)
 *   right bumper  hold to run the transfer (feeds a shot); release to stop it
 *   B             toggle brake
 *
 * Panels: TARGET_RPM, MAX_RPM, TOLERANCE_RPM and Shooter.p / i / d all apply live.
 */
@Configurable
@NextTeleop(name = "ShooterTune", group = "Tester")
public class ShooterTune extends NextOpMode {
    public static double TARGET_RPM = 1000;
    public static double MAX_RPM = 3500;
    // "Back on speed" means within this many RPM of the target
    public static double TOLERANCE_RPM = 50;

    private final TesterRobot robot;
    private final ElapsedTime clock = new ElapsedTime();

    private boolean shooterOn = false;
    private boolean wasInTolerance = false;
    private double lastRpm = 0;

    // Shot measurement: starts when the speed leaves tolerance while the transfer runs,
    // ends when it is back in tolerance.
    private boolean inShot = false;
    private double shotStartSec;
    private double preShotRpm;
    private double minRpm;
    private int shots = 0;
    private double lastDropRpm = Double.NaN;
    private double lastRecoverySec = Double.NaN;

    public ShooterTune(TesterRobot robot) {
        super(robot);
        this.robot = robot;
        robot.setupTest(Test.SHOOT_TUNE);
        robot.setShooterTargetRpm(0); // shooter off at init
    }

    @Override
    public void start() {
        CommandGamepad gp1 = new CommandGamepad(gamepad1);

        gp1.a().onTrue(Commands.instant(() -> shooterOn = !shooterOn));
        // Cancelling the transfer command leaves the motor running, so also stop it on release
        gp1.rightBumper().whileTrue(robot.transferForward()).onFalse(robot.transferStop());
        // lazy: decide up/down when pressed, not when bound
        gp1.b().onTrue(Commands.lazy(robot::toggleBrake));
    }

    @Override
    public void periodic() {
        double safeTarget = Math.min(TARGET_RPM, MAX_RPM);
        robot.setShooterTargetRpm(shooterOn ? safeTarget : 0);

        double now = clock.seconds();
        double target = robot.getShooterTargetRpm();
        double actual = robot.getShooterRpm();
        double error = target - actual;
        boolean inTolerance = Math.abs(error) <= TOLERANCE_RPM;
        boolean feeding = gamepad1.right_bumper;

        if (!shooterOn) {
            inShot = false;
        } else if (!inShot && wasInTolerance && !inTolerance && actual < target && feeding) {
            inShot = true;
            shotStartSec = now;
            preShotRpm = lastRpm;
            minRpm = actual;
        }
        if (inShot) {
            minRpm = Math.min(minRpm, actual);
            if (inTolerance) {
                inShot = false;
                shots++;
                lastDropRpm = preShotRpm - minRpm;
                lastRecoverySec = now - shotStartSec;
            }
        }
        wasInTolerance = inTolerance;
        lastRpm = actual;

        log("Shooter", shooterOn ? "ON" : "off");
        log("Target RPM", fmt(target));
        log("Actual RPM", fmt(actual));
        log("Error RPM", fmt(error));
        log("On speed (within " + fmt(TOLERANCE_RPM) + ")", inTolerance);
        log("Transfer", feeding ? "RUNNING" : "off");
        log("Brake", robot.isBrakeUp() ? "up" : "down");
        log("Shots measured", shots);
        log("Last shot speed drop RPM", fmt(lastDropRpm));
        log("Last shot recovery s", fmt(lastRecoverySec));
        if (inShot) {
            log("Recovering", fmt(now - shotStartSec) + " s");
        }
        Telemetry.log("A shooter | RB feed | B brake");
        PanelsTelemetry.INSTANCE.getTelemetry().update();
    }

    @Override
    public void end() {
        shooterOn = false;
        robot.stopAll(); // shooter target back to 0, transfer stopped
    }

    private static void log(String key, Object value) {
        Telemetry.log(key, value);
        PanelsTelemetry.INSTANCE.getTelemetry().addData(key, value);
    }

    private static String fmt(double value) {
        return Double.isNaN(value) ? "-" : String.format("%.1f", value);
    }
}