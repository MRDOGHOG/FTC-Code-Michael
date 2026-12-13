package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.robot.FissionRobot;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.io.FileWriter;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.BulkReadHook;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;

/**
 * Shooter PID Tune: makes the flywheel hold its speed. Start it and leave it: no buttons, no questions.
 * (Which speed gets the ball IN is a different problem - aiming / where the robot is - not this.)
 *
 * It holds the flywheel at Shooter.shootRPM and keeps knocking the speed down, then times how fast the
 * PID brings it back:
 *   - with balls: every time the flywheel is back at speed it opens the brake and runs the transfer, so the
 *     next ball you drop in goes through (a ball hitting the flywheel is the knock). Aim it somewhere safe.
 *   - no ball within FEED_TIMEOUT_S: it knocks the speed itself (target down 15%, then back up).
 * Each knock it tries p or i a bit higher, then a bit lower, keeps whatever recovered faster (and without
 * overshooting), and takes smaller steps until nothing helps. Then it stops and shows DONE.
 *
 * Results: on the Driver Station, and saved to /sdcard/FIRST/shooter_pid.txt. Copy p and i into
 * Shooter.java (they reset when the OpMode restarts). Gamepad 1 B = pause / resume (optional).
 */
@NextTeleop(name = "Shooter PID Tune")
public class ShooterAdjust extends NextOpMode {
    public static double READY_BAND = 0.02;          // back at speed = within 2% ...
    public static double READY_HOLD_S = 0.4;         // ... for this long
    public static double FEED_TIMEOUT_S = 2.0;       // no ball this long -> knock the speed itself
    public static double STEP_DOWN = 0.85;           // the no-ball knock: target down to 85%, then back

    private enum Step { SETTLING, FEEDING, KNOCK_DOWN, RECOVERING, DONE, PAUSED }

    private final FissionRobot robot;
    private final Shooter shooter;
    private final GainSearch gains = new GainSearch(new double[] {Shooter.p, Shooter.i});
    private final ShotWatcher watch = new ShotWatcher();
    private Step step = Step.SETTLING, beforePause = Step.SETTLING;
    private double t0, stepT, steadyT, lastCost = -1, firstCost = -1;
    private int knocks, balls;
    private boolean prevB;

    public ShooterAdjust(FissionRobot robot) {
        super(robot, BulkReadHook.INSTANCE);
        this.robot = robot;
        this.shooter = robot.getShooter();
    }

    @Override
    public void start() {
        robot.init().schedule();                     // brake up, transfer / intake off
        t0 = System.nanoTime() / 1e9;
        apply(gains.current());
        Shooter.targetRPM = Shooter.shootRPM;
        steadyT = 0;
    }

    @Override
    public void periodic() {
        double t = now();
        double rpm = shooter.getRPM();
        double full = Shooter.shootRPM;
        boolean b = gamepad1.b && !prevB;
        prevB = gamepad1.b;
        if (b) {
            if (step == Step.PAUSED) { step = beforePause == Step.DONE ? Step.DONE : Step.SETTLING; steadyT = t; }
            else { beforePause = step; stopFeed(); step = Step.PAUSED; }
        }

        switch (step) {
            case SETTLING:                            // wait until it holds the speed
                Shooter.targetRPM = full;
                if (Math.abs(rpm - full) > READY_BAND * full) steadyT = t;
                else if (t - steadyT > READY_HOLD_S) {
                    robot.getBrake().brakeDown().schedule();   // let the next ball through
                    robot.getTransfer().transfer().schedule();
                    stepT = t;
                    step = Step.FEEDING;
                }
                break;
            case FEEDING:                             // a ball hits the flywheel = the RPM dips
                if (watch.update(t, rpm, full) || watch.busy()) {
                    stopFeed();
                    balls++;
                    step = Step.RECOVERING;
                } else if (t - stepT > FEED_TIMEOUT_S) {   // no ball: knock it ourselves
                    stopFeed();
                    Shooter.targetRPM = STEP_DOWN * full;
                    stepT = t;
                    steadyT = t;
                    step = Step.KNOCK_DOWN;
                }
                break;
            case KNOCK_DOWN:                          // settle at the lower speed, then jump back up
                if (Math.abs(rpm - Shooter.targetRPM) > READY_BAND * full) steadyT = t;
                if (t - steadyT > READY_HOLD_S || t - stepT > 3.0) {
                    Shooter.targetRPM = full;         // the watcher sees this as a big dip and times the climb
                    step = Step.RECOVERING;
                }
                break;
            case RECOVERING:                          // time how fast the PID brings it back
                if (watch.update(t, rpm, full)) {
                    knocks++;
                    lastCost = ShotWatcher.cost(watch.last);
                    if (firstCost < 0) firstCost = lastCost;
                    gains.report(lastCost);
                    if (gains.done()) {
                        apply(gains.best());
                        save();
                        step = Step.DONE;
                    } else {
                        apply(gains.current());
                        steadyT = t;
                        step = Step.SETTLING;
                    }
                }
                break;
            case DONE:
            case PAUSED:
                Shooter.targetRPM = full;             // keeps holding the speed with the tuned gains
                break;
        }

        Telemetry.log("status", step == Step.DONE ? "DONE - copy p and i into Shooter.java (also saved to /sdcard/FIRST/shooter_pid.txt)"
                : step == Step.PAUSED ? "paused (B to go on)"
                : step == Step.FEEDING ? "drop a ball in (or wait: it knocks the speed itself)"
                : "tuning: " + step);
        Telemetry.log("flywheel", String.format("%.0f RPM (target %.0f)", rpm, Shooter.targetRPM));
        Telemetry.log("p / i", String.format("%.7f / %.7f", Shooter.p, Shooter.i));
        Telemetry.log("progress", gains.status() + String.format("   knocks %d (balls %d)", knocks, balls));
        if (lastCost >= 0)
            Telemetry.log("recovery", String.format("last %.2f s   first %.2f s   (lower = better)", lastCost, firstCost));
    }

    @Override
    public void end() {
        stopFeed();
        if (knocks > 0) save();
    }

    private void apply(double[] g) {
        Shooter.p = g[0];
        Shooter.i = g[1];
    }

    private void stopFeed() {
        robot.getTransfer().stop().schedule();
        robot.getBrake().brakeUp().schedule();
    }

    private double now() { return System.nanoTime() / 1e9 - t0; }

    private void save() {
        double[] g = gains.done() ? gains.best() : new double[] {Shooter.p, Shooter.i};
        try (FileWriter w = new FileWriter("/sdcard/FIRST/shooter_pid.txt")) {
            w.write(String.format("public static double p = %.7f;%npublic static double i = %.7f;%n", g[0], g[1]));
            w.write(String.format("// %s, %d knocks (%d balls), recovery %.2f s -> %.2f s, at %.0f RPM%n",
                    gains.done() ? "settled" : "not finished", knocks, balls, firstCost, lastCost, Shooter.shootRPM));
        } catch (Exception ignored) {
            // still on the Driver Station screen
        }
    }

    // ---- the maths (kept in this file so it's one file to add) ------------------------------------

    /** Spots a knock from the RPM dip and times the recovery. */
    static final class ShotWatcher {
        static final double DIP = 0.05, BAND = 0.02, HOLD_S = 0.2, GIVE_UP_S = 2.0;
        private int state;                 // 0 steady, 1 dipped, 2 back in band
        private double tShot, tBack, maxAfter;
        double[] last;                     // {recovery s, overshoot fraction}

        boolean busy() { return state != 0; }

        /** true when a knock's recovery has just been measured (see last). */
        boolean update(double t, double rpm, double target) {
            if (target <= 0) { state = 0; return false; }
            double e = (rpm - target) / target;
            if (state == 0) {
                if (e < -DIP) { state = 1; tShot = t; maxAfter = 0; }
                return false;
            }
            if (state == 1) {
                if (t - tShot > GIVE_UP_S) return finish(GIVE_UP_S);
                if (Math.abs(e) < BAND) { state = 2; tBack = t; }
                return false;
            }
            maxAfter = Math.max(maxAfter, e);
            if (Math.abs(e) >= BAND) { state = 1; return false; }
            return t - tBack >= HOLD_S && finish(tBack - tShot);
        }

        private boolean finish(double rec) {
            last = new double[] {rec, Math.max(0, maxAfter)};
            state = 0;
            return true;
        }

        /** Recovery time, plus overshoot counted heavily (overshoot = about to oscillate). */
        static double cost(double[] s) { return s[0] + 3 * s[1]; }
    }

    /** Try each gain a bit higher, then lower; keep what helps; smaller steps when nothing does. */
    static final class GainSearch {
        private static final String[] NAMES = {"p", "i"};
        private final double[] val, step;
        private int idx, phase, n;         // phase 0 = measure, 1 = try higher, 2 = try lower
        private double base, sum;

        GainSearch(double[] start) {
            val = start.clone();
            for (int k = 0; k < val.length; k++) if (val[k] <= 0) val[k] = 1e-4;   // can't scale 0
            step = new double[start.length];
            java.util.Arrays.fill(step, 0.3);
        }

        double[] current() {
            double[] v = val.clone();
            if (phase == 1) v[idx] *= 1 + step[idx];
            if (phase == 2) v[idx] *= 1 - step[idx];
            return v;
        }

        double[] best() { return val.clone(); }

        boolean done() {
            for (double s : step) if (s >= 0.04) return false;
            return true;
        }

        String status() {
            return done() ? "settled" : String.format("tuning %s, step %.0f%%, %s", NAMES[idx], 100 * step[idx],
                    phase == 0 ? "measuring" : phase == 1 ? "trying higher" : "trying lower");
        }

        void report(double cost) {
            if (done()) return;
            sum += cost;
            if (++n < 2) return;           // 2 knocks per try (one is noisy)
            double avg = sum / n;
            sum = 0;
            n = 0;
            if (phase == 0) { base = avg; phase = 1; return; }
            if (avg < base) {
                val[idx] *= phase == 1 ? 1 + step[idx] : 1 - step[idx];
                base = avg;
                return;
            }
            if (phase == 1) { phase = 2; return; }
            step[idx] /= 2;
            do { idx = (idx + 1) % val.length; } while (step[idx] < 0.04 && !done());
            phase = 0;
        }
    }
}
