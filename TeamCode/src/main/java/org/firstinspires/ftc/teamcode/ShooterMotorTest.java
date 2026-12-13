package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.io.FileWriter;

/**
 * The shooter on its own: the flywheel motor(s) + at least one ENCODER CABLE. Plain FTC SDK,
 * nothing else on the robot needed, NO GAMEPAD NEEDED. Have ~10 balls ready to drop in by hand.
 *
 * Two motors on one flywheel: name them "shooter" and "shooter2" in the config. Both get the same power.
 * If there is no "shooter2" it just runs one motor. On START it first nudges each motor alone at low
 * power to see which way the wheel turns, and flips "shooter2" if it would fight "shooter".
 * Only one of the two needs its encoder cable plugged in (it uses whichever one reads).
 *
 * On START (after a 3 s countdown) it runs the AUTO TUNE by itself. Stop the OpMode any time to cancel.
 * Gamepad 1 (optional):
 *   Y           AUTO TUNE again:
 *                 1. feedforward: spins at 5 fixed powers, fits power -> RPM (kS, kV)            ~10 s
 *                 2. PID with REAL BALLS: holds TARGET_RPM and says "DROP A BALL IN NOW" with a 10 s
 *                    countdown. Drop one ball in by hand. It records the encoder RPM for those 10 s and takes
 *                    the BIGGEST dip as the ball (no fixed threshold), then times how fast the wheel gets
 *                    back to target from the bottom of that dip and how far it overshoots. 2 balls per try;
 *                    it tries p / i a bit higher and lower, keeps what recovers faster, smaller steps until
 *                    nothing helps. No dip at all (under 1%) = no ball: it just asks again.
 *                    Every ball is listed in the .txt (p, i, how deep the dip was, recovery time).
 *                    About 20-25 balls, ~5 min. It moves on 2 s after each ball, no need to wait the 10 s.
 *                 -> DONE: the numbers on screen, also saved to /sdcard/FIRST/shooter_motor.txt
 *   A           spin at TARGET_RPM with the current gains / stop
 *   DPAD UP/DN  TARGET_RPM +/- 100
 *   B           stop everything
 * Screen: target, actual RPM, power, current. If RPM stays 0 while it spins: the encoder cable isn't
 * plugged in (or is in the wrong port), and nothing can be tuned - it can only be tested by eye then.
 */
@TeleOp(name = "Shooter Auto Runner", group = "Test")
public class ShooterMotorTest extends LinearOpMode {
    public static String NAME = "shooter";
    public static String NAME2 = "shooter2";         // second motor on the same flywheel (optional)
    public static boolean TUNE_ON_START = true;
    public static double BALL_WINDOW_S = 10;          // after "DROP A BALL", watch this long; the biggest dip = the ball
    public static double MIN_DIP = 0.01;              // smaller than 1%: that was just noise, no ball -> ask again
    public static double TICKS_PER_REV = 28;         // goBILDA 6000 RPM (1:1) motor; 1620 RPM: 103.8, 1150: 145.1
    public static double TARGET_RPM = 3000;
    public static double[] FF_POWERS = {0.3, 0.45, 0.6, 0.75, 0.9};

    protected DcMotorEx m, m2, enc;
    protected double encSign = 1;               // so + power reads + RPM, whichever encoder is used
    protected double kS = 0, kV = 1.0 / 6000, p = 0.0005, i = 0.0002, integral, target;
    protected long lastNs;
    protected double d = 0, lastRpm = Double.NaN, rpmRate = 0;   // D: only the Empirical Runner uses it (0 here)

    @Override
    public void runOpMode() throws InterruptedException {
        setupHardware();
        telemetry.addLine(TUNE_ON_START ? "Press START: it checks directions, then tunes by itself (~2 min)."
                                        : "START, then Y = auto tune, A = spin, B = stop.");
        telemetry.update();
        waitForStart();

        String status = checkDirections();
        boolean spinning = false, pa = false, py = false, pu = false, pd = false;
        if (TUNE_ON_START && status.startsWith("OK")) {
            long t0 = System.nanoTime();
            while (opModeIsActive() && !gamepad1.b && (System.nanoTime() - t0) / 1e9 < 3) {
                target = 0;
                show(String.format("%s | tuning in %.0f s - keep hands clear", status, 3 - (System.nanoTime() - t0) / 1e9), 0);
            }
            if (opModeIsActive() && !gamepad1.b) status = autoTune();
        }
        while (opModeIsActive()) {
            if (gamepad1.a && !pa) { spinning = !spinning; integral = 0; }
            if (gamepad1.dpad_up && !pu) TARGET_RPM += 100;
            if (gamepad1.dpad_down && !pd) TARGET_RPM = Math.max(100, TARGET_RPM - 100);
            if (gamepad1.b) spinning = false;
            if (gamepad1.y && !py) { status = autoTune(); spinning = false; }
            pa = gamepad1.a; py = gamepad1.y; pu = gamepad1.dpad_up; pd = gamepad1.dpad_down;

            target = spinning ? TARGET_RPM : 0;
            double power = control();
            show(status, power);
        }
        setPower(0);
    }

    /** Finds shooter (+ shooter2), resets encoders, plain power mode. */
    protected void setupHardware() {
        m = hardwareMap.get(DcMotorEx.class, NAME);
        m2 = hardwareMap.tryGet(DcMotorEx.class, NAME2);
        for (DcMotorEx x : motors()) {
            x.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            x.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            x.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        enc = m;
        telemetry.addLine("Found '" + NAME + "'" + (m2 != null ? " and '" + NAME2 + "' (2 motors)" : " (1 motor, no '" + NAME2 + "')"));
    }

    protected DcMotorEx[] motors() { return m2 != null ? new DcMotorEx[]{m, m2} : new DcMotorEx[]{m}; }

    protected void setPower(double pw) { for (DcMotorEx x : motors()) x.setPower(pw); }

    protected double rpm() { return encSign * enc.getVelocity() / TICKS_PER_REV * 60.0; }

    /** Spins each motor alone at low power; picks the encoder that reads, flips shooter2 if it fights shooter. */
    protected String checkDirections() {
        double[] r1 = nudge(m);
        if (r1 == null) return "stopped";
        DcMotorEx[] encs = m2 != null ? new DcMotorEx[]{m, m2} : new DcMotorEx[]{m};
        int e = Math.abs(r1[0]) >= Math.abs(r1[1]) ? 0 : 1;
        if (Math.abs(r1[e]) < 50) { setPower(0); return "no RPM from any encoder: plug in the encoder cable (same port number as the motor)"; }
        enc = encs[e];
        encSign = Math.signum(r1[e]);
        if (m2 == null) return "OK (1 motor)";
        double[] r2 = nudge(m2);
        if (r2 == null) return "stopped";
        if (Math.abs(r2[e]) < 50) return "OK, but '" + NAME2 + "' didn't turn the wheel: check its wiring";
        boolean flip = Math.signum(r2[e]) != Math.signum(r1[e]);
        if (flip) {
            m2.setDirection(m2.getDirection() == DcMotor.Direction.FORWARD ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
            if (e == 1) encSign = -encSign;         // flipping shooter2 also flips its own encoder reading
        }
        return "OK (2 motors" + (flip ? ", flipped '" + NAME2 + "'" : ", same way") + ")";
    }

    /** One motor alone at 20% for 0.8 s; returns RPM seen on [shooter, shooter2] encoders, null if stopped. */
    protected double[] nudge(DcMotorEx x) {
        long t0 = System.nanoTime();
        double[] out = new double[2];
        while (opModeIsActive() && !gamepad1.b && (System.nanoTime() - t0) / 1e9 < 1.6) {
            double t = (System.nanoTime() - t0) / 1e9;
            setPower(0);
            if (t < 0.8) x.setPower(0.2);
            if (t > 0.5 && t < 0.8) {
                out[0] = m.getVelocity() / TICKS_PER_REV * 60.0;
                out[1] = m2 != null ? m2.getVelocity() / TICKS_PER_REV * 60.0 : 0;
            }
            target = 0;
            telemetry.addData("status", "checking which way '" + (x == m ? NAME : NAME2) + "' turns the wheel");
            telemetry.update();
        }
        setPower(0);
        return opModeIsActive() && !gamepad1.b ? out : null;
    }

    /** Feedforward + P + I, every loop. */
    protected double control() {
        long now = System.nanoTime();
        double dt = lastNs == 0 ? 0 : Math.min((now - lastNs) / 1e9, 0.1);
        lastNs = now;
        double out = 0, r = rpm();
        // D acts on how fast the RPM is changing (smoothed: the encoder speed is noisy), not on the error,
        // so changing the target doesn't kick the power
        if (dt > 0 && !Double.isNaN(lastRpm)) rpmRate = 0.7 * rpmRate + 0.3 * (r - lastRpm) / dt;
        lastRpm = r;
        if (target > 0) {
            double err = target - r;
            integral += err * dt;
            if (i > 0) integral = Math.max(-0.3 / i, Math.min(0.3 / i, integral));
            out = kS + kV * target + p * err + i * integral - d * rpmRate;
        } else {
            integral = 0;
        }
        out = Math.max(-1, Math.min(1, out));
        setPower(out);
        return out;
    }

    protected void show(String status, double power) {
        telemetry.addData("status", status);
        telemetry.addData("RPM", "%.0f   (target %.0f)", rpm(), target);
        double amps = 0;
        for (DcMotorEx x : motors()) amps += x.getCurrent(CurrentUnit.AMPS);
        telemetry.addData("power", "%.2f   current %.1f A (all motors)", power, amps);
        telemetry.addData("gains", "kS %.4f  kV %.7f  p %.7f  i %.7f", kS, kV, p, i);
        telemetry.addLine("Y auto tune | A spin/stop | dpad target +-100 | B stop");
        telemetry.update();
    }

    /** Runs the whole tune; B stops it. Returns the status line. */
    private String autoTune() {
        // 1. feedforward: fixed powers, average RPM over the last 0.5 s of each
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (double pw : FF_POWERS) {
            long t0 = System.nanoTime();
            double sum = 0;
            int n = 0;
            while (opModeIsActive() && !gamepad1.b && (System.nanoTime() - t0) / 1e9 < 1.5) {
                setPower(pw);
                if ((System.nanoTime() - t0) / 1e9 > 1.0) { sum += rpm(); n++; }
                target = 0;
                show("1/2 feedforward: power " + pw, pw);
            }
            if (gamepad1.b || !opModeIsActive()) { setPower(0); return "stopped"; }
            double r = sum / Math.max(n, 1);
            sx += pw; sy += r; sxx += pw * pw; sxy += pw * r;
        }
        int k = FF_POWERS.length;
        double a = (k * sxy - sx * sy) / (k * sxx - sx * sx), b = (sy - a * sx) / k;
        if (a < 100) { setPower(0); return "RPM didn't follow the power: encoder cable plugged in? TICKS_PER_REV right?"; }
        kV = 1 / a;
        kS = -b / a;
        if (p <= 0) p = 2 * kV;
        if (i <= 0) i = 2 * kV;

        // 2. PID: one real ball at a time, time the climb back, coordinate search on p and i
        double[] val = {p, i}, step = {0.3, 0.3};
        int idx = 0, phase = 0, nk = 0, knocks = 0;
        double base = 0, sum = 0, first = -1, last = -1;
        while (opModeIsActive() && !gamepad1.b && (step[0] >= 0.08 || step[1] >= 0.08)) {
            double[] v = val.clone();
            if (phase == 1) v[idx] *= 1 + step[idx];
            if (phase == 2) v[idx] *= 1 - step[idx];
            p = v[0];
            i = v[1];
            double c = ballShot();
            if (c < 0) break;
            knocks++;
            if (first < 0) first = c;
            last = c;
            sum += c;
            if (++nk < 2) continue;                    // 2 balls per try
            double avg = sum / nk;
            sum = 0;
            nk = 0;
            if (phase == 0) { base = avg; phase = 1; continue; }
            if (avg < base) { val[idx] = v[idx]; base = avg; continue; }
            if (phase == 1) { phase = 2; continue; }
            step[idx] /= 2;
            idx = step[1 - idx] >= 0.08 ? 1 - idx : idx;
            phase = 0;
        }
        p = val[0];
        i = val[1];
        target = 0;
        setPower(0);
        save(knocks, first, last);
        return String.format("DONE (%d balls, recovery %.2f s -> %.2f s): copy kS kV p i into Shooter.java", balls, first, last);
    }

    private int balls = 0;
    private final StringBuilder shots = new StringBuilder();

    /**
     * One real ball. Holds the target and records RPM for BALL_WINDOW_S while you drop a ball in.
     * The ball = the biggest dip in that window (no fixed threshold). Then from the bottom of the dip:
     * how long until RPM is back within 2% of target (held 0.2 s), and how far it overshoots.
     * Returns recovery + 3 x overshoot (lower = better), -1 if stopped.
     */
    private double ballShot() {
        while (opModeIsActive() && !gamepad1.b) {
            target = TARGET_RPM;
            if (!holdUntilSteady(target, 3.0)) return -1;
            java.util.ArrayList<double[]> tr = new java.util.ArrayList<>();
            long t0 = System.nanoTime();
            int iMin = 0;
            while (opModeIsActive() && !gamepad1.b) {
                double pw = control(), t = (System.nanoTime() - t0) / 1e9;
                tr.add(new double[]{t, rpm()});
                if (tr.get(tr.size() - 1)[1] < tr.get(iMin)[1]) iMin = tr.size() - 1;
                double tLow = tr.get(iMin)[0];
                boolean ballSeen = tr.get(iMin)[1] < target * (1 - MIN_DIP);
                if (ballSeen && t >= tLow + 2.0) break;                     // ball in and 2 s of recovery recorded: done early
                if (t >= Math.max(BALL_WINDOW_S, tLow + 2.0)) break;
                show(String.format(">>> DROP A BALL IN NOW <<<  %.0f s left   (try p %.7f i %.7f)",
                        Math.max(0, BALL_WINDOW_S - t), p, i), pw);
            }
            if (!opModeIsActive() || gamepad1.b) return -1;
            double low = tr.get(iMin)[1], tLow = tr.get(iMin)[0];
            if (low > target * (1 - MIN_DIP)) continue;   // flat the whole time: nobody dropped a ball, ask again
            double over = 0, backAt = -1, rec = -1;
            for (int k = iMin; k < tr.size(); k++) {
                double t = tr.get(k)[0] - tLow, e = (tr.get(k)[1] - target) / target;
                over = Math.max(over, e);
                if (rec < 0) {
                    if (Math.abs(e) < 0.02) { if (backAt < 0) backAt = t; if (t - backAt > 0.2) rec = backAt; }
                    else backAt = -1;
                }
            }
            if (rec < 0) rec = 2.0;
            balls++;
            shots.append(String.format("//   ball %-3d p %.7f i %.7f  dip to %.0f RPM (-%.1f%%)  back in %.2f s  overshoot %.1f%%%n",
                    balls, p, i, low, 100 * (1 - low / target), rec, 100 * over));
            return rec + 3 * over;
        }
        return -1;
    }

    protected boolean holdUntilSteady(double tgt, double maxS) {
        long t0 = System.nanoTime();
        double steady = -1;
        while (opModeIsActive() && !gamepad1.b) {
            control();
            double t = (System.nanoTime() - t0) / 1e9;
            if (Math.abs(rpm() - tgt) < 0.02 * TARGET_RPM) { if (steady < 0) steady = t; if (t - steady > 0.4) return true; }
            else steady = -1;
            if (t > maxS) return true;                // good enough: move on
            show("2/2 PID: getting to speed", m.getPower());
        }
        return false;
    }

    private void save(int knocks, double first, double last) {
        try (FileWriter w = new FileWriter("/sdcard/FIRST/shooter_motor.txt")) {
            w.write("// Shooter Motor Test results - paste these into Shooter.java (replace the old lines):\n");
            w.write(String.format("    public static double kS = %.5f;%n", kS));
            w.write(String.format("    public static double kV = %.8f;%n", kV));
            w.write(String.format("    public static double p = %.8f;%n", p));
            w.write(String.format("    public static double i = %.8f;%n", i));
            w.write(String.format("// motor \"%s\"" + (m2 != null ? " + \"" + NAME2 + "\"" : "") + ", TICKS_PER_REV %.1f, tuned at %.0f RPM, %d balls, recovery %.2f s -> %.2f s%n",
                    NAME, TICKS_PER_REV, TARGET_RPM, knocks, first, last));
            w.write("// every ball, in order:\n");
            w.write(shots.toString());
        } catch (Exception ignored) {
            // still on the Driver Station screen
        }
    }
}
