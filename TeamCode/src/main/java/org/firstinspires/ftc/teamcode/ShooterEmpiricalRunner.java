package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Shooter EMPIRICAL Runner: you pick the numbers, it just runs and measures. (The Auto Runner picks them for you.)
 *
 * Same motors as the Auto Runner: "shooter" (+ "shooter2" if there is one, same power, direction checked on START).
 * On START it spins up to RPM with YOUR kS / kV / P / I and holds it. Drop balls in whenever you want.
 * Each ball: the encoder sees the RPM dip (more than BALL_DIP below target = a ball), and it measures
 *   - how deep the dip went,
 *   - how long until RPM is back within 2% of target (held 0.2 s),
 *   - how far it overshoots on the way back.
 * Screen: the last ball + the average of all balls since you last changed a number.
 * Every ball is added to /sdcard/FIRST/shooter_runs.csv (with the numbers used), so you can compare settings.
 *
 * NO ENCODER CABLE? It still runs, open-loop: at POWER (0..1), or if POWER = 0 at kS + kV x RPM. P/I/D need the
 * encoder so they're off, and balls can't be measured: watch / listen. With 2 motors it can't check which
 * way they turn, so if they fight (buzzing, wheel barely moves) set FLIP2 = 1.
 *
 * D pushes against how fast the RPM is changing (smoothed), so it brakes overshoot. Starts at 0.
 *
 * Change the numbers (LOAD_SAVED = true starts from the Auto Runner's shooter_motor.txt instead):
 *   - in Panels (192.168.43.1:8001 -> Configurables -> ShooterEmpiricalRunner), live while it runs, or
 *   - NO GAMEPAD: from the PC, live, with tune_shooter.bat. It opens shooter_settings.txt in Notepad; save and
 *     close it and the bat sends it to /sdcard/FIRST/shooter_settings.txt. This OpMode checks that file twice a
 *     second and uses the new numbers right away (no reinstall). Lines look like "P = 0.0005".
 *   - in this file: the public static numbers below (then Run again), or
 *   - gamepad 1: X picks which number, DPAD UP/DOWN changes it (gains x1.2 / /1.2, kS +-0.01, RPM +-100),
 *     A spin/stop, B stop.
 */
@Configurable
@TeleOp(name = "Shooter Empirical Runner", group = "Test")
public class ShooterEmpiricalRunner extends ShooterMotorTest {
    public static double RPM = 3000;
    public static double KS = 0, KV = 1.0 / 6000, P = 0.0005, I = 0.0002;
    public static double D = 0;                    // power per (RPM/s); try ~0.00001 and go up/down from there
    public static double BALL_DIP = 0.03;          // RPM this far below target = a ball (encoder noise is ~1%)
    public static double POWER = 0.5;              // no encoder only: just run at this power (0..1). 0 = use kS + kV x RPM
    public static double FLIP2 = 0;                // no encoder only: 1 = run shooter2 the other way (it can't check by itself)
    public static boolean LOAD_SAVED = false;      // true = start from the Auto Runner's shooter_motor.txt instead of the numbers above

    private static boolean loaded = false;
    private static final String[] FIELDS = {"P", "I", "D", "kV", "kS", "RPM"};

    @Override
    public void runOpMode() throws InterruptedException {
        setupHardware();
        if (LOAD_SAVED && !loaded) { telemetry.addLine(loadSaved()); loaded = true; }
        telemetry.addLine("Press START: it checks directions, then spins up. Drop balls in any time.");
        telemetry.update();
        waitForStart();

        readSettings();
        String status = checkDirections();
        if (status.equals("stopped")) return;
        // No encoder: still runs, just open-loop (power = kS + kV x RPM). P/I/D need the encoder, so they're off,
        // and balls can't be measured. Watch / listen to it instead.
        boolean noEnc = !status.startsWith("OK");
        boolean flipped = false;

        boolean spinning = true, pa = false, px = false, pu = false, pd = false;
        int sel = 0, n = 0;
        double sumDip = 0, sumRec = 0, sumOver = 0;
        String last = "no ball yet";
        double[] was = gains();

        // ball event state
        boolean inBall = false;
        long tBall = 0;
        double low = 0, over = 0, backAt = -1, steadySince = -1;
        long t0 = System.nanoTime();

        long nextCheck = 0;
        String fileNote = "";
        while (opModeIsActive()) {
            // numbers sent from the PC (tune_shooter.bat)
            if (System.nanoTime() > nextCheck) { nextCheck = System.nanoTime() + 500_000_000L; String r = readSettings(); if (r != null) fileNote = r; }
            // gamepad edits
            if (gamepad1.a && !pa) { spinning = !spinning; integral = 0; }
            if (gamepad1.b) spinning = false;
            if (gamepad1.x && !px) sel = (sel + 1) % FIELDS.length;
            if (gamepad1.dpad_up && !pu) bump(sel, +1);
            if (gamepad1.dpad_down && !pd) bump(sel, -1);
            pa = gamepad1.a; px = gamepad1.x; pu = gamepad1.dpad_up; pd = gamepad1.dpad_down;

            // numbers changed (gamepad or Panels): start a fresh average
            double[] now = gains();
            if (!java.util.Arrays.equals(now, was)) { n = 0; sumDip = sumRec = sumOver = 0; was = now; inBall = false; }
            kS = noEnc && POWER > 0 ? Math.min(1, POWER) : KS; kV = noEnc && POWER > 0 ? 0 : KV; p = noEnc ? 0 : P; i = noEnc ? 0 : I; d = noEnc ? 0 : D;
            if (noEnc && m2 != null && (FLIP2 != 0) != flipped) {
                flipped = FLIP2 != 0;
                m2.setDirection(flipped ? com.qualcomm.robotcore.hardware.DcMotor.Direction.REVERSE : com.qualcomm.robotcore.hardware.DcMotor.Direction.FORWARD);
            }
            target = spinning ? RPM : 0;
            double pw = control();

            double t = (System.nanoTime() - t0) / 1e9, r = rpm(), e = target > 0 ? (r - target) / target : 0;
            if (noEnc) {
                // nothing to measure
            } else if (target > 0 && !inBall) {
                if (Math.abs(e) < 0.02) { if (steadySince < 0) steadySince = t; } else if (e > -BALL_DIP) steadySince = -1;
                if (steadySince >= 0 && t - steadySince > 0.3 && e < -BALL_DIP) {   // was steady, now a dip: a ball
                    inBall = true; tBall = System.nanoTime(); low = r; over = 0; backAt = -1;
                }
            } else if (inBall) {
                double tb = (System.nanoTime() - tBall) / 1e9;
                if (r < low) { low = r; backAt = -1; }
                over = Math.max(over, e);
                boolean done = false;
                double rec = 3.0;
                if (Math.abs(e) < 0.02) { if (backAt < 0) backAt = tb; if (tb - backAt > 0.2) { done = true; rec = backAt; } }
                else backAt = -1;
                if (tb > 3.0) done = true;
                if (done) {
                    double dip = 1 - low / RPM;
                    n++; sumDip += dip; sumRec += rec; sumOver += Math.max(0, over);
                    last = String.format("dip -%.1f%%  back in %.2f s  overshoot %.1f%%", 100 * dip, rec, 100 * Math.max(0, over));
                    log(dip, low, rec, Math.max(0, over));
                    inBall = false; steadySince = -1;
                }
            }

            if (noEnc) {
                telemetry.addLine(POWER > 0 ? String.format("NO ENCODER: running at POWER %.2f. Change POWER to go faster/slower.", Math.min(1, POWER))
                        : "NO ENCODER: running on kS + kV only. P/I/D are off and balls aren't measured.");
                if (m2 != null) telemetry.addLine("2 motors: make sure they turn the SAME way! If they fight (buzz, wheel barely turns), set FLIP2 = 1.");
            }
            telemetry.addData("status", spinning ? (noEnc ? "running (no encoder)" : inBall ? "BALL - measuring" : "holding, drop a ball any time") : "stopped (A = spin)");
            telemetry.addData("RPM", "%.0f   (target %.0f)", r, target);
            telemetry.addData("power", "%.2f", pw);
            telemetry.addData("last ball", last);
            telemetry.addData("average", n == 0 ? "-" : String.format("%d balls: dip -%.1f%%  back in %.2f s  overshoot %.1f%%",
                    n, 100 * sumDip / n, sumRec / n, 100 * sumOver / n));
            telemetry.addData("numbers", "%sP %.7f  %sI %.7f  %sD %.7f  %skV %.7f  %skS %.4f  %sRPM %.0f",
                    sel == 0 ? ">" : "", P, sel == 1 ? ">" : "", I, sel == 2 ? ">" : "", D,
                    sel == 3 ? ">" : "", KV, sel == 4 ? ">" : "", KS, sel == 5 ? ">" : "", RPM);
            if (!fileNote.isEmpty()) telemetry.addData("from PC", fileNote);
            telemetry.addLine("change numbers: tune_shooter.bat on the PC (or gamepad X + DPAD, or Panels)");
            telemetry.update();
        }
        setPower(0);
    }

    private static final File SETTINGS = new File("/sdcard/FIRST/shooter_settings.txt");
    private long settingsStamp = -1;

    /** Reloads shooter_settings.txt if it changed. Returns a note for the screen, null if nothing new. */
    private String readSettings() {
        if (!SETTINGS.exists() || SETTINGS.lastModified() == settingsStamp) return null;
        settingsStamp = SETTINGS.lastModified();
        Pattern pat = Pattern.compile("^\\s*(P|I|D|KV|KS|RPM|FLIP2|POWER)\\s*[=:]\\s*([-0-9.eE]+)", Pattern.CASE_INSENSITIVE);
        int got = 0;
        try (BufferedReader rd = new BufferedReader(new FileReader(SETTINGS))) {
            String line;
            while ((line = rd.readLine()) != null) {
                Matcher mt = pat.matcher(line);
                if (!mt.find()) continue;
                double v = Double.parseDouble(mt.group(2));
                switch (mt.group(1).toUpperCase()) {
                    case "P": P = v; break;
                    case "I": I = v; break;
                    case "D": D = v; break;
                    case "KV": KV = v; break;
                    case "KS": KS = v; break;
                    case "FLIP2": FLIP2 = v; break;
                    case "POWER": POWER = Math.max(0, v); break;
                    default: RPM = Math.max(100, v);
                }
                got++;
            }
        } catch (Exception ex) {
            return "couldn't read shooter_settings.txt";
        }
        return String.format("loaded %d numbers at %tT", got, new java.util.Date());
    }

    private double[] gains() { return new double[]{KS, KV, P, I, D, RPM}; }

    private void bump(int sel, int dir) {
        double f = dir > 0 ? 1.2 : 1 / 1.2;
        if (sel == 0) P *= f;
        if (sel == 1) I *= f;
        if (sel == 2) D = D == 0 ? (dir > 0 ? 0.00001 : 0) : (D * f < 0.000001 ? 0 : D * f);
        if (sel == 3) KV *= f;
        if (sel == 4) KS = Math.max(0, KS + 0.01 * dir);
        if (sel == 5) RPM = Math.max(100, RPM + 100 * dir);
    }

    /** Reads kS / kV / p / i from the Auto Runner's /sdcard/FIRST/shooter_motor.txt. */
    private String loadSaved() {
        File f = new File("/sdcard/FIRST/shooter_motor.txt");
        if (!f.exists()) return "No shooter_motor.txt yet: starting from the default numbers.";
        Pattern pat = Pattern.compile("double\\s+(kS|kV|p|i)\\s*=\\s*([-0-9.eE]+)");
        int got = 0;
        try (BufferedReader rd = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = rd.readLine()) != null) {
                Matcher mt = pat.matcher(line);
                if (!mt.find()) continue;
                double v = Double.parseDouble(mt.group(2));
                switch (mt.group(1)) {
                    case "kS": KS = v; break;
                    case "kV": KV = v; break;
                    case "p": P = v; break;
                    default: I = v;
                }
                got++;
            }
        } catch (Exception ex) {
            return "Couldn't read shooter_motor.txt: starting from the default numbers.";
        }
        return "Loaded " + got + " numbers from the Auto Runner (shooter_motor.txt).";
    }

    private void log(double dip, double low, double rec, double over) {
        File f = new File("/sdcard/FIRST/shooter_runs.csv");
        boolean head = !f.exists();
        try (FileWriter w = new FileWriter(f, true)) {
            if (head) w.write("time,kS,kV,p,i,d,target_rpm,dip_pct,low_rpm,recovery_s,overshoot_pct\n");
            w.write(String.format("%tT,%.5f,%.8f,%.8f,%.8f,%.8f,%.0f,%.2f,%.0f,%.3f,%.2f%n",
                    new java.util.Date(), KS, KV, P, I, D, RPM, 100 * dip, low, rec, 100 * over));
        } catch (Exception ignored) {
            // still on screen
        }
    }
}
