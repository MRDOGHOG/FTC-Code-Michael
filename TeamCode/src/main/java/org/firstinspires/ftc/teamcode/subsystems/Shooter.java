package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.control.feedback.PIDController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

@Configurable
public class Shooter implements Mechanism {
    private NextMotor shooterMotor;

    private double output;
    public static double p = 0.0003;
    public static double i = 0.0002; // PLACEHOLDER until Shooter PID Tune
    public static double d = 0.00;
    public static double kV = 1.0 / 6000; // feedforward PLACEHOLDER: full power ~ 6000 RPM
    public static double kS = 0.0; // feedforward: power to get it turning (Shooter Motor Test finds it)
    private double lastP = p, lastI = i, lastD = d;

    private double currentRPM;
    public static double targetRPM = 0.00;
    public static double shootRPM = 3000;
    public static double TICKS_PER_REV = 28; // encoder ticks per motor turn: goBILDA 6000 RPM = 28, 1620 RPM = 103.8
    public static double unshootRPM = -1000;


    PIDController pid = new PIDController(p, i, d);
    //Don't know how to implement PID w/o feedforward, so I just put these parts in


    public Shooter(HardwareMap hardwareMap) {
        shooterMotor = new NextMotor("shooter");
        shooterMotor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public Command shoot()   { return instant(() -> targetRPM = shootRPM); }
    public Command unshoot() { return instant(() -> targetRPM = unshootRPM); }
    public Command stop()    { return instant(() -> targetRPM = 0.0); }

    /** Shooter speed in RPM, as measured by the control loop on its last periodic() run. */
    public double getCurrentRPM() { return currentRPM; }

    @Override
    public void periodic() {
        // 0. apply the current gains, so edits in Panels take effect
        pid.getCoefficients().kP = p;
        pid.getCoefficients().kI = i;
        pid.getCoefficients().kD = d;

        // 1. measure: velocity is ticks/sec, convert to RPM
        currentRPM = shooterMotor.getEncoderVelocity().getMagnitude() / TICKS_PER_REV * 60.0;

        // 2. calculate
        if (p != lastP || i != lastI || d != lastD) { pid = new PIDController(p, i, d); lastP = p; lastI = i; lastD = d; }
        output = Math.signum(targetRPM) * kS + kV * targetRPM + pid.calculate(targetRPM - currentRPM);
        output = Math.max(-1, Math.min(1, output));

        // 3. apply
        shooterMotor.setThrottle(output);

        PanelsTelemetry.INSTANCE.getTelemetry().addData("Shooter/currentRPM", currentRPM);
        PanelsTelemetry.INSTANCE.getTelemetry().addData("Shooter/targetRPM", targetRPM);
    }

    public double getRPM() { return currentRPM; }
}
