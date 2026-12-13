package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.teamcode.robot.FissionRobot;

import dev.nextftc.robot.Telemetry;
import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

@Configurable
@NextAutonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends NextOpMode {

    // How long the robot stops and runs the intake at the end of path 1 and at the end of path 3 needs to be tuned
    public static double INTAKE_WAIT_SECONDS = 1.5;
    private static final Pose START = new Pose(56, 9.5, Math.toRadians(90));

    // Path 1
    private static final Pose PATH1_POSE = new Pose(16, 48, Math.toRadians(180));
    private static final Pose PATH1_CONTROL1 = new Pose(48, 16);
    private static final Pose PATH1_CONTROL2 = new Pose(32, 48);

    // Path 2
    private static final Pose PATH2_POSE = new Pose(58, 112, Math.toRadians(90));
    private static final Pose PATH2_CONTROL1 = new Pose(24, 52);
    private static final Pose PATH2_CONTROL2 = new Pose(14, 120);

    // Path 3
    private static final Pose PATH3_POSE = new Pose(47, 126.17692307692307, Math.toRadians(90));
    private static final Pose PATH3_CONTROL1 = new Pose(46, 110);

    // Path 4
    private static final Pose PATH4_POSE = new Pose(58, 112, Math.toRadians(90));
    private static final Pose PATH4_CONTROL1 = new Pose(48, 112);

    // Path 5
    private static final Pose PATH5_POSE = new Pose(11.169822485207101, 116.33727810650889, Math.toRadians(90));
    private static final Pose PATH5_CONTROL1 = new Pose(40, 116);
    private static final Pose PATH5_CONTROL2 = new Pose(22, 118);

    private final FissionRobot robot;
    private final Follower follower;
    private final Command routine;

    // Assumes FissionRobot loads without crashing (Intake/Shooter/Transfer get a real hardwareMap).
    public AutoPath(FissionRobot robot) {
        super(robot);
        this.robot = robot;

        // Assumes getFollower() returns a tuned Follower (Constants.create() is implemented and does not return null).
        follower = robot.getFollower();

        follower.setPose(START);

        Path path1 = curve(START, PATH1_CONTROL1, PATH1_CONTROL2, PATH1_POSE).heading(turnBy(START, PATH1_POSE, +90));
        Path path2 = curve(PATH1_POSE, PATH2_CONTROL1, PATH2_CONTROL2, PATH2_POSE).heading(turnBy(PATH1_POSE, PATH2_POSE, -90));
        Path path3 = curve(PATH2_POSE, PATH3_CONTROL1, PATH3_POSE).heading(turnBy(PATH2_POSE, PATH3_POSE, 0));
        Path path4 = curve(PATH3_POSE, PATH4_CONTROL1, PATH4_POSE).heading(turnBy(PATH3_POSE, PATH4_POSE, 0));
        Path path5 = curve(PATH4_POSE, PATH5_CONTROL1, PATH5_CONTROL2, PATH5_POSE).heading(turnBy(PATH4_POSE, PATH5_POSE, 0));

        // Ramp is down while intaking at a flower and up otherwise (driving to shoot, shooting, parking).
        // Assumes launch() finishes (brake down, shooter on, transfer for 2 s, stop shooter and transfer, brake up)
        // and that the Shooter PID gains are tuned, so each shot actually fires and the routine moves on.
        routine = sequential(
                robot.getRamp().rampUp(),
                parallel(
                        PedroCommands.follow(follower, path1),
                        robot.getRamp().rampDown()),
                intakeFromFlower(),
                parallel(
                        PedroCommands.follow(follower, path2),
                        robot.getRamp().rampUp()),
                robot.launch(), // shoot at (58, 112)
                parallel(
                        PedroCommands.follow(follower, path3),
                        robot.getRamp().rampDown()),
                intakeFromFlower(),
                parallel(
                        PedroCommands.follow(follower, path4),
                        robot.getRamp().rampUp()),
                robot.launch(), // shoot at (58, 112)
                PedroCommands.follow(follower, path5) // ramp stays up
        );
    }

    private Command intakeFromFlower() {
        return sequential(
                // deadline runs the intake until the wait finishes
                deadline(
                        waitMs(INTAKE_WAIT_SECONDS * 1000),
                        robot.getIntake().intake()),
                robot.getIntake().stop());
    }
    private static Interpolator turnBy(Pose from, Pose to, double turnDegrees) {
        double startHeading = from.heading();
        double turn = Math.toRadians(turnDegrees);
        double endHeading = Angle.normalize(startHeading + turn);
        return (curve, t) -> Angle.normalize(startHeading + turn * t);
    }

    @Override
    public void start() {
        routine.schedule();
    }

    @Override
    public void periodic() {
        // update() reads odometry for motor powers
        follower.update();

        Telemetry.log("x", follower.pose().x());
        Telemetry.log("y", follower.pose().y());
        Telemetry.log("heading (rad)", follower.pose().heading());
    }
}