package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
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
public abstract class BaseAuto extends NextOpMode {

    // How long the robot stops and runs the intake at the end of path 1 and at the end of path 3 needs to be tuned
    public static double INTAKE_WAIT_SECONDS = 1.5;
    private final Pose START;

    // Path 1
    private final Pose PATH1_POSE;
    private final Pose PATH1_CONTROL1;
    private final Pose PATH1_CONTROL2;

    // Path 2
    private final Pose PATH2_POSE;
    private final Pose PATH2_CONTROL1;
    private final Pose PATH2_CONTROL2;

    // Path 3
    private final Pose PATH3_POSE;
    private final Pose PATH3_CONTROL1;

    // Path 4
    private final Pose PATH4_POSE;
    private final Pose PATH4_CONTROL1;

    // Path 5
    private final Pose PATH5_POSE;
    private final Pose PATH5_CONTROL1;
    private final Pose PATH5_CONTROL2;

    private final FissionRobot robot;
    private final Follower follower;
    private final Command routine;

    public BaseAuto(FissionRobot robot, boolean isBlue) {
        super(robot);
        this.robot = robot;

        follower = robot.getFollower();

        if(isBlue){ // Changes positions and heading based on Alliance Color
            START = new Pose(144-56, 144-9.5, Math.toRadians(90+180));

            // Path 1
            PATH1_POSE = new Pose(144-16, 144-48, Math.toRadians(180+180));
            PATH1_CONTROL1 = new Pose(144-48, 144-16);
            PATH1_CONTROL2 = new Pose(144-32, 144-48);

            // Path 2
            PATH2_POSE = new Pose(144-58, 144-112, Math.toRadians(90+180));
            PATH2_CONTROL1 = new Pose(144-24, 144-52);
            PATH2_CONTROL2 = new Pose(144-14, 144-120);

            // Path 3
            PATH3_POSE = new Pose(144-47, 144-126.17692307692307, Math.toRadians(90+180));
            PATH3_CONTROL1 = new Pose(144-46, 144-110);

            // Path 4
            PATH4_POSE = new Pose(144-58, 144-112, Math.toRadians(90+180));
            PATH4_CONTROL1 = new Pose(144-48, 144-112);

            // Path 5
            PATH5_POSE = new Pose(144-11.169822485207101, 144-116.33727810650889, Math.toRadians(180+180));
            PATH5_CONTROL1 = new Pose(144-40, 144-116);
            PATH5_CONTROL2 = new Pose(144-22, 144-118);
        }else{
            START = new Pose(56, 9.5, Math.toRadians(90));

            // Path 1
            PATH1_POSE = new Pose(16, 48, Math.toRadians(180));
            PATH1_CONTROL1 = new Pose(48, 16);
            PATH1_CONTROL2 = new Pose(32, 48);

            // Path 2
            PATH2_POSE = new Pose(58, 112, Math.toRadians(90));
            PATH2_CONTROL1 = new Pose(24, 52);
            PATH2_CONTROL2 = new Pose(14, 120);

            // Path 3
            PATH3_POSE = new Pose(47, 126.17692307692307, Math.toRadians(90));
            PATH3_CONTROL1 = new Pose(46, 110);

            // Path 4
            PATH4_POSE = new Pose(58, 112, Math.toRadians(90));
            PATH4_CONTROL1 = new Pose(48, 112);

            // Path 5
            PATH5_POSE = new Pose(11.169822485207101, 116.33727810650889, Math.toRadians(180));
            PATH5_CONTROL1 = new Pose(40, 116);
            PATH5_CONTROL2 = new Pose(22, 118);
        }

        follower.setPose(START);

        Path path1 = curve(START, PATH1_CONTROL1, PATH1_CONTROL2, PATH1_POSE).heading(turnBy(START, PATH1_POSE, +90));
        Path path2 = curve(PATH1_POSE, PATH2_CONTROL1, PATH2_CONTROL2, PATH2_POSE).heading(turnBy(PATH1_POSE, PATH2_POSE, +90));
        Path path3 = curve(PATH2_POSE, PATH3_CONTROL1, PATH3_POSE).heading(turnBy(PATH2_POSE, PATH3_POSE, +180));
        Path path4 = curve(PATH3_POSE, PATH4_CONTROL1, PATH4_POSE).heading(turnBy(PATH3_POSE, PATH4_POSE, +180));
        Path path5 = curve(PATH4_POSE, PATH5_CONTROL1, PATH5_CONTROL2, PATH5_POSE).heading(turnBy(PATH4_POSE, PATH5_POSE, -90));

        Path paths2and3 = Paths.path(path2, path3);
        Path paths4and5 = Paths.path(path4, path5);


        routine = sequential(
                robot.getRamp().rampUp(),
                parallel(
                        PedroCommands.follow(follower, path1),
                        robot.getRamp().rampDown()),
                intakeFromFlower(),
                parallel(
                        PedroCommands.follow(follower, paths2and3),
                        robot.getRamp().rampUp(),
                        sequential(
                                waitUntil(() -> follower.pathIndex() != 0),
                                robot.getRamp().rampDown())),
                intakeFromFlower(),
                parallel(
                        PedroCommands.follow(follower, paths4and5),
                        robot.getRamp().rampUp())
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
        Telemetry.log("path index", follower.pathIndex());
    }
}
