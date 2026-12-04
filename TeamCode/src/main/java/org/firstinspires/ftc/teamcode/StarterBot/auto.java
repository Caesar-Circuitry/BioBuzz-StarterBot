package org.firstinspires.ftc.teamcode.StarterBot;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Q3 Auto", group = "Competition")
public class auto extends LinearOpMode {
    private static final double LAUNCH_WAIT_MS = 4500;
    private static final double FEED_POWER = 1.0;
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose start = p.of(57.9, 8.5, -90);
    private final Pose point1 = p.of(58, 10, -90);
    private final Pose point2 = p.of(10.5, 96, -90);
    private final Pose point2Control1 = p.of(21.5, 37.5, 0);

    private Follower follower;
    private launcher shooter;

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            telemetry.addLine("Pedro follower is not initializing.");
            telemetry.update();
            return;
        }
        shooter = new launcher(hardwareMap);

        follower.setPose(start);
        follower.update();
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            shooter.update();
            shooter.feed(false, FEED_POWER);

            Pose pose = follower.pose();
            telemetry.addData("x", pose.x());
            telemetry.addData("y", pose.y());
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
            telemetry.addData("Flywheel velocity", shooter.getFilteredVelocity());
            telemetry.addData("Flywheel ready", shooter.isReady());
            telemetry.addData("Feeding", shooter.isFeeding());
            if (follower.currentPath() != null) {
                telemetry.addData("Distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        shooter.stop();
    }

    public Command autoRoutine() {
        return sequential(
                instant(() -> shooter.rev(launcher.TARGET_VELOCITY)),
                follow(follower, path1()),

                // Stay still and launch  pollen for 4.5 sec
                instant(() -> shooter.setFeeding(true)),
                waitMs(LAUNCH_WAIT_MS),
                instant(() -> shooter.stopFlywheel()),

                // Keep going through path
                follow(follower, path2())
        );
    }

    public Path path1() {
        return line(start, point1).linear(start, point1);
    }

    public Path path2() {
        return curve(point1, point2Control1, point2).constant(point2);
    }
}