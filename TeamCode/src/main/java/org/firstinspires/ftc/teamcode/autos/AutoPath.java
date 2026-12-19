package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Endgame", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(8.6502, 34.7363, 0);
    private final Pose pathToFirstShot = poseFactory.of(28.5008, 34.4409, 30);
    private final Pose pathToGardenStart = poseFactory.of(28.5008, 34.4409, 30);
    private final Pose pathToGarden = poseFactory.of(15.9442, 7.5205, 180);
    private final Pose pathToGardenControl1 = poseFactory.of(32.1572, 0.978, 0);
    private final Pose pathToSecondShotStart = poseFactory.of(15.9442, 7.5205, 180);
    private final Pose pathToSecondShot = poseFactory.of(38.2757, 107.4812, 90);
    private final Pose pathToSecondFlowerStart = poseFactory.of(38.2757, 107.4812, 90);
    private final Pose pathToSecondFlower = poseFactory.of(46.9279, 130.6738, 90);
    private final Pose pathToThirdShotStart = poseFactory.of(46.9279, 130.6738, 90);
    private final Pose pathToThirdShot = poseFactory.of(38.1716, 107.4315, 90);
    private final Pose pathToParkStart = poseFactory.of(38.1716, 107.4315, 90);
    private final Pose pathToPark = poseFactory.of(15.174, 120.7414, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, pathToFirstShot()),
                follow(follower, pathToGarden()),
                follow(follower, pathToSecondShot()),
                follow(follower, pathToSecondFlower()),
                follow(follower, pathToThirdShot()),
                follow(follower, pathToPark())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path pathToFirstShot() {
        return Paths.line(start, pathToFirstShot).linear(start, pathToFirstShot);
    }

    public Path pathToGarden() {
        return Paths.curve(pathToGardenStart, pathToGardenControl1, pathToGarden).linear(pathToGardenStart, pathToGarden);
    }

    public Path pathToSecondShot() {
        return Paths.line(pathToSecondShotStart, pathToSecondShot).linear(pathToSecondShotStart, pathToSecondShot);
    }

    public Path pathToSecondFlower() {
        return Paths.line(pathToSecondFlowerStart, pathToSecondFlower).linear(pathToSecondFlowerStart, pathToSecondFlower);
    }

    public Path pathToThirdShot() {
        return Paths.line(pathToThirdShotStart, pathToThirdShot).linear(pathToThirdShotStart, pathToThirdShot);
    }

    public Path pathToPark() {
        return Paths.line(pathToParkStart, pathToPark).linear(pathToParkStart, pathToPark);
    }
}
