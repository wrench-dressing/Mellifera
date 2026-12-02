package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.Cell;

import java.util.Arrays;
import java.util.Optional;
import java.util.stream.Collectors;

public abstract class AutoOpMode extends RobotOpMode {
    private final ElapsedTime autoTimer = new ElapsedTime();

    protected double timeRemaining() {
        return 30 - autoTimer.seconds();
    }

    protected PoseFactory poseFactory = PoseFactory.degrees();
    protected Positions positions = new Positions(poseFactory);

    /// Pose at which the robot starts
    abstract LazyPose startPose();

    /// The operations the robot does during autoOpMode
    abstract Command autoRoutine();

    @FunctionalInterface
    protected interface LazyPose {
        Pose get();
    }

    /// Whether the target cell is currently down
    protected boolean isTargetCellTipped() {
        Cell target = getTargetCell();
        Optional<Vision.SeenCell> seen = vision.visibleCells()
                .stream()
                .filter(c -> c.cell == target)
                .findFirst();
        return seen.map(Vision.SeenCell::isTipped).orElse(true);
    }

    /// generates a command which picks up from the flower
    /// the robot should be AT start when this is executed
    protected Command pickUpFromFlower(LazyPose start, LazyPose thru) {
        return Groups.sequential(
                tickler.deploy(),
                drivetrain.follow(
                        linear(start.get(), thru.get())
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.9))
                ),
                Commands.waitMs(1500),
                drivetrain.follow(linear(thru.get(), start.get())),
                tickler.retract()
        ).raceWith(intake.run()).raceWith(Commands.waitMs(3000));
    }

    /// generates a command which picks up from the garden
    /// the robot should be AT gardenPickupStart when this is executed
    protected Command pickUpFromGarden() {
        return Groups.sequential(
                drivetrain.follow(
                        linear(positions.gardenPickUpStart.get(), positions.gardenPickUpEnd.get())
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                ),
                Commands.waitMs(750),
                drivetrain.follow(linear(positions.gardenPickUpEnd.get(), positions.gardenPickUpStart.get()))
        ).raceWith(intake.run());
    }

    @Override
    protected void opModeInit() {
        controller.dpadLeft.onTrue(setAlliance(Alliance.Red));
        controller.dpadRight.onTrue(setAlliance(Alliance.Blue));
    }

    @Override
    protected void opModeInitLoop() {
        telemetry.addData("selected alliance", alliance.allianceName());
    }

    @Override
    protected void opModeStart() {
        if (alliance == Alliance.Blue) {
            poseFactory = poseFactory.mirrorX(72);
            poseFactory = poseFactory.mirrorY(72);
            positions = new Positions(poseFactory);
        }

        autoTimer.reset();
        drivetrain.setPose(startPose().get());
        Scheduler.schedule(autoRoutine());
    }

    @Override
    protected void opModeLoop() {
        telemetry.addData("X", drivetrain.pose().x());
        telemetry.addData("Y", drivetrain.pose().y());
        telemetry.addData("Heading", Math.toDegrees(drivetrain.pose().heading()));
        telemetry.addData("Target cell tipped", isTargetCellTipped());
    }

    Command shoot() {
        return shooter.feed(intake).raceWith(Commands.waitMs(2500));
    }

    Path linear(Pose start, Pose end) {
        return Paths.line(start, end).linear(start, end);
    }

    Path linear(LazyPose start, LazyPose end) {
        return Paths.line(start.get(), end.get()).linear(start.get(), end.get());
    }

    Path curved(Pose... poses) {
        return Paths.curve(poses).tangent();
    }
}
