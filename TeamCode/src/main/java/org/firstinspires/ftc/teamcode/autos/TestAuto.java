package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.race;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Test Auto")
public class TestAuto extends AutoOpMode {
    private final LazyPose endPose = positions.positiveStart;

    @Override
    LazyPose startPose() {
        return positions.negativeStart;
    }

    @Override
    Command autoRoutine() {
        return race(
                drivetrain.follow(
                        Paths.curve(
                                startPose().get(),
                                positions.throughCenterNegative.get(),
                                positions.throughCenterPositive.get(),
                                endPose.get()
                        ).linear(startPose().get(), endPose.get())),
                intake.run()
        );
    }
}
