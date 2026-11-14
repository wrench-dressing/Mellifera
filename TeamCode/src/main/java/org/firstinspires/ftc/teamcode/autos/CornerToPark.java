package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Corner to Park")
public class CornerToPark extends AutoOpMode {
    @Override
    LazyPose startPose() {
        return positions.corner;
    }

    @Override
    Command autoRoutine() {
        return Groups.sequential(
                drivetrain.follow(
                        linear(
                                startPose().get(),
                                positions.parkTop.get()))
        );
    }
}
