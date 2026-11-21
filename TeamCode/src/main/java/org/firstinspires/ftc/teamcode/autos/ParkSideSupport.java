package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Park Side Support")
public class ParkSideSupport extends AutoOpMode {
    @Override
    AutoOpMode.LazyPose startPose() {
        return positions.positiveStart;
    }

    @Override
    Command autoRoutine() {
        return Groups.sequential(
                drivetrain.follow(
                        linear(
                                startPose(),
                                positions.positiveShoot)),
                Commands.waitMs(1000),
                // wait for tm8 to tip. if it takes more than 20 seconds, quit
                Commands.waitUntil(() -> !isTargetCellTipped()).raceWith(Commands.waitMs(15_000)),
                Commands.conditional(
                        this::isTargetCellTipped,
                        // if its tipped, then tm8 sucks. give up and park
                        drivetrain.follow(linear(positions.positiveShoot, positions.parkTop)),
                        // we outtake after shooting to get rid of stray balls
                        Groups.sequential(
                                shoot(),
                                drivetrain.follow(
                                        linear(positions.positiveShoot, positions.farFlowerPickupStart)
                                ).raceWith(intake.outtake()),
                                pickUpFromFlower(positions.farFlowerPickupStart, positions.farFlowerPickingUp),
                                drivetrain.follow(linear(positions.farFlowerPickupStart, positions.positiveShoot)),
                                Commands.waitMs(800),
                                shoot(),
                                drivetrain.follow(
                                        linear(positions.positiveShoot, positions.parkTop)
                                ).raceWith(intake.outtake())
                        )
                )
        );
    }
}
