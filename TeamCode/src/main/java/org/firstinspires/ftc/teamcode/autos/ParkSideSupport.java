package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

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
                Commands.waitMs(800),
                // wait for tm8 to tip. if it takes more than 10 seconds, quit
                Commands.waitUntil(() -> !isTargetCellTipped()).raceWith(Commands.waitMs(10_000)),
                Commands.conditional(
                        this::isTargetCellTipped,
                        helpOut(),
                        Groups.sequential(
                                shoot(),
                                drivetrain.follow(
                                        linear(positions.positiveShoot, positions.farFlowerPickupStart)
                                ).raceWith(intake.outtake())
                        )
                ),
                pickUpFromFlower(positions.farFlowerPickupStart, positions.farFlowerPickingUp),
                drivetrain.follow(linear(positions.farFlowerPickupStart, positions.positiveShoot)),
                Commands.waitMs(500),
                shoot(),
                drivetrain.follow(
                        Paths.line(positions.positiveShoot.get(), positions.parkTop.get())
                                .constant(positions.parkTop.get())
                                .with(Constants.foresightConfig.maxPathSpeed.at(0.5))
                ).raceWith(intake.run())
        );
    }

    private Command helpOut() {
        return Groups.sequential(
                drivetrain.follow(
                        Paths.curve(
                                positions.positiveShoot.get(),
                                positions.throughCenterPositive.get(),
                                positions.throughCenterNegative.get(),
                                positions.negativeShootFar.get()
                        ).linear(positions.positiveShoot.get(), positions.negativeShootFar.get())
                ),
                shoot(),
                drivetrain.follow(
                        Paths.curve(
                                positions.negativeShootFar.get(),
                                positions.throughCenterNegative.get(),
                                positions.throughCenterPositive.get(),
                                positions.positiveShoot.get(),
                                positions.farFlowerPickupStart.get()
                        ).linear(positions.negativeShootFar.get(), positions.farFlowerPickupStart.get())
                )
        );
    }
}
