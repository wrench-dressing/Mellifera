package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Negative To Positive")
public class NegativeToPositive extends AutoOpMode {
    private boolean didTipFirst = false;

    @Override
    LazyPose startPose() {
        return positions.negativeStart;
    }

    @Override
    Command autoRoutine() {
        return Groups.sequential(
                drivetrain.follow(
                        linear(
                                startPose().get(),
                                positions.negativeShootFar.get())),
                Commands.waitMs(800),
                shoot(),
                drivetrain.follow(
                        linear(positions.negativeShootFar.get(), positions.gardenPickUpStart.get())
                ),
                pickUpFromGarden(),
                drivetrain.follow(
                        linear(
                                positions.gardenPickUpEnd.get(),
                                positions.gardenLookAtGoal.get())),
                Commands.waitMs(500),
                Commands.instant(() -> didTipFirst = isTargetCellTipped()),
                Commands.conditional(
                        () -> didTipFirst,
                        directlyToPositiveShoot(),
                        fallbackNegativeShoot()
                ),
                // at this point, we are at positive shoot
                shoot(),
                drivetrain.follow(
                        linear(
                                positions.positiveShoot.get(),
                                positions.farFlowerPickupStart.get())),
                pickUpFromFlower(positions.farFlowerPickupStart, positions.farFlowerPickingUp),
                drivetrain.follow(
                        linear(
                                positions.farFlowerPickupStart.get(),
                                positions.positiveShoot.get()
                        )),
                shoot(),
                // if we tipped it the first time, that means we never had to take from the side flower
                // so we can get it now to have some artifacts for teleop
                Commands.conditional(
                        () -> didTipFirst,
                        Groups.sequential(
                                drivetrain.follow(
                                                curved(
                                                        positions.positiveShoot.get(),
                                                        positions.park.get(),
                                                        positions.sideFlowerPickupStart.get()))
                                        .raceWith(intake.outtake()),
                                pickUpFromFlower(positions.sideFlowerPickupStart, positions.sideFlowerPickingUp),
                                drivetrain.follow(
                                        linear(
                                                positions.sideFlowerPickupStart.get(),
                                                positions.park.get()))
                        ),
                        Command.NOOP
                ),
                drivetrain.follow(
                        linear(
                                positions.positiveShoot.get(),
                                positions.park.get()))
        );
    }

    Command directlyToPositiveShoot() {
        return drivetrain.follow(
                curved(
                        positions.gardenLookAtGoal.get(),
                        positions.negativeShootFar.get(),
                        positions.throughCenterNegative.get(),
                        positions.throughCenterPositive.get(),
                        positions.positiveShoot.get()
                ).linear(positions.gardenLookAtGoal.get(), positions.positiveShoot.get())
        );
    }

    Command fallbackNegativeShoot() {
        return Groups.sequential(
                // shoot from garden look at goal
                shoot(),
                // get side flower
                drivetrain.follow(
                        linear(positions.gardenLookAtGoal.get(), positions.sideFlowerPickupStart.get())
                ),
                pickUpFromFlower(positions.sideFlowerPickupStart, positions.sideFlowerPickingUp),
                drivetrain.follow(
                        Paths.curve(
                                positions.sideFlowerPickupStart.get(),
                                positions.park.get(),
                                positions.positiveShoot.get()
                        ).linear(positions.sideFlowerPickupStart.get(), positions.positiveShoot.get()))
        );
    }
}
