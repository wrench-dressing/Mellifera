package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "One Tip (Garden Side)")
public class OneTipGarden extends AutoOpMode {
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
                                        positions.negativeShootFar.get()))
                        .with(Commands.waitMs(1000).then(shoot())),
                Groups.sequential(
                        drivetrain.follow(
                                linear(positions.negativeShootFar.get(), positions.gardenPickUpStart.get())
                        ),
                        drivetrain.follow(
                                linear(positions.gardenPickUpStart.get(), positions.gardenPickUpEnd.get())
                                        .with(Constants.foresightConfig.maxPathSpeed.at(0.4))
                        ),
                        Commands.waitMs(250),
                        drivetrain.follow(
                                linear(
                                        positions.gardenPickUpEnd.get(),
                                        positions.gardenLookAtGoal.get())),
                        Commands.waitMs(500)
                ).raceWith(intake.run()),
                Commands.conditional(
                        this::isTargetCellTipped,
                        parkFromLookAtGoal(),
                        fallbackNegativeShoot())
        );
    }

    Command fallbackNegativeShoot() {
        return Groups.sequential(
                // shoot from garden
                shoot(),
                drivetrain.follow(
                        linear(positions.gardenLookAtGoal.get(), positions.sideFlowerPickupStart.get())
                ),
                pickUpFromFlower(positions.sideFlowerPickupStart, positions.sideFlowerPickingUp),
                drivetrain.follow(
                        linear(
                                positions.sideFlowerPickupStart.get(),
                                positions.park.get()
                        )
                )
        );
    }

    Command parkFromLookAtGoal() {
        return Groups.sequential(
                drivetrain.follow(
                        linear(
                                positions.gardenLookAtGoal.get(),
                                positions.park.get()
                        )
                )
        );
    }
}
