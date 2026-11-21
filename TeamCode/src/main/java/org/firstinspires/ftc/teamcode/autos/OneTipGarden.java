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
                                positions.negativeShootFar.get())),
                Commands.waitMs(800),
                shoot(),
                Groups.sequential(
                        drivetrain.follow(
                                linear(positions.negativeShootFar.get(), positions.sideFlowerPickupStart.get())
                        ),
                        pickUpFromFlower(positions.sideFlowerPickupStart, positions.sideFlowerPickingUp),
                        drivetrain.follow(
                                linear(
                                        positions.sideFlowerPickupStart.get(),
                                        positions.gardenLookAtGoal.get()
                                )
                        )
                ),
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
                        linear(positions.gardenLookAtGoal.get(), positions.gardenPickUpStart.get())
                ),
                pickUpFromGarden(),
                drivetrain.follow(
                        curved(
                                positions.gardenPickUpStart.get(),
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
