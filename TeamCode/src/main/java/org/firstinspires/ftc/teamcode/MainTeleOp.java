package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import java.util.Optional;

@TeleOp(name = "TeleOp")
public class MainTeleOp extends RobotOpMode {

    @Override
    protected void opModeInit() {
        // intake
        controller.rightTrigger.whileTrue(intake.run());
        controller.rightBumper.whileTrue(intake.outtake());

        // shooter
        controller.north.whileTrue(
                shooter.shoot(
                        intake,
                        () -> distanceFromTargetCell().value
                )
        );
        // manual shooting override
        controller.leftBumper.whileTrue(
                shooter.manualOverrideShoot(intake)
        );

        controller.east.onTrue(tickler.retract());
        controller.south.onTrue(tickler.deploy());

        // localization & heading
        controller.start.onTrue(drivetrain.updatePositionForSure(Vector2D.cartesian(7, 137))); // top-left
        controller.back.onTrue(resetHeading());

        // alliance selection
        controller.leftStickButton.onTrue(setAlliance(Alliance.Red));
        controller.rightStickButton.onTrue(setAlliance(Alliance.Blue));

        Scheduler.schedule(Commands.infinite(() -> {
            if (Math.abs(distanceFromTargetCell().value - 54.0) < 8.0) {
                gamepad1.rumble(50);
            } else {
                gamepad1.stopRumble();
            }
        }));
    }

    @Override
    protected void opModeInitLoop() {

    }

    @Override
    protected void opModeStart() {
        Scheduler.schedule(
                drivetrain.drive(
                        () -> -gamepad1.left_stick_y,
                        () -> -gamepad1.left_stick_x,
                        () -> -gamepad1.right_stick_x,
                        () -> gamepad1.x ? Optional.of(turnAngleToTargetCell().value) : Optional.empty()
                )
        );
    }

    @Override
    protected void opModeLoop() {
        telemetry.addData("Visible Cells", vision.visibleCells());
        telemetry.addData("Current Target Cell", getTargetCell());
        telemetry.addData("Pose X", Math.round(drivetrain.pose().x()));
        telemetry.addData("Pose Y", Math.round(drivetrain.pose().y()));
        telemetry.addData("Heading (degrees)", Math.round(Math.toDegrees(drivetrain.pose().heading())));
        telemetry.addData("Loop time (ms)", deltaTime() * 1000);
    }
}
