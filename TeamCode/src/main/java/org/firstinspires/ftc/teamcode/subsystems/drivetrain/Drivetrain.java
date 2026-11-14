package org.firstinspires.ftc.teamcode.subsystems.drivetrain;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.ShortestAngle;

import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class Drivetrain {
    private final Follower follower;

    public Drivetrain(RobotOpMode robot) {
        follower = Constants.create(robot.hardwareMap);
        Scheduler.schedule(Commands.infinite(follower::update));
    }

    /// Resets the robot's heading
    public void resetHeading() {
        follower.localizer.setHeading(0);
        follower.manual(0, 0, 0);
    }

    /// The robot's position on the field
    public Pose pose() {
        return follower.pose();
    }

    /// Sets the current robot's position on the field to a pose
    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public Velocity velocity() {
        return follower.velocity();
    }

    public CommandBuilder follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    /// Sets the current robot's position on the field to a pose, clears its hold state, and maintains its heading
    public Command updatePositionForSure(Vector2D position) {
        return Commands.instant(() -> {
            follower.setPose(position.toPose(follower.localizer.pose().heading()));
            follower.manual(0, 0, 0); // clears hold state
        });
    }

    private static final double AUTOTARGET_GAIN = 0.75;

    /// Drive
    public Command drive(DoubleSupplier forwardSupplier, DoubleSupplier strafeSupplier, DoubleSupplier turn, Supplier<Optional<Double>> turnToAngle) {
        return Commands.infinite(() -> {
            double turnPower = turnToAngle.get()
                    .map(c -> ShortestAngle.betweenRadians(follower.pose().heading(), c) * AUTOTARGET_GAIN)
                    .orElseGet(turn::getAsDouble);

            double forward = forwardSupplier.getAsDouble();
            double strafe = strafeSupplier.getAsDouble();

            // heading is reversed
            if (RobotOpMode.alliance == Alliance.Blue) {
                forward *= -1;
                strafe *= -1;
            }

            ManualDrive.driveOrHold(
                    follower,
                    ManualDrive.fieldCentric(
                            forward,
                            strafe,
                            turnPower,
                            follower.pose().heading()
                    )
            );
        }).setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
}
/// jackson is a baddie