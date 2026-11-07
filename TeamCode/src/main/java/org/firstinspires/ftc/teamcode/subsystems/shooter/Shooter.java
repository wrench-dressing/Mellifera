package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class Shooter {
    private static final double SHOOTER_IDLE_POWER = 0.25;
    private static final int KICKWHEEL_POWER = 1;

    private final CachedMotor shooter;
    private final CachedMotor kickwheel;
    private final Servo hood;

    public Shooter(RobotOpMode robot) {
        DcMotorEx shooterMotor = robot.hardwareMap.get(DcMotorEx.class, "shooter");
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setVelocityPIDFCoefficients(9, 0.1, 0, 11);
        shooter = new CachedMotor(shooterMotor, 0.1);

        kickwheel = new CachedMotor(robot.hardwareMap.get(DcMotorEx.class, "uplift"), 0.1);
        kickwheel.setDirection(DcMotorSimple.Direction.REVERSE);
        hood = robot.hardwareMap.get(Servo.class, "hood");
        Scheduler.schedule(idle(robot::opModeIsActive));
    }

    /// Converts `angle` from degrees to a servo command and sets the hood to that.
    private void setHood(double angle) {
        double command = angle * 18.5 - 0.725; // lin reg
        hood.setPosition(command);
    }

    /// Gets the current hood angle in degrees.
    private double getHood() {
        double raw = hood.getPosition();
        return (raw + 0.725) / 18.5;
    }

    /// Feed and shoot
    public Command shoot(Intake intake, DoubleSupplier distance) {
        return Command.build()
                .setExecute(() -> {
                    shooter.setPower(ShooterTables.flywheel.get(distance.getAsDouble()));
                    kickwheel.setPower(KICKWHEEL_POWER);
                    setHood(ShooterTables.hood.get(distance.getAsDouble()));
                })
                .with(intake.run())
                .then(Commands.instant(() -> {
                    kickwheel.setPower(0);
                }))
                .requiring(this);
    }

    /// Run the shooter at a slow speed passively to prevent needing to ramp up fully every time
    private Command idle(BooleanSupplier opModeActive) {
        return Command.build()
                .setExecute(() -> {
                    if (opModeActive.getAsBoolean()) {
                        shooter.setPower(SHOOTER_IDLE_POWER);
                    }
                })
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
}
