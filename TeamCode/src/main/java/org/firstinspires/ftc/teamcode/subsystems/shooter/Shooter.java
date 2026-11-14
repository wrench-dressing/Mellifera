package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class Shooter {
    private static final double SHOOTER_IDLE_POWER = 1450;
    private static final double KICKWHEEL_ACTIVATION_TOLERANCE = 50;
    private static final int KICKWHEEL_SPEED = 1200;

    private final DcMotorEx shooter;
    private double previousMotorCommand = 0; // CachedMotor doesn't work with pid so do it ourselves

    private final DcMotorEx kickwheel;
    private final Servo hood;
    private double previousHoodCommand = 999;
    Telemetry telemetry;

    public Shooter(RobotOpMode robot) {
        telemetry = robot.telemetry;

        shooter = robot.hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setVelocityPIDFCoefficients(8, 0.1, 0, 14);

        kickwheel = robot.hardwareMap.get(DcMotorEx.class, "uplift");
        kickwheel.setDirection(DcMotorSimple.Direction.REVERSE);

        hood = robot.hardwareMap.get(Servo.class, "hood");
        setHood(0);

        Scheduler.schedule(idle(robot::opModeIsActive));
    }

    private void setShooter(double to) {
        // if the change is less than 5rpm
        if (Math.abs(previousMotorCommand - to) < 5) {
            return;
        }

        shooter.setVelocity(to);
        previousMotorCommand = to;
    }

    private void setHood(double to) {
        if (Math.abs(previousHoodCommand - to) < 0.05) {
            return;
        }

        hood.setPosition(to);
        previousHoodCommand = to;
    }

    /// Feed and shoot
    public Command shoot(Intake intake, DoubleSupplier distanceSupplier) {
        return Command.build()
                .setExecute(() -> {
                    setShooter(1450);
                    setHood(0.45);

                    telemetry.addData("error", 1450 - shooter.getVelocity());
                    if (1450 - shooter.getVelocity() < KICKWHEEL_ACTIVATION_TOLERANCE) {
                        kickwheel.setVelocity(KICKWHEEL_SPEED);
                    }
                })
                .setEnd((endCondition) -> kickwheel.setPower(0))
                .raceWith(intake.run())
                .requiring(this);
    }

    /// Run the shooter at a slow speed passively to prevent needing to ramp up fully every time
    private Command idle(BooleanSupplier opModeActive) {
        return Command.build()
                .setExecute(() -> {
                    if (opModeActive.getAsBoolean()) setShooter(SHOOTER_IDLE_POWER);
                })
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
}
