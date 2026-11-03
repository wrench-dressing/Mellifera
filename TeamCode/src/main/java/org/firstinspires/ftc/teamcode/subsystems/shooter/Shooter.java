package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;


import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

import java.util.function.DoubleSupplier;

public class Shooter {
    private static final int SHOOTER_IDLE_POWER = 500;
    private static final int KICKWHEEL_POWER = 1;

    private final CachedMotor shooter;
    private final CachedMotor kickwheel;
    private final Servo hood;

    public Shooter(RobotOpMode robot) {
        shooter = new CachedMotor(robot.hardwareMap.get(DcMotorEx.class, "shooter"), 0.1);
        kickwheel = new CachedMotor(robot.hardwareMap.get(DcMotorEx.class, "uplift"), 0.1);
        hood = robot.hardwareMap.get(Servo.class, "hood");
        Scheduler.schedule(idle());
    }

    /// Feed and shoot
    public Command shoot(Intake intake, DoubleSupplier distance) {
        return Command.build()
                .setExecute(() -> {
                    shooter.setPower(ShooterTables.flywheel.get(distance.getAsDouble()));
                    kickwheel.setPower(KICKWHEEL_POWER);
                    hood.setPosition(ShooterTables.hood.get(distance.getAsDouble()));
                })
                .requiring(this)
                .with(intake.run());
    }

    /// Run the shooter at a slow speed passively to prevent needing to ramp up fully every time
    private Command idle() {
        return Command.build()
                .setExecute(() -> {
                    shooter.setPower(SHOOTER_IDLE_POWER);
                })
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
}
