package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.utils.AdvancedPIDController;

import java.util.function.DoubleSupplier;

public class Shooter {
    private static final double KICKWHEEL_ACTIVATION_TOLERANCE = 50;
    private static final double MANUAL_SHOOT_DISTANCE = 50;
    private static final int KICKWHEEL_SPEED = 1200;

    private final DcMotorEx shooter;
    AdvancedPIDController shooterPid = new AdvancedPIDController(
            new AdvancedPIDController.PIDFCoefficients(0.025, 0, 0, .00043), 0, 0);

    private double previousMotorCommand = 0; // CachedMotor doesn't work with pid so do it ourselves
    private boolean isWithinTarget = false;

    private final DcMotorEx kickwheel;
    private final Servo hood;
    private double previousHoodCommand = 999;
    private final DoubleSupplier batteryVoltageSupplier;
    Telemetry telemetry;

    public Shooter(RobotOpMode robot) {
        telemetry = robot.telemetry;
        batteryVoltageSupplier = robot::getBatteryVoltage;

        shooter = robot.hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        kickwheel = robot.hardwareMap.get(DcMotorEx.class, "uplift");
        kickwheel.setDirection(DcMotorSimple.Direction.REVERSE);

        hood = robot.hardwareMap.get(Servo.class, "hood");
        setHood(0);

        Scheduler.schedule(
                Groups.sequential(
                        Commands.waitUntil(robot::isStarted),
                        Groups.loop(useDistance(() -> robot.distanceFromTargetCell().value)) // loop so it restarts upon being stopped
                )
        );
    }

    private void setShooter(double targetVelocity) {
        double command = shooterPid.update(targetVelocity, shooter.getVelocity());
        double compensated = command * 12.7 / batteryVoltageSupplier.getAsDouble();
        telemetry.addData("Shooter - Target velocity", targetVelocity);
        telemetry.addData("Shooter - Current Velocity", shooter.getVelocity());
        telemetry.addData("Shooter - Compensated command", compensated);
        if (Math.abs(previousMotorCommand - compensated) < 0.05) {
            return;
        }

        shooter.setPower(compensated);
        previousMotorCommand = compensated;
    }

    private void setHood(double to) {
        if (Math.abs(previousHoodCommand - to) < 0.05) {
            return;
        }

        hood.setPosition(to);
        previousHoodCommand = to;
    }

    /// Feed and shoot
    private Command useDistance(DoubleSupplier distanceSupplier) {
        return Command.build()
                .setExecute(() -> {
                    ShooterInterpLUT.ShooterValues values = ShooterInterpLUT.tables.get(distanceSupplier.getAsDouble());
                    setShooter(values.flywheel);
                    setHood(values.hood);
                    isWithinTarget = Math.abs(values.flywheel - shooter.getVelocity()) < KICKWHEEL_ACTIVATION_TOLERANCE;
                })
                .requiring(shooter, hood);
    }

    public Command feed(Intake intake) {
        return Command.build()
                .setExecute(() -> {
                    if (isWithinTarget) {
                        kickwheel.setVelocity(KICKWHEEL_SPEED);
                    } else {
                        kickwheel.setVelocity(0);
                    }
                })
                .setEnd((endCondition) -> kickwheel.setVelocity(0))
                .raceWith(intake.run())
                .requiring(kickwheel);
    }

    /// Manual shooting location in case the Limelight cant see the distance from the hive/cells
    public Command manualOverrideShoot(Intake intake) {
        return useDistance(() -> MANUAL_SHOOT_DISTANCE).with(feed(intake));
    }
}
