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
import org.firstinspires.ftc.teamcode.utils.AdvancedPIDController;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class Shooter {
    private static final double SHOOTER_IDLE_POWER = 1500;
    private static final double KICKWHEEL_ACTIVATION_TOLERANCE = 50;
    private static final int KICKWHEEL_SPEED = 1200;

    private final DcMotorEx shooter;
    AdvancedPIDController shooterPid = new AdvancedPIDController(
            new AdvancedPIDController.PIDFCoefficients(0.025, 0, 0, .00043), 0, 0);

    private double previousMotorCommand = 0; // CachedMotor doesn't work with pid so do it ourselves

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

        Scheduler.schedule(idle(robot::opModeIsActive));
    }

    private void setShooter(double targetVelocity) {
        double command = shooterPid.update(targetVelocity, shooter.getVelocity());
        double compensated = command * 12.7 / batteryVoltageSupplier.getAsDouble();
        if (Math.abs(previousMotorCommand - compensated) < 0.05) {
            return;
        }

        telemetry.addData("Shooter - Target velocity", targetVelocity);
        telemetry.addData("Shooter - Current Velocity", shooter.getVelocity());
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
    public Command shoot(Intake intake, DoubleSupplier distanceSupplier) {
        return Command.build()
                .setExecute(() -> {
                    ShooterInterpLUT.ShooterValues values = ShooterInterpLUT.tables.get(distanceSupplier.getAsDouble());
                    setShooter(values.flywheel);
                    setHood(values.hood);

                    if (Math.abs(values.flywheel - shooter.getVelocity()) < KICKWHEEL_ACTIVATION_TOLERANCE) {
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

    /// Manual shooting location incase the Limelight cant see the distance from the hive/cells
    public Command manualOverrideShoot(Intake intake) {
        return shoot(intake, () -> 50);

    }
}
