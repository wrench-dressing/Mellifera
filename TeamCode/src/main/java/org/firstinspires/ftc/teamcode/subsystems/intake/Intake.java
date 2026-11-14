package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

import java.util.function.BooleanSupplier;

public class Intake {
    private final static double INTAKE_MOTOR_POWER = 1;
    private final static double OUTTAKE_POWER = -0.5;
    private final static double INTAKE_IDLE_POWER = 0.5;
    private final CachedMotor intakeMotor;

    public Intake(RobotOpMode robot) {
        intakeMotor = new CachedMotor(robot.hardwareMap.get(DcMotorEx.class, "intake"), 0.1);

        Scheduler.schedule(idle(robot::opModeIsActive));
    }

    /// Run the intake
    public Command run() {
        return Command.build()
                .setExecute(() -> intakeMotor.setPower(INTAKE_MOTOR_POWER))
                .setEnd(endCondition -> intakeMotor.setPower(0))
                .requiring(this);
    }

    /// Run the intake in reverse
    public Command outtake() {
        return Command.build()
                .setExecute(() -> intakeMotor.setPower(OUTTAKE_POWER))
                .setEnd(endCondition -> intakeMotor.setPower(0))
                .requiring(this);
    }

    /// Run the intake at a slow speed passively to prevent leakage
    private Command idle(BooleanSupplier opModeActive) {
        return Command.build()
                .setExecute(() -> {
                    if (opModeActive.getAsBoolean()) intakeMotor.setPower(INTAKE_IDLE_POWER);
                })
                .requiring(this)
                .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
}
