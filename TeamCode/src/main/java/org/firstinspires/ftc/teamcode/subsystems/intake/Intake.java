package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.pedropathing.ivy.Command;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

public class Intake {
    private final static int INTAKE_MOTOR_POWER = 1;
    private final CachedMotor intakeMotor;

    public Intake(RobotOpMode robot) {
        intakeMotor = new CachedMotor(robot.hardwareMap.get(DcMotorEx.class, "intake"), 0.1);
    }

    /// Run the intake
    public Command run() {
        return Command.build()
                .setExecute(() -> intakeMotor.setPower(INTAKE_MOTOR_POWER))
                .then(stop())
                .requiring(this);
    }

    /// Run the intake in reverse
    public Command outtake() {
        return Command.build()
                .setExecute(() -> {
                    intakeMotor.setPower(-INTAKE_MOTOR_POWER);
                })
                .then(stop())
                .requiring(this);
    }

    /// Stop the intake
    public Command stop() {
        return Command.build()
                .setExecute(() -> intakeMotor.setPower(0))
                .requiring(this);
    }
}
