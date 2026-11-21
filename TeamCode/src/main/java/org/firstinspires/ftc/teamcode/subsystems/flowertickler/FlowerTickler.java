package org.firstinspires.ftc.teamcode.subsystems.flowertickler;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

public class FlowerTickler {

    private final Servo tickler;

    public FlowerTickler(RobotOpMode robot) {
        tickler = robot.hardwareMap.get(Servo.class, "flowerCollector");
        tickler.setDirection(Servo.Direction.REVERSE);
        tickler.setPosition(0.55);
    }

    /// Deploys the ✨ tickler ✨
    public Command deploy() {
        return Command.build()
                .setExecute(() -> tickler.setPosition(0))
                .setDone(() -> Math.abs(tickler.getPosition() - 0.0) < 0.1)
                .requiring(this);
    }

    /// Retracts the ✨ tickler ✨
    public Command retract() {
        return Command.build()
                .setExecute(() -> tickler.setPosition(0.55))
                .setDone(() -> Math.abs(tickler.getPosition() - 0.55) < 0.1)
                .requiring(this);
    }
}
