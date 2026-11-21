package org.firstinspires.ftc.teamcode.subsystems.flowertickler;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.RobotOpMode;

public class FlowerTickler {
    private static final double DOWN_POSITION = 0.15;
    private static final double UP_POSITION = 0.75;
    private static final double TOLERANCE = 0.1;
    private final Servo tickler;

    public FlowerTickler(RobotOpMode robot) {
        tickler = robot.hardwareMap.get(Servo.class, "flowerCollector");
        tickler.setDirection(Servo.Direction.REVERSE);
        tickler.setPosition(UP_POSITION);
    }

    /// Deploys the ✨ tickler ✨
    public Command deploy() {
        return Command.build()
                .setExecute(() -> tickler.setPosition(DOWN_POSITION))
                .setDone(() -> Math.abs(tickler.getPosition() - DOWN_POSITION) < TOLERANCE)
                .requiring(this);
    }

    /// Retracts the ✨ tickler ✨
    public Command retract() {
        return Command.build()
                .setExecute(() -> tickler.setPosition(UP_POSITION))
                .setDone(() -> Math.abs(tickler.getPosition() - UP_POSITION) < TOLERANCE)
                .requiring(this);
    }
}
