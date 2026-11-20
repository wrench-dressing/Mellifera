package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.drivetrain.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.flowertickler.FlowerTickler;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.Cell;
import org.firstinspires.ftc.teamcode.utils.CommandController;
import org.firstinspires.ftc.teamcode.utils.ShortestAngle;

import java.util.Optional;

public abstract class RobotOpMode extends LinearOpMode {
    public static Alliance alliance = Alliance.Red;

    public Drivetrain drivetrain;
    public Intake intake;
    public Vision vision;
    public IMU imu;
    public Shooter shooter;
    public FlowerTickler tickler;

    public VoltageSensor controlHubVoltage;

    private double _deltaTime = 0;
    private final ElapsedTime deltaTimeTimer = new ElapsedTime();

    /// Time since last tick in seconds
    public double deltaTime() {
        return _deltaTime;
    }

    protected CommandController controller;

    /// Called when the init button is pressed on the control hub
    protected abstract void opModeInit();

    /// Called every tick when the robot is initialized
    protected abstract void opModeInitLoop();

    /// Called when the start button is pressed on the control hub
    protected abstract void opModeStart();

    /// Called every tick when the robot is in an opMode
    protected abstract void opModeLoop();

    /// Resets the heading of the robot
    protected Command resetHeading() {
        return Commands.instant(() -> {
            drivetrain.resetHeading();
            imu.resetYaw();
        });
    }

    /// Sets alliance side
    protected Command setAlliance(Alliance newAlliance) {
        return Commands.instant(() -> alliance = newAlliance);
    }

    /// Gets the current cell we want to aim at based on where the robot is on the field and the
    /// current alliance
    protected Cell getTargetCell() {
        boolean positiveSide = drivetrain.pose().y() > 72;
        if (alliance == Alliance.Red) {
            return positiveSide ? Cell.RedPositive : Cell.RedNegative;
        } else {
            return positiveSide ? Cell.BluePositive : Cell.BlueNegative;
        }
    }

    public double getBatteryVoltage() {
        return controlHubVoltage.getVoltage();
    }

    public static class Fallbackable {
        public double value;
        public boolean isFallback;

        private Fallbackable(double value, boolean isFallback) {
            this.value = value;
            this.isFallback = isFallback;
        }
    }

    /// Approximates the distance from where the robot should aim at
    protected Fallbackable distanceFromTargetCell() {
        Optional<Vision.SeenCell> cell = vision
                .visibleCells()
                .stream()
                .filter(c -> c.cell == getTargetCell())
                .findFirst();

        return cell
                .map(c -> new Fallbackable(c.distance, false))
                .orElseGet(() -> new Fallbackable(
                        // limelight can't see target cell! use odometry instead
                        // less accurate but okay as a fallback.
                        getTargetCell()
                                .cellPosition()
                                .distance(drivetrain.pose().toVector2D()), true
                ));
    }

    /// Approximates the required field-space angle the robot should turn by to point to the target cell
    protected Fallbackable turnAngleToTargetCell() {
        Optional<Vision.SeenCell> cell = vision.visibleCells().stream()
                .filter(c -> c.cell == getTargetCell())
                .filter(c -> !c.isTipped()) // tipped -> should use fallback
                .findFirst();

        return cell
                .map(c -> {
                    double turnBy = -c.tx - (drivetrain.velocity().omega * c.latencySeconds);
                    return new Fallbackable(turnBy, false);
                })
                .orElseGet(() -> {
                    // limelight can't see target cell! use math instead
                    Vector2D robotPosition = drivetrain.pose().toVector2D();
                    Vector2D cellPosition = getTargetCell().cellPosition();
                    double requiredAngle = cellPosition.minus(robotPosition).theta();
                    return new Fallbackable(
                            ShortestAngle.betweenRadians(
                                    drivetrain.pose().heading(),
                                    requiredAngle
                            ),
                            true
                    );
                });
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();
        deltaTimeTimer.reset();
        Scheduler.schedule(Commands.infinite(() -> {
            _deltaTime = deltaTimeTimer.seconds();
            deltaTimeTimer.reset();
        }));

        imu = hardwareMap.get(IMU.class, "imu");
        drivetrain = new Drivetrain(this);
        vision = new Vision(this);
        intake = new Intake(this);
        shooter = new Shooter(this);
        tickler = new FlowerTickler(this);
        controlHubVoltage = hardwareMap.get(VoltageSensor.class, "Control Hub");

        Scheduler.schedule(Commands.infinite(() -> {
            telemetry.addData("Control hub voltage", getBatteryVoltage());

            Fallbackable distanceInfo = distanceFromTargetCell();
            telemetry.addData("Distance from target cell", distanceInfo.value);
            telemetry.addData("Using fallback distance", distanceInfo.isFallback);

            Fallbackable angleInfo = turnAngleToTargetCell();
            telemetry.addData("Turn angle to target cell", Math.toDegrees(angleInfo.value));
            telemetry.addData("Using fallback turn angle", angleInfo.isFallback);
        }));

        controller = new CommandController(gamepad1);

        opModeInit();

        while (opModeInInit()) {
            opModeInitLoop();
            Scheduler.execute();
            telemetry.update();
        }

        waitForStart();
        opModeStart();

        while (opModeIsActive()) {
            opModeLoop();
            Scheduler.execute();
            telemetry.update();
        }
    }
}
