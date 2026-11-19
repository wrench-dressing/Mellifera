package org.firstinspires.ftc.teamcode.subsystems.vision;

import androidx.annotation.NonNull;

import com.pedropathing.math.Vector2D;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.utils.Cell;

import java.util.List;
import java.util.stream.Collectors;

public class Vision {
    /// Rounds a number to 2 (two) decimals.
    private static double round2(double n) {
        return Math.round(n * 100.0) / 100.0;
    }

    public static class SeenTag {
        public final Cell cell;
        public final int fiducialId;
        public final Pose3D poseRelativeToBot;

        private SeenTag(LLResultTypes.FiducialResult result) {
            cell = Cell.fromFiducialId(result.getFiducialId());
            if (cell == null) {
                throw new RuntimeException("saw invalid fiducial id " + result.getFiducialId());
            }
            fiducialId = result.getFiducialId();
            poseRelativeToBot = result.getTargetPoseRobotSpace();
        }

        @NonNull
        @Override
        public String toString() {
            return "Tag of " + cell.name();
        }
    }

    public static class SeenCell {
        public final Cell cell;
        public final Vector2D relativeFieldPosition;
        public final double height;
        public final double latencySeconds;
        public final double distance;
        public final double tx;

        public SeenCell(List<SeenTag> tags, double _latencySeconds) {
            latencySeconds = _latencySeconds;
            cell = tags.get(0).cell;
            height = tags.stream()
                    .mapToDouble(t -> -t.poseRelativeToBot.getPosition().toUnit(DistanceUnit.INCH).y)
                    .average()
                    .orElse(0.0);

            List<Vector2D> realTagPositions = tags.stream()
                    .map(t -> {
                        Position llRawRelativePosition = t.poseRelativeToBot.getPosition().toUnit(DistanceUnit.INCH);
                        double tagTheta = t.poseRelativeToBot.getOrientation().getYaw(AngleUnit.RADIANS);
                        Vector2D relativePosition = Vector2D.cartesian(llRawRelativePosition.x, llRawRelativePosition.z);

                        Vector2D offset = Vector2D.cartesian(-cell.relativeXOfFiducial(t.fiducialId), -8).rotate(-tagTheta);
                        return relativePosition.plus(offset);
                    })
                    .collect(Collectors.toList());
            double averageX = realTagPositions.stream().mapToDouble(Vector2D::x).average().orElse(0.0);
            double averageY = realTagPositions.stream().mapToDouble(Vector2D::y).average().orElse(0.0);

            relativeFieldPosition = Vector2D.cartesian(averageX, averageY);
            distance = relativeFieldPosition.magnitude();
            tx = Math.PI / 2 - relativeFieldPosition.theta();
        }

        public boolean isTipped() {
            return height < 49;
        }

        @NonNull
        @Override
        public String toString() {
            return cell.name() + ": (" +
                    round2(relativeFieldPosition.x()) + ", " +
                    round2(relativeFieldPosition.y()) + "); up " +
                    round2(height) + "; " +
                    round2(Math.toDegrees(tx)) + "'";
        }
    }

    private final Limelight3A limelight;
    Telemetry telemetry;

    public Vision(RobotOpMode robot) {
        telemetry = robot.telemetry;
        limelight = robot.hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(20);
        limelight.start();
    }

    /// List of all of the cells that the limelight is able to see right now as well as some extra
    /// information about them
    public List<SeenCell> visibleCells() {
        LLResult result = limelight.getLatestResult();
        return result.getFiducialResults()
                .stream()
                .map(SeenTag::new)
                .collect(Collectors.groupingBy(c -> c.cell))
                .values()
                .stream()
                .map(ts -> new SeenCell(ts, result.getCaptureLatency() / 1000))
                .collect(Collectors.toList());
    }
}
