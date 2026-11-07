package org.firstinspires.ftc.teamcode.subsystems.vision;

import androidx.annotation.NonNull;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.robot.RobotOpMode;
import org.firstinspires.ftc.teamcode.utils.Cell;

import java.util.List;
import java.util.Optional;
import java.util.stream.Collectors;

public class Vision {
    /// Converts from meters to inches (since Limelight gives me meters! Yuck.)
    private static double metersToInches(double meters) {
        return meters * 39.37;
    }

    /// Rounds a number to 2 (two) decimals.
    private static double round2(double n) {
        return Math.round(n * 100.0) / 100.0;
    }

    /// Contains extra information about the cell from the vision system
    /// Note: measurements are in inches/radians! Converted from limelight's meters/degrees for consistency with pedro.
    public static class SeenCell {
        public final Cell cell;
        public final double height;
        public final double distance;
        public final double tx;
        public final double latencySeconds;

        private SeenCell(Cell _cell, double _height, double _distance, double _tx, double _latencySeconds) {
            cell = _cell;
            height = _height;
            distance = _distance;
            tx = _tx;
            latencySeconds = _latencySeconds;
        }

        /// Whether this cell was detected as being "down" (or falling). So anything under basically up.
        public boolean isTipped() {
            return height < 50;
        }

        @NonNull
        public String toString() {
            String tippedString = "";
            if (isTipped()) {
                tippedString = " - TIPPED";
            }

            return cell + "(height: " + round2(height) + "m" + tippedString + " | " + round2(distance) + "m | " + round2(tx) + ")";
        }

        /// Attempts to extract from a Limelight fiducial result. If none matches, it will return empty
        private static Optional<SeenCell> fromFiducial(LLResultTypes.FiducialResult fiducialResult, double latencySeconds) {
            Cell cell = Cell.fromFiducialId(fiducialResult.getFiducialId());
            if (cell == null) return Optional.empty();

            Position relativeCellPose = fiducialResult.getTargetPoseRobotSpace().getPosition();
            return Optional.of(
                    new SeenCell(
                            cell,
                            metersToInches(-relativeCellPose.y),
                            metersToInches(relativeCellPose.z),
                            Math.toRadians(fiducialResult.getTargetXDegrees()),
                            latencySeconds
                    )
            );
        }
    }

    private final Limelight3A limelight;

    public Vision(RobotOpMode robot) {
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
                .map(r -> SeenCell.fromFiducial(r, result.getTargetingLatency() / 1000))
                .distinct()
                .filter(Optional::isPresent)
                .map(Optional::get)
                .collect(Collectors.toList());
    }

    /// Just a list of currently visible cells
    public List<Cell> cellsICanSee() {
        return visibleCells().stream().map(s -> s.cell).collect(Collectors.toList());
    }
}
