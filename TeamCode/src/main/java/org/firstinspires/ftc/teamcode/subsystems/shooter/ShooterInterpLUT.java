package org.firstinspires.ftc.teamcode.subsystems.shooter;

import java.util.ArrayList;

public class ShooterInterpLUT {
    public static ShooterInterpLUT tables = new ShooterInterpLUT()
            .add(24, 1350, 0.15)
            .add(35, 1450, 0.6)
            .add(50, 1500, 0.8)
            .add(66, 1600, 0.9)
            .add(87, 1750, 0.9);

    private final ArrayList<ShooterValueDefinition> defs = new ArrayList<>();

    private ShooterInterpLUT() {
    }

    private ShooterInterpLUT add(double distance, double flywheel, double hood) {
        defs.add(new ShooterValueDefinition(distance, new ShooterValues(flywheel, hood)));
        return this;
    }

    public ShooterValues get(double distance) {
        if (distance <= defs.get(0).distance) {
            return defs.get(0).values;
        }

        if (distance >= defs.get(defs.size() - 1).distance) {
            return defs.get(defs.size() - 1).values;
        }

        for (int i = 0; i < defs.size(); i++) {
            if (defs.get(i).distance >= distance) {
                // ok now we can actually interpolate
                ShooterValueDefinition d0 = defs.get(i - 1);
                ShooterValueDefinition d1 = defs.get(i);

                double lerpedFlywheel = xyLerp(d0.distance, d0.values.flywheel, d1.distance, d1.values.flywheel, distance);
                double lerpedHood = xyLerp(d0.distance, d0.values.hood, d1.distance, d1.values.hood, distance);
                return new ShooterValues(lerpedFlywheel, lerpedHood);
            }
        }

        throw new IllegalStateException("interpolation failed");
    }

    private static double xyLerp(double x0, double y0, double x1, double y1, double x) {
        return (y0 * (x1 - x) + y1 * (x - x0)) / (x1 - x0);
    }

    private static class ShooterValueDefinition {
        public final double distance;
        public final ShooterValues values;

        private ShooterValueDefinition(double _distance, ShooterValues _values) {
            distance = _distance;
            values = _values;
        }
    }

    public static class ShooterValues {
        public final double flywheel;
        public final double hood;

        private ShooterValues(double _flywheel, double _hood) {
            flywheel = _flywheel;
            hood = _hood;
        }
    }

}