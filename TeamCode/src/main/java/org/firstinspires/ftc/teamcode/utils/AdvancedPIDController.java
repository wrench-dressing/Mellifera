package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class AdvancedPIDController {
    private static class Clamper {
        private final double min;
        private final double max;
        private double value;

        private Clamper(double _min, double _max, double _value) {
            min = _min;
            max = _max;
            value = _value;
        }

        void set(double v) {
            value = Math.max(min, Math.min(v, max));
        }

        void accum(double v) {
            set(value + v);
        }

        void reset() {
            set(0);
        }

        double get() {
            return value;
        }
    }

    public static class PIDFCoefficients {
        public final double p;
        public final double i;
        public final double d;
        public final double f;

        public PIDFCoefficients(double _p, double _i, double _d, double _f) {
            p = _p;
            i = _i;
            d = _d;
            f = _f;
        }

        public static PIDFCoefficients pid(double p, double i, double d) {
            return new PIDFCoefficients(p, i, d, 0);
        }
    }

    private final PIDFCoefficients K;
    private final ElapsedTime deltaTimeTimer;

    private final double iZone;

    private final Clamper integral;
    private double previousError;

    public AdvancedPIDController(PIDFCoefficients _pidf, double integralLimit, double _iZone) {
        K = _pidf;
        iZone = _iZone;
        deltaTimeTimer = new ElapsedTime();
        deltaTimeTimer.reset();

        integral = new Clamper(-integralLimit, integralLimit, 0);
        previousError = 0;
    }

    public double update(double setpoint, double current) {
        double deltaTime = deltaTimeTimer.seconds();
        deltaTimeTimer.reset();

        double error = setpoint - current;

        if (iZone == 0 || Math.abs(error) < iZone) {
            integral.accum(error * deltaTime);
        } else {
            integral.reset();
        }

        double derivative = 0;
        if (deltaTime != 0 && previousError != 0) {
            derivative = (error - previousError) / deltaTime;
        }

        double output = K.p * error
                + K.i * integral.get()
                + K.d * derivative
                + K.f * setpoint;

        previousError = error;

        return output;
    }
}