package org.firstinspires.ftc.teamcode.utils;

import java.util.List;

public class Median {
    public static double calculate(List<Double> arr) {
        // if its odd returns the middle
        if (arr.size() % 2 != 0) {
            return arr.get(arr.size() / 2);
        }

        double first = arr.get(arr.size() / 2 - 1);
        double second = arr.get(arr.size() / 2);
        return (first + second) / 2.0;
    }
}
