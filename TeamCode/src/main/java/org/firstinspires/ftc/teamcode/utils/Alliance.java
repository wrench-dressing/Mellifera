package org.firstinspires.ftc.teamcode.utils;

public enum Alliance {
    Blue("Blue"),
    Red("Red");

    private final String allianceName;

    public String allianceName() {
        return allianceName;
    }

    Alliance(String allianceName) {
        this.allianceName = allianceName;
    }
}
