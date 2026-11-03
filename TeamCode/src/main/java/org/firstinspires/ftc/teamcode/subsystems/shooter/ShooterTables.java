package org.firstinspires.ftc.teamcode.subsystems.shooter;

import org.firstinspires.ftc.teamcode.utils.InterpLUT;

public class ShooterTables {
    public static final InterpLUT flywheel = new InterpLUT();
    public static final InterpLUT hood = new InterpLUT();

    static {
        flywheel.add(0, 0);
        flywheel.add(0, 0);
        flywheel.add(0, 0);
        flywheel.add(0, 0);
        flywheel.add(0, 0);
        flywheel.add(0, 0);
    }

    static {
        hood.add(0, 0);
        hood.add(0, 0);
        hood.add(0, 0);
        hood.add(0, 0);
        hood.add(0, 0);
        hood.add(0, 0);
    }
}

