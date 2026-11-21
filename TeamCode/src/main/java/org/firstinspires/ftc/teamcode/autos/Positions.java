package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;

import org.firstinspires.ftc.teamcode.autos.AutoOpMode.LazyPose;

public class Positions {
    private PoseFactory poseFactory;

    LazyPose corner = () -> poseFactory.of(7, 137, 0);
    LazyPose negativeStart = () -> poseFactory.of(54, 9, 90);
    LazyPose negativeShootFar = () -> poseFactory.of(58, 12, 90);

    LazyPose positiveStart = () -> poseFactory.of(55, 137, -90);
    LazyPose positiveShoot = () -> poseFactory.of(58, 124, -90);

    LazyPose park = () -> poseFactory.of(12, 96, 0);
    LazyPose parkTop = () -> poseFactory.of(10, 120, 180);

    LazyPose gardenPickUpStart = () -> poseFactory.of(32, 10, 180);
    LazyPose gardenPickUpEnd = () -> poseFactory.of(10, 9.5, 175);
    LazyPose gardenLookAtGoal = () -> poseFactory.of(20, 20, 45);

    LazyPose sideFlowerPickupStart = () -> poseFactory.of(34, 49, 180);
    LazyPose sideFlowerPickingUp = () -> poseFactory.of(12, 49, 180);

    LazyPose farFlowerPickupStart = () -> poseFactory.of(47, 110, 90);
    LazyPose farFlowerPickingUp = () -> poseFactory.of(47, 129, 90);

    LazyPose throughCenterPositive = () -> poseFactory.of(63, 90, 90);
    LazyPose throughCenterNegative = () -> poseFactory.of(63, 50, 90);

    public Positions(PoseFactory _poseFactory) {
        poseFactory = _poseFactory;
    }
}
