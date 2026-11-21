package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;

import org.firstinspires.ftc.teamcode.autos.AutoOpMode.LazyPose;

public class Positions {
    private PoseFactory poseFactory;

    LazyPose corner = () -> poseFactory.of(7, 137, 0);
    LazyPose negativeStart = () -> poseFactory.of(54, 7, 90);
    LazyPose negativeShootFar = () -> poseFactory.of(58, 10, 90);

    LazyPose positiveStart = () -> poseFactory.of(56, 137, -90);
    LazyPose positiveShoot = () -> poseFactory.of(58, 126, -90);

    LazyPose park = () -> poseFactory.of(12, 96, 0);
    LazyPose parkTop = () -> poseFactory.of(12, 116, 0);

    LazyPose gardenPickUpStart = () -> poseFactory.of(32, 8, 180);
    LazyPose gardenPickUpEnd = () -> poseFactory.of(10, 7.5, 175);
    LazyPose gardenLookAtGoal = () -> poseFactory.of(20, 20, 45);

    LazyPose sideFlowerPickupStart = () -> poseFactory.of(34, 47, 180);
    LazyPose sideFlowerPickingUp = () -> poseFactory.of(12, 47, 180);

    LazyPose farFlowerPickupStart = () -> poseFactory.of(47, 110, 90);
    LazyPose farFlowerPickingUp = () -> poseFactory.of(47, 128, 90);

    LazyPose throughCenterPositive = () -> poseFactory.of(63, 90, 90);
    LazyPose throughCenterNegative = () -> poseFactory.of(63, 50, 90);

    public Positions(PoseFactory _poseFactory) {
        poseFactory = _poseFactory;
    }
}
