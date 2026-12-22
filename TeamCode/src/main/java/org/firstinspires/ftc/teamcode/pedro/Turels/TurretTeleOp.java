package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;

@TeleOp(name = "Turret TeleOp")
public class TurretTeleOp extends OpMode {

    private Follower follower;
    private TURRET turret;

    private boolean previousY = false;

    @Override
    public void init() {

        follower = new Follower(hardwareMap);

        turret = new TURRET(hardwareMap);

        // Установи здесь свою стартовую позу
        follower.setStartingPose(new Pose(13, 92, Math.toRadians(90)));
    }

    @Override
    public void loop() {

        follower.update();

        boolean currentY = gamepad1.y;

        if (currentY && !previousY) {
            turret.toggleCenter();
        }

        previousY = currentY;

        turret.update(follower.getPose());
    }
}