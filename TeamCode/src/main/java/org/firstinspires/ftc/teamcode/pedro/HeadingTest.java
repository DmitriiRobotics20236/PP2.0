package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Heading Test")
public class HeadingTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {
            follower.update();

            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }
}