package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class Koleska {

    DcMotor fl, bl, fr, br;

    private final Follower follower;

    public Koleska(HardwareMap hardwareMap) {

        fl = hardwareMap.get(DcMotor.class, "front_left");
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        bl = hardwareMap.get(DcMotor.class, "back_left");
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        br = hardwareMap.get(DcMotor.class, "back_right");
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        fr = hardwareMap.get(DcMotor.class, "front_right");
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        follower = Constants.create(hardwareMap);
    }

    // Установка начальной позиции
    public void setStartPose(Pose pose) {
        follower.setPose(pose);
    }

    public void drive(double forward, double strafe, double turn) {

        double flPower = forward + strafe - turn;
        double blPower = forward - strafe - turn;
        double brPower = forward + strafe + turn;
        double frPower = forward - strafe + turn;

        double maxPower = Math.max(
                Math.max(Math.abs(flPower), Math.abs(blPower)),
                Math.max(Math.abs(brPower), Math.abs(frPower))
        );

        if (maxPower > 1) {
            flPower /= maxPower;
            blPower /= maxPower;
            brPower /= maxPower;
            frPower /= maxPower;
        }

        fl.setPower(flPower);
        bl.setPower(blPower);
        br.setPower(brPower);
        fr.setPower(frPower);
    }

    public void update() {
        follower.update();
    }

    public Pose getPose() {
        return follower.pose();
    }

    public void Stop() {
        fl.setPower(0);
        bl.setPower(0);
        br.setPower(0);
        fr.setPower(0);
    }

    public Follower getFollower() {
        return follower;
    }
}