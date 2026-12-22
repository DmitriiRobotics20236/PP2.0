package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Turel {

    private final Servo servo1;
    private final Servo servo2;
    private final Koleska koleska;

    private final double targetX1 = 57.7;
    private final double targetY1 = 50;

    private final double targetX2 = 57.7;
    private final double targetY2 = 91;

    private final double maxAngle = 75;
    private final double centerPosition = 0.5;
    private final double servoRange = 270;
    private final double servo2Direction = -1.0;

    public Turel(HardwareMap hardwareMap, Koleska koleska) {

        this.koleska = koleska;

        servo1 = hardwareMap.get(Servo.class, "STL");
        servo2 = hardwareMap.get(Servo.class, "STR");

        setTurretAngle(0);
    }

    public void drive(Telemetry telemetry) {

        Pose pose = koleska.getPose();

        double dx1 = targetX1 - pose.x();
        double dy1 = targetY1 - pose.y();

        double dx2 = targetX2 - pose.x();
        double dy2 = targetY2 - pose.y();

        double distance1 = Math.hypot(dx1, dy1);
        double distance2 = Math.hypot(dx2, dy2);

        double dx = distance1 < distance2 ? dx1 : dx2;
        double dy = distance1 < distance2 ? dy1 : dy2;

        double targetAngle = Math.toDegrees(
                Math.atan2(dy, dx)
        );

        double robotHeading = Math.toDegrees(pose.heading());

        double turretZero = robotHeading + 180;

        double desiredAngle = normalizeAngle(
                targetAngle - turretZero
        );

        desiredAngle = Math.max(
                -maxAngle,
                Math.min(maxAngle, desiredAngle)
        );

        setTurretAngle(desiredAngle);

        telemetry.addData("Turret target angle", desiredAngle);
        telemetry.addData("Target distance",
                Math.min(distance1, distance2));
    }

    private void setTurretAngle(double angle) {

        angle = Math.max(-maxAngle, Math.min(maxAngle, angle));

        double position = centerPosition + angle / servoRange;

        position = Math.max(0.0, Math.min(1.0, position));

        double secondPosition = centerPosition
                - (position - centerPosition) * servo2Direction;

        secondPosition = Math.max(
                0.0,
                Math.min(1.0, secondPosition)
        );

        servo1.setPosition(position);
        servo2.setPosition(secondPosition);
    }

    private double normalizeAngle(double angle) {

        return ((angle + 180) % 360 + 360) % 360 - 180;
    }

    public void stop() {
    }
}
