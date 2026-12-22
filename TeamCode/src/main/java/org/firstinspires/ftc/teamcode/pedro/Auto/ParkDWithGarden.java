
package org.firstinspires.ftc.teamcode.pedro.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Turels.TURRET;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Flower;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Intake;

@Autonomous
public class ParkDWithGarden extends OpMode {

    private Follower follower;
    private MainAutoShoot shooter;
    private Intake intake;
    private Flower flower;
    private TURRET turret;

    private Servo axonServo;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime gardenTimer = new ElapsedTime();
    private final ElapsedTime flowerTimer = new ElapsedTime();

    private static final double SERVO_START_POSITION = 0.72;
    private static final double SHOOT_DELAY = 1.9;
    private static final double SHOOT_INTAKE_TIME = 2.4;
    private static final double GARDEN_TIMEOUT = 2.0;
    private static final double FLOWER_INTAKE_TIME = 1.5;

    private boolean shootingStarted = false;

    private boolean gardenStarted = false;
    private boolean gardenFinished = false;
    private boolean gardenWaiting = false;
    private boolean secondShootingStarted = false;

    private boolean flowerStarted = false;
    private boolean flowerLowered = false;
    private boolean flowerWaiting = false;
    private boolean flowerReturning = false;

    private boolean parkStarted = false;
    private boolean parkFinished = false;

    private int shootingPhase = 1;

    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(56, 8, 90);
    private final Pose shooterPose1 = p.of(56, 24, 90);

    private final Pose gardenPose1 = p.of(3, 20, -90);
    private final Pose gardenPose2 = p.of(3, 11, -90);

    private final Pose shooterPose2 = p.of(56, 118, -90);

    private final Pose flowerPose1 = p.of(48, 120, 90);
    private final Pose flowerPose2 = p.of(48, 130, 90);

    private final Pose parkPose = p.of(13, 92, 90);

    private final Pose gardenControlPose = p.of(31, 48, 45);
    private final Pose shooter2ControlPose = p.of(45, 122, 45);

    private Path toShoot1() {
        return line(startPose, shooterPose1)
                .linear(startPose, shooterPose1);
    }

    private Path toGarden1() {
        return curve(shooterPose1, gardenControlPose, gardenPose1)
                .linear(shooterPose1, gardenPose1);
    }

    private Path toGarden2() {
        return line(gardenPose1, gardenPose2)
                .linear(gardenPose1, gardenPose2);
    }

    private Path toShoot2() {
        return curve(gardenPose2, shooter2ControlPose, shooterPose2)
                .linear(gardenPose2, shooterPose2);
    }

    private Path toFlower1() {
        return line(shooterPose2, flowerPose1)
                .linear(shooterPose2, flowerPose1);
    }

    private Path toFlower2() {
        return line(flowerPose1, flowerPose2)
                .linear(flowerPose1, flowerPose2);
    }

    private Path toShoot3() {
        return line(flowerPose2, shooterPose2)
                .linear(flowerPose2, shooterPose2);
    }

    private Path toPark() {
        return line(shooterPose2, parkPose)
                .linear(shooterPose2, parkPose);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, toShoot1())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        shooter = new MainAutoShoot();
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);

        flower = new Flower(hardwareMap);
        flower.drive(true);

        turret = new TURRET(hardwareMap);
        turret.center();

        axonServo = hardwareMap.get(Servo.class, "servo1");
        axonServo.setPosition(SERVO_START_POSITION);

        intake.setPower(0);
    }

    @Override
    public void start() {
        shootingStarted = false;

        gardenStarted = false;
        gardenFinished = false;
        gardenWaiting = false;
        secondShootingStarted = false;

        flowerStarted = false;
        flowerLowered = false;
        flowerWaiting = false;
        flowerReturning = false;

        parkStarted = false;
        parkFinished = false;

        shootingPhase = 1;

        flower.drive(true);
        turret.center();

        schedule(autoRoutine());

        shootTimer.reset();
    }

    @Override
    public void loop() {

        turret.center();

        follower.update();
        Scheduler.execute();

        if (!shootingStarted
                && shootingPhase == 1
                && !gardenStarted
                && follower.atParametricEnd()) {

            shootingStarted = true;
            shootTimer.reset();
        }

        if (!shootingStarted
                && shootingPhase == 2
                && secondShootingStarted
                && follower.atParametricEnd()) {

            shootingStarted = true;
            shootTimer.reset();
        }

        if (!shootingStarted
                && shootingPhase == 3
                && flowerReturning
                && follower.atParametricEnd()) {

            shootingStarted = true;
            shootTimer.reset();
        }

        shooter.update(shootingStarted && !parkStarted);

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY
                && shootTimer.seconds() < SHOOT_DELAY + SHOOT_INTAKE_TIME) {

            intake.setPower(-1);
        }

        if (shootingStarted
                && shootTimer.seconds() >= SHOOT_DELAY + SHOOT_INTAKE_TIME) {

            shootingStarted = false;
            intake.setPower(0);

            shooter.update(false);
            shooter.stop();

            if (shootingPhase == 1) {

                shootingPhase = 2;
                gardenStarted = true;

                schedule(sequential(
                        follow(follower, toGarden1())
                ));

            } else if (shootingPhase == 2) {

                shootingPhase = 3;
                flowerStarted = true;

                schedule(sequential(
                        follow(follower, toFlower1())
                ));

            } else if (shootingPhase == 3) {

                parkStarted = true;

                schedule(sequential(
                        follow(follower, toPark())
                ));
            }
        }

        if (gardenStarted
                && !gardenFinished
                && follower.atParametricEnd()) {

            gardenFinished = true;

            intake.drive(false, true, 0, false, telemetry);

            gardenTimer.reset();
            gardenWaiting = true;

            schedule(sequential(
                    follow(follower, toGarden2())
            ));
        }

        if (gardenWaiting
                && (follower.atParametricEnd()
                || gardenTimer.seconds() >= GARDEN_TIMEOUT)) {

            intake.setPower(0);

            gardenWaiting = false;
            secondShootingStarted = true;

            schedule(sequential(
                    follow(follower, toShoot2())
            ));
        }

        if (flowerStarted
                && !flowerLowered
                && follower.atParametricEnd()) {

            flowerLowered = true;

            flower.drive(false);
            intake.setPower(-1);

            schedule(sequential(
                    follow(follower, toFlower2())
            ));
        }

        if (flowerLowered
                && !flowerWaiting
                && !flowerReturning
                && follower.atParametricEnd()) {

            flowerWaiting = true;
            flowerTimer.reset();
        }

        if (flowerWaiting
                && flowerTimer.seconds() >= FLOWER_INTAKE_TIME) {

            flowerWaiting = false;

            intake.setPower(0);

            flower.drive(true);

            flowerReturning = true;

            schedule(sequential(
                    follow(follower, toShoot3())
            ));
        }

        if (parkStarted
                && !parkFinished
                && follower.atParametricEnd()) {

            parkFinished = true;
        }

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData("Follower Mode", follower.mode());

        telemetry.addData("Shooting Phase", shootingPhase);
        telemetry.addData("Shooting Started", shootingStarted);

        telemetry.addData("Garden Started", gardenStarted);
        telemetry.addData("Garden Finished", gardenFinished);
        telemetry.addData("Garden Waiting", gardenWaiting);

        telemetry.addData("Flower Started", flowerStarted);
        telemetry.addData("Flower Lowered", flowerLowered);
        telemetry.addData("Flower Waiting", flowerWaiting);
        telemetry.addData("Flower Returning", flowerReturning);

        telemetry.addData("Park Started", parkStarted);
        telemetry.addData("Park Finished", parkFinished);

        telemetry.addData("Shoot Timer", shootTimer.seconds());
        telemetry.addData("Garden Timer", gardenTimer.seconds());
        telemetry.addData("Flower Timer", flowerTimer.seconds());

        telemetry.update();
    }

    @Override
    public void stop() {

        if (follower != null) {
            follower.stop();
        }

        if (shooter != null) {
            shooter.stop();
        }

        if (intake != null) {
            intake.setPower(0);
        }

        if (turret != null) {
            turret.stop();
        }

        if (flower != null) {
            flower.drive(true);
        }

        if (axonServo != null) {
            axonServo.setPosition(SERVO_START_POSITION);
        }
    }
}
