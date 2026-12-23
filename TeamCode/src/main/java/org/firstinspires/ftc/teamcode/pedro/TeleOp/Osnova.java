package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Turels.TurretTeleOp;

@TeleOp(name = "RedOsnova")
public class Osnova extends OpMode {

    private Shooter shooter;
    private Intake intake;
    private Koleska koleska;
    private Flower flower;
    private TurretTeleOp turretTeleOp;

    // Начальная позиция робота
    public static double START_X = 9;
    public static double START_Y = 10;
    public static double START_HEADING = 0;

    private boolean sostFlower = false;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void init() {

        shooter = new Shooter();
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);

        koleska = new Koleska(hardwareMap);

        // ВАЖНО: задаём начальную позицию до начала движения
        koleska.setStartPose(
                new Pose(
                        START_X,
                        START_Y,
                        Math.toRadians(START_HEADING)
                )
        );

        flower = new Flower(hardwareMap);

        turretTeleOp = new TurretTeleOp(hardwareMap, koleska);

        telemetry.addLine("Robot initialized");
        telemetry.addData("Start X", START_X);
        telemetry.addData("Start Y", START_Y);
        telemetry.addData("Start Heading", START_HEADING);
        telemetry.update();
    }

    @Override
    public void loop() {

        double target = gamepad1.right_trigger > 0.1
                ? Shooter.TARGET_RPM
                : 0.0;

        shooter.setTargetRPM(target);

        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;

        if (dpadUp && !previousDpadUp) {
            shooter.moveServo(Shooter.SERVO_STEP);
        }

        if (dpadDown && !previousDpadDown) {
            shooter.moveServo(-Shooter.SERVO_STEP);
        }

        previousDpadUp = dpadUp;
        previousDpadDown = dpadDown;

        shooter.read();
        shooter.update();
        shooter.write();

        intake.drive(
                gamepad1.right_bumper,
                gamepad1.left_bumper,
                gamepad1.left_trigger,
                gamepad1.dpad_left,
                telemetry
        );

        // Обновляем локализацию
        koleska.update();
        turretTeleOp.update(gamepad1.y, telemetry);

        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;

        if (Math.abs(forward) < 0.05 &&
                Math.abs(strafe) < 0.05 &&
                Math.abs(turn) < 0.05) {

            koleska.Stop();

        } else {

            koleska.drive(forward, strafe, turn);
        }

        if (gamepad1.xWasPressed()) {
            sostFlower = !sostFlower;
            flower.drive(sostFlower);
        }

        telemetry.addData("X", koleska.getPose().x());
        telemetry.addData("Y", koleska.getPose().y());

        telemetry.addData(
                "Heading",
                Math.toDegrees(koleska.getPose().heading())
        );

        telemetry.addData("Flower", sostFlower);
        telemetry.addData("Shooter Target", shooter.getTargetRPM());
        telemetry.addData("Shooter Current", shooter.getCurrentRPM());
        telemetry.addData("Shooter Power", shooter.getPower());
        telemetry.addData("Servo Position", shooter.getServoPosition());

        shooter.sendPanelsTelemetry(telemetry);

        telemetry.update();
    }

    @Override
    public void stop() {

        shooter.stop();
        intake.setPower(0);
        koleska.Stop();
    }
}