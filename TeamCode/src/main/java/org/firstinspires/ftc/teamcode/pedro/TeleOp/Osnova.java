
package org.firstinspires.ftc.teamcode.pedro.TeleOp;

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

    private boolean sostFlower = false;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void init() {

        shooter = new Shooter();
        shooter.init(hardwareMap);

        intake = new Intake(hardwareMap);
        koleska = new Koleska(hardwareMap);
        flower = new Flower(hardwareMap);
        turretTeleOp = new TurretTeleOp(koleska, hardwareMap);

        telemetry.addLine("Robot initialized");
        telemetry.update();
    }

    @Override
    public void loop() {

        double target = gamepad1.right_trigger > 0.1
                ? Shooter.TARGET_RPM
                : 0.0;

        shooter.setTargetRPM(target);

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

        koleska.update();

        turretTeleOp.update(telemetry, gamepad1);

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
        telemetry.addData("Heading",
                Math.toDegrees(koleska.getPose().heading()));

        telemetry.addData("Flower", sostFlower);
        telemetry.addData("Shooter Target", shooter.getTargetRPM());
        telemetry.addData("Shooter Current", shooter.getCurrentRPM());
        telemetry.addData("Shooter Power", shooter.getPower());
        telemetry.addData("Servo Position", shooter.getServoPosition());

        shooter.sendPanelsTelemetry();

        telemetry.update();
    }

    @Override
    public void stop() {

        shooter.stop();
        intake.setPower(0);
        koleska.Stop();
        turretTeleOp.stop();
    }
}
