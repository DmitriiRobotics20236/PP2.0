
package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Controllers.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Intake;

@Configurable
@TeleOp(name = "Shooter One Motor Test", group = "Shooter")
public class ShooterOneMotorTest extends LinearOpMode {

    private final Shooter shooter = new Shooter();
    private Intake intake;
    private Servo axonServo;

    public static double servoPosition = 0.23;

    public static double SERVO_STEP = 0.015;

    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;

    @Override
    public void runOpMode() {

        shooter.init(hardwareMap);
        intake = new Intake(hardwareMap);

        axonServo = hardwareMap.get(Servo.class, "servo1");
        axonServo.setPosition(servoPosition);

        waitForStart();

        if (isStopRequested()) {
            shooter.stop();
            intake.setPower(0);
            return;
        }

        try {
            while (opModeIsActive()) {

                boolean shooting = gamepad1.right_trigger > 0.5;
                boolean feeding = gamepad1.left_trigger > 0.5;

                shooter.setTargetRPM(
                        shooting ? Shooter.TARGET_RPM : 0.0
                );

                shooter.read();
                shooter.update();
                shooter.write();

                intake.drive(
                        gamepad1.right_bumper,
                        gamepad1.left_bumper,
                        feeding ? 1.0 : 0.0,
                        gamepad1.dpad_left,
                        telemetry
                );

                boolean dpadUp = gamepad1.dpad_up;
                boolean dpadDown = gamepad1.dpad_down;

                if (dpadUp && !previousDpadUp) {
                    servoPosition += SERVO_STEP;
                }

                if (dpadDown && !previousDpadDown) {
                    servoPosition -= SERVO_STEP;
                }

                previousDpadUp = dpadUp;
                previousDpadDown = dpadDown;

                servoPosition = Range.clip(servoPosition, 0.0, 1.0);

                axonServo.setPosition(servoPosition);

                telemetry.addData("Servo Position", servoPosition);

                shooter.sendPanelsTelemetry();

                idle();
            }
        } finally {
            shooter.stop();
            intake.setPower(0);
        }
    }
}
