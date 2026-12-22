package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake {
    DcMotorEx motor, motor2;
    Servo servo;

    private static final double TRIGGER_THRESHOLD = 0.5;

    // Флаг предыдущего состояния триггера
    private boolean previousLeftTrigger = false;
    private boolean previousLeftDpad = false;
    double servoPosition = 0;
    double servoMaxPosition = 0.5;
    private boolean highSpeedMode = false;
    double servoMinPosition = 0;
    double n = 0;
    double prevTime = 0;
    boolean flag = false;
    ElapsedTime time1 = new ElapsedTime();

    public Intake (HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "MI");
        motor2 = hardwareMap.get(DcMotorEx.class, "MI2");

        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);

        motor2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);

        servo = hardwareMap.get(Servo.class, "BS");
    }

    public void setPower(double power) {
        motor.setPower(power);
        motor2.setPower(power);
    }

    public void drive(boolean right_bumper, boolean left_bumper, double fix, boolean fix2, Telemetry telemetry) {
        if (right_bumper && !left_bumper) {
            motor.setPower(1);
            motor2.setPower(1);
        } else if (!right_bumper && left_bumper) {
            motor.setPower(0.5);
            motor2.setPower(-1);
        } else {
            motor.setPower(0);
            motor2.setPower(0);
        }




        boolean currentRightTrigger = fix > TRIGGER_THRESHOLD;
        boolean currentLeftDpad = fix2;

        if (currentLeftDpad && !previousLeftTrigger) {
            highSpeedMode = !highSpeedMode;

            servoPosition = highSpeedMode
                    ? servoMaxPosition
                    : servoMinPosition;
        }
        previousLeftDpad = currentLeftDpad;

        if (currentRightTrigger) {
            motor.setPower(-1);
//            motor2.setPower(-1);
            if (n == 0) {
                prevTime = time1.seconds();
            }
            n++;
            if (time1.seconds() - prevTime > 0.5) {
                servoPosition = servoMinPosition;
            }

        } else {
            n = 0;
            servoPosition = servoMinPosition;
        }

        servo.setPosition(servoMaxPosition);


        telemetry.addData("Stopper", servo.getPosition());
        telemetry.update();
    }
}
