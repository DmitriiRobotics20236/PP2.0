package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class MainAutoShoot {

    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 87.0 / 43.0;

    public static double kP = 0.0025;
    public static double kS = 0.12;
    public static double kV = 0.000275;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;

    public static double TARGET_RPM = 2300.0;

    public static double READY_TOLERANCE_RPM = 80;

    public static double SERVO_POSITION = 0.65;
    public static double SERVO_STEP = 0.015;

    private DcMotorEx motor1;
    private Servo axonServo;

    private final ElapsedTime timer = new ElapsedTime();

    private double targetRPM = 0;
    private double requestedRPM = 0;
    private double measuredRPM = 0;

    private double targetVelocityTicks = 0;
    private double currentVelocityTicks = 0;

    private double power = 0;
    private double error = 0;

    public void init(HardwareMap hardwareMap) {

        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");

        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        axonServo = hardwareMap.get(Servo.class, "servo1");
        axonServo.setPosition(SERVO_POSITION);

        targetRPM = 0;
        requestedRPM = 0;
        power = 0;

        timer.reset();
    }

    public void setTargetRPM(double rpm) {
        requestedRPM = Range.clip(rpm, 0, MAX_RPM);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getRequestedRPM() {
        return requestedRPM;
    }

    public double getCurrentRPM() {
        return measuredRPM;
    }

    public double getPower() {
        return power;
    }

    public void update() {
        update(TARGET_RPM);
    }

    public void update(boolean enabled) {
        update(enabled ? TARGET_RPM : 0);
    }

    public void update(double rpm) {

        setTargetRPM(rpm);

        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (targetRPM < requestedRPM) {

            targetRPM = Math.min(
                    requestedRPM,
                    targetRPM + maxChange
            );

        } else {

            targetRPM = Math.max(
                    requestedRPM,
                    targetRPM - maxChange
            );
        }

        currentVelocityTicks = Math.abs(motor1.getVelocity());

        measuredRPM = currentVelocityTicks * 60.0
                / (TICKS_PER_REV * GEAR_RATIO);

        targetVelocityTicks = targetRPM
                * GEAR_RATIO
                * TICKS_PER_REV / 60.0;

        error = targetVelocityTicks - currentVelocityTicks;

        power = kS * Math.signum(targetVelocityTicks)
                + kV * targetVelocityTicks
                + kP * error;

        power = Range.clip(power, 0.0, 1.0);

        if (targetRPM < 5) {
            power = 0;
            targetRPM = 0;
        }

        motor1.setPower(power);

        if (axonServo != null) {
            axonServo.setPosition(
                    Range.clip(SERVO_POSITION, 0.0, 1.0)
            );
        }
    }

    public void setServoPosition(double position) {

        SERVO_POSITION = Range.clip(position, 0.0, 1.0);

        if (axonServo != null) {
            axonServo.setPosition(SERVO_POSITION);
        }
    }

    public void moveServo(double step) {
        setServoPosition(SERVO_POSITION + step);
    }

    public double getServoPosition() {
        return SERVO_POSITION;
    }

    public boolean isReady() {
        return targetRPM > 50
                && Math.abs(measuredRPM - targetRPM)
                <= READY_TOLERANCE_RPM;
    }

    public void stop() {

        requestedRPM = 0;
        targetRPM = 0;
        power = 0;
        error = 0;

        if (motor1 != null) {
            motor1.setPower(0);
        }
    }
}