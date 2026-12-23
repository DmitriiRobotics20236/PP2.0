
package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public class Turret {

    public static double CENTER_POSITION = 0.5;

    public static double GEAR_RATIO = 2.0;
    public static double SERVO_RANGE = 270.0;

    public static double MAX_ANGLE = 90.0;

    public static double MAX_VEL = 450.0;
    public static double MAX_ACC = 3500;
    public static double TOLERANCE = 3.0;

    public static double PWM_MIN = 500.0;
    public static double PWM_MAX = 2500.0;

    public static double WRITE_THRESHOLD = 0.0003;

    private final ServoImplEx servo1;
    private final ServoImplEx servo2;

    private final ElapsedTime timer = new ElapsedTime();

    private double position;
    private double velocity;

    private double targetPosition;
    private double targetAngle;

    private double lastPosition1 = -1.0;
    private double lastPosition2 = -1.0;

    private double lastPwmMin = -1.0;
    private double lastPwmMax = -1.0;

    public Turret(HardwareMap hardwareMap) {

        servo1 = hardwareMap.get(ServoImplEx.class, "STL");
        servo2 = hardwareMap.get(ServoImplEx.class, "STR");

        servo1.setDirection(Servo.Direction.FORWARD);
        servo2.setDirection(Servo.Direction.FORWARD);

        position = CENTER_POSITION;
        targetPosition = CENTER_POSITION;

        applyPwm();
        timer.reset();
    }

    private void applyPwm() {

        if (PWM_MIN != lastPwmMin || PWM_MAX != lastPwmMax) {

            PwmControl.PwmRange range =
                    new PwmControl.PwmRange(PWM_MIN, PWM_MAX);

            servo1.setPwmRange(range);
            servo2.setPwmRange(range);

            lastPwmMin = PWM_MIN;
            lastPwmMax = PWM_MAX;

            lastPosition1 = -1.0;
            lastPosition2 = -1.0;
        }
    }

    private double angleToPosition(double angle) {

        double servoAngle = angle * GEAR_RATIO;

        return CENTER_POSITION - servoAngle / SERVO_RANGE;
    }

    public void setAngle(double angle) {

        targetAngle = Math.max(
                -MAX_ANGLE,
                Math.min(MAX_ANGLE, angle)
        );

        targetPosition = angleToPosition(targetAngle);

        targetPosition = Math.max(
                0.0,
                Math.min(1.0, targetPosition)
        );
    }

    private void updateProfile(double target, double dt) {

        if (SERVO_RANGE <= 0.0 || GEAR_RATIO <= 0.0) {
            return;
        }

        double maxVelocity = MAX_VEL / SERVO_RANGE;
        double maxAcceleration = MAX_ACC / SERVO_RANGE;

        double error = target - position;

        double goal = Math.signum(error) * Math.min(
                maxVelocity,
                Math.sqrt(
                        2.0 * maxAcceleration * Math.abs(error)
                )
        );

        double maxChange = maxAcceleration * dt;

        velocity += Math.max(
                -maxChange,
                Math.min(maxChange, goal - velocity)
        );

        position += velocity * dt;

        if ((target - position) * error <= 0.0) {
            position = target;
            velocity = 0.0;
        }
    }

    public void write() {

        applyPwm();

        double dt = Math.min(timer.seconds(), 0.05);
        timer.reset();

        updateProfile(targetPosition, dt);

        position = Math.max(
                0.0,
                Math.min(1.0, position)
        );

        if (Math.abs(position - lastPosition1) > WRITE_THRESHOLD) {
            servo1.setPosition(position);
            lastPosition1 = position;
        }

        if (Math.abs(position - lastPosition2) > WRITE_THRESHOLD) {
            servo2.setPosition(position);
            lastPosition2 = position;
        }
    }

    public boolean ready() {

        double positionTolerance =
                TOLERANCE * GEAR_RATIO / SERVO_RANGE;

        return Math.abs(targetPosition - position) < positionTolerance;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getPosition() {
        return position;
    }

    public double getTargetPosition() {
        return targetPosition;
    }
}
