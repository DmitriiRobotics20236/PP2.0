package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.localization.Pose;

import java.util.Arrays;

public class TURRET {

    private final SoftServo servo;

    private double targetAngle = 0;
    private double currentAngle = 0;

    private int selectedTarget = 1;
    private boolean manualCenter = false;

    public TURRET(HardwareMap hardwareMap) {

        TrapezoidProfile profile = new TrapezoidProfile(
                TurretConfig.MAX_VEL * TurretConfig.GEAR_RATIO
                        / TurretConfig.SERVO_RANGE,
                TurretConfig.MAX_ACC * TurretConfig.GEAR_RATIO
                        / TurretConfig.SERVO_RANGE
        );

        servo = new SoftServo(
                hardwareMap,
                profile,
                TurretConfig.CENTER_POSITION,
                TurretConfig.SERVO_1,
                TurretConfig.SERVO_2
        );

        CachingServo[] servos = servo.get();

        servos[0].setPwm(
                TurretConfig.PWM_MIN,
                TurretConfig.PWM_MAX
        );

        servos[1].setPwm(
                TurretConfig.PWM_MIN,
                TurretConfig.PWM_MAX
        );

        servos[0].setThreshold(TurretConfig.WRITE_THRESHOLD);
        servos[1].setThreshold(TurretConfig.WRITE_THRESHOLD);

        if (TurretConfig.SERVO_1_REVERSED) {
            servos[0].setDirection(Servo.Direction.REVERSE);
        }

        if (TurretConfig.SERVO_2_REVERSED) {
            servos[1].setDirection(Servo.Direction.REVERSE);
        }
    }

    // Переключение центрального положения
    public void toggleCenter() {
        manualCenter = !manualCenter;

        if (manualCenter) {
            targetAngle = 0;
            servo.setTarget(TurretConfig.MANUAL_CENTER_POSITION);
        }
    }

    public void update(Pose pose) {

        if (manualCenter) {
            servo.setTarget(TurretConfig.MANUAL_CENTER_POSITION);
            servo.write();
            return;
        }

        double x = pose.getX();
        double y = pose.getY();

        double distance1 = distance(
                x, y,
                TurretConfig.TARGET_1_X,
                TurretConfig.TARGET_1_Y
        );

        double distance2 = distance(
                x, y,
                TurretConfig.TARGET_2_X,
                TurretConfig.TARGET_2_Y
        );

        // Выбор ближайшей цели с гистерезисом
        if (selectedTarget == 1) {
            if (distance2 + TurretConfig.SWITCH_MARGIN < distance1) {
                selectedTarget = 2;
            }
        } else {
            if (distance1 + TurretConfig.SWITCH_MARGIN < distance2) {
                selectedTarget = 1;
            }
        }

        double targetX = selectedTarget == 1
                ? TurretConfig.TARGET_1_X
                : TurretConfig.TARGET_2_X;

        double targetY = selectedTarget == 1
                ? TurretConfig.TARGET_1_Y
                : TurretConfig.TARGET_2_Y;

        double dx = targetX - x;
        double dy = targetY - y;

        double targetHeading = Math.toDegrees(
                Math.atan2(dy, dx)
        );

        double robotHeading = Math.toDegrees(pose.getHeading());

        targetAngle = normalizeAngle(
                targetHeading
                        - robotHeading
                        + TurretConfig.ANGLE_OFFSET
        ) * TurretConfig.ANGLE_SIGN;

        targetAngle = clamp(
                targetAngle,
                TurretConfig.MIN_ANGLE,
                TurretConfig.MAX_ANGLE
        );

        currentAngle = targetAngle;

        servo.setTarget(toPosition(targetAngle));
        servo.write();
    }

    private double toPosition(double angle) {

        double servoAngle =
                angle * TurretConfig.GEAR_RATIO;

        double position =
                TurretConfig.CENTER_POSITION
                        - servoAngle / TurretConfig.SERVO_RANGE;

        return clamp(position, 0, 1);
    }

    private double distance(
            double x1, double y1,
            double x2, double y2
    ) {
        return Math.hypot(x2 - x1, y2 - y1);
    }

    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle < -180) angle += 360;
        return angle;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getCurrentAngle() {
        return currentAngle;
    }

    public int getSelectedTarget() {
        return selectedTarget;
    }

    public boolean isManualCenter() {
        return manualCenter;
    }

    // =====================================================
    // ВЛОЖЕННЫЕ ВСПОМОГАТЕЛЬНЫЕ КЛАССЫ
    // =====================================================

    public static class CachingServo {

        private final ServoImplEx servo;
        private double lastPosition = -1;
        private double threshold = 0.002;

        public CachingServo(HardwareMap map, String id) {
            servo = map.get(ServoImplEx.class, id);
        }

        public void set(double position) {
            position = Math.max(0, Math.min(1, position));

            if (Math.abs(position - lastPosition) > threshold) {
                lastPosition = position;
                servo.setPosition(position);
            }
        }

        public void setPwm(double minMicros, double maxMicros) {
            servo.setPwmRange(
                    new PwmControl.PwmRange(minMicros, maxMicros)
            );
            lastPosition = -1;
        }

        public void setThreshold(double threshold) {
            this.threshold = threshold;
        }

        public void setDirection(Servo.Direction direction) {
            servo.setDirection(direction);
        }

        public void disable() {
            servo.setPwmDisable();
        }

        public void enable() {
            servo.setPwmEnable();
            lastPosition = -1;
        }

        public ServoImplEx get() {
            return servo;
        }
    }

    public static class SoftServo {

        private final CachingServo[] servos;
        private final ElapsedTime timer = new ElapsedTime();
        private final MotionProfile profile;

        private double target;

        public SoftServo(
                HardwareMap map,
                MotionProfile profile,
                double start,
                String... ids
        ) {
            this.profile = profile;
            this.target = start;

            servos = new CachingServo[ids.length];

            for (int i = 0; i < ids.length; i++) {
                servos[i] = new CachingServo(map, ids[i]);
            }

            profile.reset(start);
        }

        public void setTarget(double target) {
            this.target = Math.max(0, Math.min(1, target));
        }

        public void write() {
            double dt = Math.min(timer.seconds(), 0.05);
            timer.reset();

            double position = profile.update(target, dt);

            for (CachingServo servo : servos) {
                servo.set(position);
            }
        }

        public boolean atTarget(double tolerance) {
            return profile.atTarget(target, tolerance);
        }

        public double getPosition() {
            return profile.pos();
        }

        public CachingServo[] get() {
            return servos;
        }
    }

    public static abstract class MotionProfile {

        protected double pos = 0;
        protected double vel = 0;

        public abstract double update(double target, double dt);

        public void reset(double position) {
            pos = position;
            vel = 0;
        }

        public boolean atTarget(double target, double tolerance) {
            return Math.abs(target - pos) <= tolerance
                    && Math.abs(vel) < 0.001;
        }

        public double pos() {
            return pos;
        }
    }

    public static class TrapezoidProfile extends MotionProfile {

        public double maxVel;
        public double maxAcc;

        public TrapezoidProfile(double maxVel, double maxAcc) {
            this.maxVel = maxVel;
            this.maxAcc = maxAcc;
        }

        @Override
        public double update(double target, double dt) {

            if (dt <= 0) return pos;

            double error = target - pos;

            double goalVelocity = Math.signum(error)
                    * Math.min(
                    maxVel,
                    Math.sqrt(2 * maxAcc * Math.abs(error))
            );

            double maxChange = maxAcc * dt;

            vel += Math.max(
                    -maxChange,
                    Math.min(maxChange, goalVelocity - vel)
            );

            pos += vel * dt;

            if ((target - pos) * error <= 0) {
                pos = target;
                vel = 0;
            }

            return pos;
        }
    }
}