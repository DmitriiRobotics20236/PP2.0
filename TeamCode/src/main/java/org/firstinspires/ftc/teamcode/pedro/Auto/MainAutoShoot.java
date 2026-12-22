
package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Configurable
public class MainAutoShoot {

    // ================== CONFIGURABLE ==================

    public static double kP = 0.0009;
    public static double kS = 0.008;
    public static double kV = 0.000544;

    public static double MAX_RPM = 3200;
    public static double RAMP_RPM_PER_SEC = 2900;
    public static double READY_TOLERANCE_RPM = 80;

    // ==================================================

    private static final double TICKS_PER_REV = 28.0;

    private DcMotorEx motor1;

    private final ElapsedTime timer = new ElapsedTime();

    private double currentTargetRPM = 0;
    private double requestedRPM = 0;

    private double rpm1 = 0;

    private double output = 0;

    public void init(HardwareMap hardwareMap) {

        motor1 = hardwareMap.get(DcMotorEx.class, "motor1");

        motor1.setDirection(DcMotorSimple.Direction.REVERSE);

        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        currentTargetRPM = 0;
        requestedRPM = 0;

        timer.reset();
    }

    // Вариант для автонома: включить или выключить шутер
    public void update(boolean enabled) {
        update(enabled ? MAX_RPM : 0);
    }

    // Вариант с конкретными желаемыми оборотами
    public void update(double targetRPM) {

        requestedRPM = Range.clip(targetRPM, 0, MAX_RPM);

        // ---------- Плавный разгон ----------

        double dt = Math.min(timer.seconds(), 0.1);
        timer.reset();

        double maxChange = RAMP_RPM_PER_SEC * dt;

        if (currentTargetRPM < requestedRPM) {

            currentTargetRPM = Math.min(
                    requestedRPM,
                    currentTargetRPM + maxChange
            );

        } else {

            currentTargetRPM = Math.max(
                    requestedRPM,
                    currentTargetRPM - maxChange
            );
        }

        // ---------- Расчёт скорости ----------

        double currentVelocityTicks = Math.abs(motor1.getVelocity());

        double targetVelocityTicks =
                currentTargetRPM * TICKS_PER_REV / 60.0;

        double error = targetVelocityTicks - currentVelocityTicks;

        // ---------- Контроллер kS + kV + kP ----------

        output = kS * Math.signum(targetVelocityTicks)
                + kV * targetVelocityTicks
                + kP * error;

        output = Range.clip(output, 0.0, 1.0);

        // Полное выключение при нулевой цели
        if (currentTargetRPM < 5) {

            output = 0;
            currentTargetRPM = 0;
        }

        motor1.setPower(output);

        // ---------- Расчёт RPM обоих моторов ----------

        rpm1 = Math.abs(
                motor1.getVelocity() * 60.0 / TICKS_PER_REV
        );

    }

    // ---------- Остановка ----------

    public void stop() {

        if (motor1 != null) {
            motor1.setPower(0);
        }

        currentTargetRPM = 0;
        requestedRPM = 0;
        output = 0;
    }

    // ---------- Геттеры ----------

    public double getCurrentTargetRPM() {
        return currentTargetRPM;
    }

    public double getRequestedRPM() {
        return requestedRPM;
    }

    public double getRpm1() {
        return rpm1;
    }

    public double getPower() {
        return output;
    }

    // ---------- Проверка готовности ----------

    public boolean isReady() {

        return currentTargetRPM > 50
                && Math.abs(rpm1 - currentTargetRPM)
                <= READY_TOLERANCE_RPM;
    }
}
