package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Koleska;

public class TurretTeleOp {

    private final Koleska koleska;
    private final TURRET turret;

    private boolean manualCenter = false;

    private boolean previousButtonState = false;

    public TurretTeleOp(
            Koleska koleska,
            HardwareMap hardwareMap
    ) {

        this.koleska = koleska;

        this.turret = new TURRET(hardwareMap);
    }

    public void update(
            Telemetry telemetry,
            Gamepad gamepad
    ) {

        // Центральная кнопка GUIDE
        boolean currentButtonState = gamepad.y;

        // Переключение при новом нажатии
        if (currentButtonState && !previousButtonState) {

            manualCenter = !manualCenter;
        }

        previousButtonState = currentButtonState;

        // Обновление турели
        turret.update(
                koleska.getPose(),
                manualCenter
        );

        // Телеметрия турели
        turret.telemetry(telemetry);

        telemetry.addData(
                "Turret Mode",
                manualCenter ? "MANUAL CENTER" : "AUTO"
        );
    }

    // Остановка турели
    public void stop() {

        turret.stop();
    }
}