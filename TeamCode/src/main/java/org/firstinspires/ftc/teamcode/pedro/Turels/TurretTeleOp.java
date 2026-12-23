
package org.firstinspires.ftc.teamcode.pedro.Turels;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.TeleOp.Koleska;

public class TurretTeleOp {

    private final TR turret;
    private final Koleska koleska;

    public TurretTeleOp(
            HardwareMap hardwareMap,
            Koleska koleska
    ) {

        this.koleska = koleska;
        turret = new TR(hardwareMap);
    }

    public void update(
            boolean yButton,
            Telemetry telemetry
    ) {

        Pose pose = koleska.getPose();

        turret.update(pose, yButton);

        turret.debug(telemetry);
    }

    public boolean ready() {
        return turret.ready();
    }

    public TR getTurret() {
        return turret;
    }

    public void stop() {
        turret.stop();
    }
}
