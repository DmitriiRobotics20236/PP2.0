package org.firstinspires.ftc.teamcode.pedro.Turels;


import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class TurretConfig {

    // Названия сервоприводов
    public static String SERVO_1 = "STL";
    public static String SERVO_2 = "STR";

    // Координаты целей
    public static double TARGET_1_X = 57.08;
    public static double TARGET_1_Y = 62.98;

    public static double TARGET_2_X = 57.08;
    public static double TARGET_2_Y = 88.87;

    // Ограничения угла платформы
    public static double MIN_ANGLE = -80;
    public static double MAX_ANGLE = 80;

    // Центральное положение
    public static double CENTER_POSITION = 0.5;
    public static double MANUAL_CENTER_POSITION = 0.5;

    // Передаточное отношение:
    // 2.0 означает, что серво вращается в 2 раза быстрее платформы
    public static double GEAR_RATIO = 2.0;

    // Диапазон серво
    public static double SERVO_RANGE = 360.0;

    // PWM
    public static double PWM_MIN = 500;
    public static double PWM_MAX = 2500;

    // Плавность движения
    public static double MAX_VEL = 180;
    public static double MAX_ACC = 360;

    // Точность наведения
    public static double TARGET_TOLERANCE = 1.5;

    // Гистерезис переключения целей
    public static double SWITCH_MARGIN = 2.0;

    // Коррекция направления
    public static double ANGLE_OFFSET = 0;
    public static double ANGLE_SIGN = 1;

    // Направления сервоприводов
    public static boolean SERVO_1_REVERSED = false;
    public static boolean SERVO_2_REVERSED = false;

    // Порог записи позиции
    public static double WRITE_THRESHOLD = 0.0003;
}