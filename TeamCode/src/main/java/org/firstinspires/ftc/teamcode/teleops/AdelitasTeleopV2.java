// =============================================================================
// FILE:    AdelitasTeleopV2.java
// PACKAGE: org.firstinspires.ftc.teamcode.teleops
// =============================================================================
package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.robot.AprilTagAligner;
import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.Odometry;
import org.firstinspires.ftc.teamcode.robot.ImuTurning;

@Disabled
@TeleOp(name = "AdelitasTeleopV2", group = "StarterBot")
public class AdelitasTeleopV2 extends OpMode {
    private static final int TAG_CANASTA_AZUL = 1;
    private static final int TAG_CANASTA_ROJA = 2;
    private static final double LOW_BATTERY_THRESHOLD_VOLTS = 11.5;

    private Chassis chassis;
    private Robot robot;
    private AprilTagAligner aligner;
    private VoltageSensor voltageSensor;

    // Mantenemos la Odometría protegida y sumando pulsos en background
    private Odometry odometry;

    // Control manual de velocidades para el shooter
    private boolean shooterModoLargo = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        chassis = new Chassis(hardwareMap, telemetry);
        robot = new Robot(hardwareMap, telemetry);
        aligner = new AprilTagAligner(hardwareMap, telemetry, chassis);
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Inicialización obligatoria de la odometría para autónomos futuros
        ImuTurning imuTurning = new ImuTurning(hardwareMap, telemetry, chassis);
        odometry = new Odometry(hardwareMap, telemetry, chassis, imuTurning);
        odometry.resetPose(0, 0, 0);

        telemetry.addData("Battery (V)", "%.2f", voltageSensor.getVoltage());
        telemetry.addLine("Chasis 100% bajo control de la Driver. Camara configurada para mira.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Odometría sigue activa acumulando posición métrica de forma transparente
        odometry.update();

        // --- GAMEPAD 2: Mecanismos del Operador ---
        if (gamepad2.right_trigger >= 0.1) {
            robot.setIntakePower(1.0);
        } else if (gamepad2.left_trigger >= 0.1) {
            robot.setIntakePower(-1.0);
        } else {
            robot.setIntakePower(0);
        }

        if (gamepad2.right_bumper) {
            robot.setFeedersPower(0.5);
        } else if (gamepad2.left_bumper) {
            robot.setFeedersPower(-0.5);
        } else {
            if (robot.getLaunchState() == Robot.LaunchState.IDLE) {
                robot.setFeedersPower(0);
            }
        }

        // --- GAMEPAD 1: CONTROL DE VELOCIDAD EXCLUSIVO POR GATILLO IZQUIERDO (LT) ---
        double powerCapActual = 0.80; // Velocidad normal alta

        if (gamepad1.left_trigger >= 0.1) {
            powerCapActual = 0.25; // La Driver presiona LT y la velocidad baja bastante para tiro corto
            shooterModoLargo = false; // Automatizamos que el shooter cambie a tiro corto suave
        }

        // Control manual de velocidad de disparo usando el D-Pad (Plan de respaldo)
        if (gamepad1.dpad_up) {
            shooterModoLargo = true;
        } else if (gamepad1.dpad_down) {
            shooterModoLargo = false;
        }

        // --- GAMEPAD 1: Movimiento + Asistencia en Mandos ---
        double driveInput  = -gamepad1.left_stick_y;
        double strafeInput =  gamepad1.left_stick_x;
        double turnInput   =  gamepad1.right_stick_x;

        if (gamepad1.left_bumper) {
            // ALINEACIÓN AUTOMÁTICA DE GIRO: La cámara centra la rotación, pero la Driver mantiene
            // el control absoluto de la velocidad máxima de traslación fijada por el Gatillo Izquierdo.
            aligner.asistirGiroConCamara(TAG_CANASTA_AZUL, TAG_CANASTA_ROJA, powerCapActual, driveInput, strafeInput);
        }
        else {
            // MANEJO MANUAL TRADICIONAL COMPLETO
            chassis.mecanumDrive(driveInput * powerCapActual, strafeInput * powerCapActual, turnInput * powerCapActual, false);
        }

        // --- GAMEPAD 1: Control del Launcher ---
        if (gamepad1.y) {
            if (shooterModoLargo) {
                robot.setLauncherVelocity(1600); // 1600 Ticks para tiro largo desde lejos
                telemetry.addLine("TIRO ACTIVADO: -> LARGO (1600 RPM)");
            } else {
                robot.setLauncherVelocity(1100); // 1100 Ticks para tiro corto suave de precisión
                telemetry.addLine("TIRO ACTIVADO: -> CORTO (1100 RPM)");
            }
        } else if (gamepad1.b) {
            robot.cancel();
        }

        robot.launch(gamepad1.right_bumper);

        // --- TELEMETRÍA ---
        double batteryVoltage = voltageSensor.getVoltage();
        telemetry.addData("Estado Mecanismo Shot", robot.getLaunchState());
        telemetry.addData("Velocidad Real Launcher", robot.getLauncherVelocity());
        telemetry.addData("Límite Chasis Actual", (powerCapActual * 100) + "%");
        telemetry.addData("Shooter Configurado en", shooterModoLargo ? "TIRO LARGO (1600)" : "TIRO CORTO (1100)");
        telemetry.addData("Odometria X (Guardada)", "%.2f in", odometry.getX());

        if (batteryVoltage < LOW_BATTERY_THRESHOLD_VOLTS) {
            telemetry.addLine("!!! ADVERTENCIA: BATERÍA BAJA !!!");
        }
        telemetry.update();
    }
}