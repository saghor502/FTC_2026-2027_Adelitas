// =============================================================================
// FILE:    AprilTagAligner.java
// PACKAGE: org.firstinspires.ftc.teamcode.robot
// =============================================================================
package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class AprilTagAligner {
    // Variables originales para autónomo
    public static double TARGET_TAG_WIDTH_PX = 80.0;
    public static double kP_DISTANCE = 0.01;
    public static double BEARING_TOLERANCE = 0.025;
    public static double WIDTH_TOLERANCE_PX = 4.0;
    public static double MAX_TURN_POWER = 0.35;
    public static double MAX_DRIVE_POWER = 0.3;

    private final Chassis chassis;
    private final HuskyLensCamera camera;
    private final Telemetry telemetry;

    public AprilTagAligner(HardwareMap hardwareMap, Telemetry telemetry, Chassis chassis) {
        this.chassis   = chassis;
        this.telemetry = telemetry;
        this.camera    = new HuskyLensCamera(hardwareMap, telemetry);
    }

    /**
     * Asiste al piloto en TeleOp usando la HuskyLens únicamente para el giro.
     * La velocidad de traslación es controlada al 100% por la Driver mediante el stick y el multiplicador enviado.
     */
    public void asistirGiroConCamara(int idAzul, int idRojo, double powerCapActual, double stickForward, double stickStrafe) {
        // Buscar activamente el tag azul o el rojo
        HuskyLens.Block tag = camera.findTag(idAzul);
        if (tag == null) {
            tag = camera.findTag(idRojo);
        }

        // Si la cámara no ve ninguna canasta, el robot no se detiene; se mueve 100% manual con el límite actual
        if (tag == null) {
            telemetry.addLine("HuskyLens: [ BUSCANDO CANASTA... CONTROL MANUAL ACTIVO ]");
            chassis.mecanumDrive(stickForward * powerCapActual, stickStrafe * powerCapActual, 0, false);
            return;
        }

        // Registrar en telemetría cuál canasta está centrando de forma activa
        if (tag.id == idAzul) {
            telemetry.addLine("MIRA FIJADA EN: [ CANASTA AZUL ]");
        } else {
            telemetry.addLine("MIRA FIJADA EN: [ CANASTA ROJA ]");
        }

        // Error horizontal detectado por la HuskyLens (-1.0 a 1.0)
        double errorBearing = camera.getBearingError(tag);
        telemetry.addData("Desviación Horizontal (X)", "%.3f", errorBearing);

        // Constante Proporcional pura de giro (Aumentado a 0.50 para que reaccione con fuerza en ambas canastas)
        double kpGiro = 0.50;
        double potenciaGiroAuto = errorBearing * kpGiro;

        // Limitamos el giro automático para mantener la estabilidad del robot
        potenciaGiroAuto = clamp(potenciaGiroAuto, 0.55);

        // La velocidad de avance y desplazamiento lateral depende al 100% de la Driver
        double avanceDriver  = stickForward * powerCapActual;
        double lateralDriver = stickStrafe * powerCapActual;

        // Se envía la instrucción combinada directamente al chasis
        chassis.mecanumDrive(avanceDriver, lateralDriver, potenciaGiroAuto, false);
    }

    public boolean centerOnly(int tagId) {
        HuskyLens.Block tag = camera.findTag(tagId);
        if (tag == null) {
            chassis.stopChasis();
            telemetry.addData("AprilTag", "Tag %d not visible", tagId);
            return false;
        }
        double bearing = camera.getBearingError(tag);
        telemetry.addData("Bearing error", "%.3f", bearing);
        if (Math.abs(bearing) < BEARING_TOLERANCE) {
            chassis.stopChasis();
            return true;
        }
        double turnPower = clamp(bearing * MAX_TURN_POWER, MAX_TURN_POWER);
        chassis.turn(turnPower);
        return false;
    }

    public boolean alignToTag(int tagId) {
        HuskyLens.Block tag = camera.findTag(tagId);
        if (tag == null) {
            chassis.stopChasis();
            telemetry.addData("AprilTag", "Tag %d not visible", tagId);
            return false;
        }
        double bearing    = camera.getBearingError(tag);
        double widthError = TARGET_TAG_WIDTH_PX - tag.width;
        telemetry.addData("Bearing error", "%.3f", bearing);
        telemetry.addData("Tag width (px)", tag.width);
        telemetry.addData("Width error (px)", "%.1f", widthError);
        boolean bearingOk = Math.abs(bearing) < BEARING_TOLERANCE;
        boolean widthOk   = Math.abs(widthError) < WIDTH_TOLERANCE_PX;
        if (bearingOk && widthOk) {
            chassis.stopChasis();
            return true;
        }
        double turnPower    = clamp(bearing * MAX_TURN_POWER, MAX_TURN_POWER);
        double forwardPower = clamp(widthError * kP_DISTANCE, MAX_DRIVE_POWER);
        chassis.mecanumDrive(forwardPower, 0, turnPower, false);
        return false;
    }

    private double clamp(double val, double max) {
        if (val > max) return max;
        if (val < -max) return -max;
        return val;
    }
}