// =============================================================================
// FILE:    Robot.java
// PACKAGE: org.firstinspires.ftc.teamcode.robot
// =============================================================================
package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
public class Robot {
    private Telemetry robotTelemetry;
    private DcMotorEx launcher;
    private CRServo leftFeeder, rightFeeder;
    private DcMotor intake;
    ElapsedTime feederTimer = new ElapsedTime();
    private LaunchState launchState;

    // CAMBIO AQUÍ: Se cambió de 'private' a 'public' para que el TeleOp pueda leerlo
    public enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCH,
        LAUNCHING,
    }

    // === VELOCIDADES DEL LAUNCHER (ticks/sec) ===
    public static int LAUNCHER_VELOCITY_LEJOS = 1700;
    public static int LAUNCHER_VELOCITY_CERCA = 900;

    private int velocidadObjetivoActual = 0;
    public static double LAUNCHER_MIN_VELOCITY_PERCENT = 0.95;

    public static double LAUNCHER_kP = 300;
    public static double LAUNCHER_kI = 0;
    public static double LAUNCHER_kD = 0;
    public static double LAUNCHER_kF = 10;
    public static double FEED_TIME_SECONDS = 5;
    public final int STOP_SPEED = 0;
    final double FULL_SPEED = 1.0;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry){
        launchState = LaunchState.IDLE;
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftFeeder = hardwareMap.get(CRServo.class, "left_feeder");
        rightFeeder = hardwareMap.get(CRServo.class, "right_feeder");
        intake = hardwareMap.get(DcMotor.class,"intake");

        leftFeeder.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFeeder.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotorEx.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_kP, LAUNCHER_kI, LAUNCHER_kD, LAUNCHER_kF));
        this.robotTelemetry = telemetry;
    }

    public void setIntakePower(double power){
        intake.setPower(power);
    }

    public void setFeedersPower(double power){
        leftFeeder.setPower(power);
        rightFeeder.setPower(power);
    }

    public void setLauncherVelocity(int velocity){
        this.velocidadObjetivoActual = velocity;
        launcher.setVelocity(velocity);
    }

    public void launch(boolean shotRequested) {
        switch (launchState) {
            case IDLE:
                if (shotRequested) {
                    launchState = LaunchState.SPIN_UP;
                }
                break;
            case SPIN_UP:
                launcher.setVelocity(velocidadObjetivoActual);
                if (launcher.getVelocity() > (velocidadObjetivoActual * LAUNCHER_MIN_VELOCITY_PERCENT)) {
                    launchState = LaunchState.LAUNCH;
                }
                break;
            case LAUNCH:
                leftFeeder.setPower(FULL_SPEED);
                rightFeeder.setPower(FULL_SPEED);
                feederTimer.reset();
                launchState = LaunchState.LAUNCHING;
                break;
            case LAUNCHING:
                if (feederTimer.seconds() > FEED_TIME_SECONDS) {
                    launchState = LaunchState.IDLE;
                    leftFeeder.setPower(STOP_SPEED);
                    rightFeeder.setPower(STOP_SPEED);
                }
                break;
        }
    }

    public LaunchState getLaunchState(){
        return launchState;
    }

    public double getLauncherVelocity(){
        return launcher.getVelocity();
    }

    // --- MÉTODOS ADICIONALES PARA QUE TU TELEOP NO FALLE ---

    /**
     * Verifica si el lanzador está listo (ha alcanzado la velocidad)
     */
    public boolean isLauncherReady() {
        if (velocidadObjetivoActual == 0) return false;
        return Math.abs(launcher.getVelocity()) > (velocidadObjetivoActual * LAUNCHER_MIN_VELOCITY_PERCENT);
    }

    /**
     * Detiene el lanzador y resetea el estado
     */
    public void cancel() {
        setLauncherVelocity(0);
        setFeedersPower(0);
        this.launchState = LaunchState.IDLE;
    }
}