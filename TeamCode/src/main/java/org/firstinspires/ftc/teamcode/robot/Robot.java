package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

// Hardware config names: "launcher", "intake", "stopper"
@Config
public class Robot {
    public enum LaunchState {
        IDLE,
        SPIN_UP,
        LAUNCHING,
    }

    // Launcher speeds in ticks/sec
    public static int LAUNCHER_VELOCITY_FAR = 1350;
    public static int LAUNCHER_VELOCITY_NEAR = 1150;
    public static double LAUNCHER_MIN_VELOCITY_PERCENT = 0.95;
    // How fast the launcher slows down when switching FAR -> NEAR (ticks/sec per second)
    public static double LAUNCHER_DECELERATION = 500;

    public static double LAUNCHER_kP = 300;
    public static double LAUNCHER_kI = 0;
    public static double LAUNCHER_kD = 0;
    public static double LAUNCHER_kF = 10;

    // Servo positions (0..1) — tune on the robot
    public static double STOPPER_CLOSED_POSITION = 0.62;
    public static double STOPPER_OPEN_POSITION = 0.92;
    public static double STOPPER_OPEN_TIME_SECONDS = 1.0;

    private final Telemetry robotTelemetry;
    private final PIDVelocityMotor launcher;
    private final DcMotor intake;
    private final Servo stopper;

    private final ElapsedTime stopperTimer = new ElapsedTime();
    private LaunchState launchState = LaunchState.IDLE;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.robotTelemetry = telemetry;

        launcher = new PIDVelocityMotor(hardwareMap, "launcher", DcMotorSimple.Direction.FORWARD,
                LAUNCHER_kP, LAUNCHER_kI, LAUNCHER_kD, LAUNCHER_kF);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        stopper = hardwareMap.get(Servo.class, "stopper");
        stopper.setDirection(Servo.Direction.FORWARD);
        stopper.setPosition(STOPPER_CLOSED_POSITION);
    }

    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    // Manual open/close. Ignored only while the automatic shot has the stopper open
    public void setStopperOpen(boolean open) {
        if (launchState != LaunchState.LAUNCHING) {
            stopper.setPosition(open ? STOPPER_OPEN_POSITION : STOPPER_CLOSED_POSITION);
        }
    }

    public void setLauncherVelocity(int velocity) {
        launcher.setTargetVelocity(velocity);
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
    }

    public boolean isLauncherRunning() {
        return launcher.getTargetVelocity() != 0;
    }

    public boolean isLauncherReady() {
        return launcher.isAtTarget(LAUNCHER_MIN_VELOCITY_PERCENT);
    }

    public LaunchState getLaunchState() {
        return launchState;
    }

    // Call every loop
    public void launch(boolean shotRequested) {
        // Picks up PIDF changes from FTC Dashboard
        launcher.setPIDF(LAUNCHER_kP, LAUNCHER_kI, LAUNCHER_kD, LAUNCHER_kF);
        launcher.setMaxDeceleration(LAUNCHER_DECELERATION);
        launcher.update();

        switch (launchState) {
            case IDLE:
                if (shotRequested && launcher.getTargetVelocity() != 0) {
                    launchState = LaunchState.SPIN_UP;
                }
                break;

            case SPIN_UP:
                if (isLauncherReady()) {
                    stopper.setPosition(STOPPER_OPEN_POSITION);
                    stopperTimer.reset();
                    launchState = LaunchState.LAUNCHING;
                }
                break;

            case LAUNCHING:
                if (stopperTimer.seconds() > STOPPER_OPEN_TIME_SECONDS) {
                    stopper.setPosition(STOPPER_CLOSED_POSITION);
                    launchState = LaunchState.IDLE;
                }
                break;
        }
    }

    public void cancel() {
        launcher.stop();
        stopper.setPosition(STOPPER_CLOSED_POSITION);
        launchState = LaunchState.IDLE;
    }

    public void addTelemetry() {
        robotTelemetry.addLine(isLauncherReady() ? ">>> READY TO SHOOT <<<" : "NOT READY");
        robotTelemetry.addData("Launcher (ticks/s)", "%.0f / %.0f",
                Math.abs(launcher.getVelocity()), launcher.getTargetVelocity());
    }
}
