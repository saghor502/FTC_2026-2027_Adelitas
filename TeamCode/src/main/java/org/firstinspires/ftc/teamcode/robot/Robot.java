package org.firstinspires.ftc.teamcode.robot;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.CRServo;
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
    public static int LAUNCHER_VELOCITY_FAR = 1600;
    public static int LAUNCHER_VELOCITY_NEAR = 1100;
    public static double LAUNCHER_MIN_VELOCITY_PERCENT = 0.95;

    public static double LAUNCHER_kP = 300;
    public static double LAUNCHER_kI = 0;
    public static double LAUNCHER_kD = 0;
    public static double LAUNCHER_kF = 10;

    public static double STOPPER_OPEN_POWER = 1.0;
    public static double STOPPER_OPEN_TIME_SECONDS = 1.0;

    private final Telemetry robotTelemetry;
    private final PIDVelocityMotor launcher;
    private final DcMotor intake;
    private final CRServo stopper;

    private final ElapsedTime stopperTimer = new ElapsedTime();
    private LaunchState launchState = LaunchState.IDLE;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry) {
        this.robotTelemetry = telemetry;

        launcher = new PIDVelocityMotor(hardwareMap, "launcher", DcMotorSimple.Direction.REVERSE,
                LAUNCHER_kP, LAUNCHER_kI, LAUNCHER_kD, LAUNCHER_kF);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);

        stopper = hardwareMap.get(CRServo.class, "stopper");
        stopper.setDirection(DcMotorSimple.Direction.FORWARD);
        stopper.setPower(0);
    }

    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    // Ignored while an automatic shot is running
    public void setStopperPower(double power) {
        if (launchState == LaunchState.IDLE) {
            stopper.setPower(power);
        }
    }

    public void setLauncherVelocity(int velocity) {
        launcher.setTargetVelocity(velocity);
    }

    public double getLauncherVelocity() {
        return launcher.getVelocity();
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

        switch (launchState) {
            case IDLE:
                if (shotRequested && launcher.getTargetVelocity() != 0) {
                    launchState = LaunchState.SPIN_UP;
                }
                break;

            case SPIN_UP:
                launcher.setTargetVelocity(launcher.getTargetVelocity());
                if (isLauncherReady()) {
                    stopper.setPower(STOPPER_OPEN_POWER);
                    stopperTimer.reset();
                    launchState = LaunchState.LAUNCHING;
                }
                break;

            case LAUNCHING:
                if (stopperTimer.seconds() > STOPPER_OPEN_TIME_SECONDS) {
                    stopper.setPower(0);
                    launchState = LaunchState.IDLE;
                }
                break;
        }
    }

    public void cancel() {
        launcher.stop();
        stopper.setPower(0);
        launchState = LaunchState.IDLE;
    }

    public void addTelemetry() {
        robotTelemetry.addLine(isLauncherReady() ? ">>> READY TO SHOOT <<<" : "NOT READY");
    }
}
