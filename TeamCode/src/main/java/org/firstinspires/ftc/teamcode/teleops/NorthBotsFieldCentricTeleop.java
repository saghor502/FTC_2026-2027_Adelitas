package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.ImuTurning;
import org.firstinspires.ftc.teamcode.robot.Robot;

// Field-centric: place the robot facing away from the driver at INIT.
//
// CONTROLS
//   Gamepad 1 (driver)
//     left stick       drive / strafe
//     right stick X    turn
//     left trigger     slow mode
//     back             reset heading
//     dpad up / down   select FAR / NEAR shot (shown on telemetry)
//     Y                spin up launcher at selected speed
//     B                stop launcher
//   Gamepad 2 (operator)
//     right / left trigger   intake in / out
//     right bumper           shoot (opens stopper once launcher is at speed)
//     left bumper            hold to open stopper manually
@TeleOp(name = "North-Bots field centric")
public class NorthBotsFieldCentricTeleop extends OpMode {
    private static final double NORMAL_POWER_CAP = 0.80;
    private static final double SLOW_POWER_CAP = 0.25;

    private Chassis chassis;
    private ImuTurning imu;
    private Robot robot;

    private boolean shotFar = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        chassis = new Chassis(hardwareMap, telemetry);
        imu = new ImuTurning(hardwareMap, telemetry, chassis);
        imu.resetYaw();
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        // --- GAMEPAD 1: Field-centric drive ---
        if (gamepad1.back) {
            imu.resetYaw();
        }

        double powerCap = gamepad1.left_trigger >= 0.1 ? SLOW_POWER_CAP : NORMAL_POWER_CAP;
        chassis.fieldCentricDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                imu.getHeadingRadians(), powerCap);

        // --- GAMEPAD 1: Launcher ---
        boolean modeChanged = false;
        if (gamepad1.dpad_up && !shotFar) {
            shotFar = true;
            modeChanged = true;
        } else if (gamepad1.dpad_down && shotFar) {
            shotFar = false;
            modeChanged = true;
        }
        int shotVelocity = shotFar ? Robot.LAUNCHER_VELOCITY_FAR : Robot.LAUNCHER_VELOCITY_NEAR;

        // Y starts the launcher; changing mode while it spins switches speed right away
        if (gamepad1.y || (modeChanged && robot.isLauncherRunning())) {
            robot.setLauncherVelocity(shotVelocity);
        } else if (gamepad1.b) {
            robot.cancel();
        }

        // --- GAMEPAD 2: Intake ---
        if (gamepad2.right_trigger >= 0.1) {
            robot.setIntakePower(gamepad2.right_trigger);
        } else if (gamepad2.left_trigger >= 0.1) {
            robot.setIntakePower(-gamepad2.left_trigger);
        } else {
            robot.setIntakePower(0);
        }

        // --- GAMEPAD 2: Shooting ---
        robot.launch(gamepad2.right_bumper);
        robot.setStopperOpen(gamepad2.left_bumper);

        // --- TELEMETRY ---
        telemetry.addData("Shot Mode", "%s (%d ticks/s)", shotFar ? "FAR" : "NEAR", shotVelocity);
        robot.addTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.cancel();
        chassis.stopChasis();
    }
}
