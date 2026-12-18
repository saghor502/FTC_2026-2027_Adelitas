package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.Robot;

// CONTROLS
//   Gamepad 1 (driver)
//     left stick       drive / strafe
//     right stick X    turn
//     left trigger     slow mode
//     dpad up / down   select FAR / NEAR shot
//     Y                spin up launcher at selected speed
//     B                stop launcher
//     right bumper     shoot (opens stopper once launcher is at speed)
//   Gamepad 2 (operator)
//     right / left trigger   intake in / out
//     right / left bumper    manual stopper forward / reverse
@TeleOp(name = "North-Bots starter")
public class NorthBotsSimpleTeleop extends OpMode {
    private static final double NORMAL_POWER_CAP = 0.80;
    private static final double SLOW_POWER_CAP = 0.25;

    private Chassis chassis;
    private Robot robot;

    private boolean shotFar = true;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        chassis = new Chassis(hardwareMap, telemetry);
        robot = new Robot(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        // --- GAMEPAD 1: Drive ---
        double powerCap = gamepad1.left_trigger >= 0.1 ? SLOW_POWER_CAP : NORMAL_POWER_CAP;
        double driveInput  = -gamepad1.left_stick_y;
        double strafeInput =  gamepad1.left_stick_x;
        double turnInput   =  gamepad1.right_stick_x;
        chassis.mecanumDrive(driveInput * powerCap, strafeInput * powerCap, turnInput * powerCap, false);

        // --- GAMEPAD 1: Launcher ---
        if (gamepad1.dpad_up) {
            shotFar = true;
        } else if (gamepad1.dpad_down) {
            shotFar = false;
        }

        if (gamepad1.y) {
            robot.setLauncherVelocity(shotFar ? Robot.LAUNCHER_VELOCITY_FAR : Robot.LAUNCHER_VELOCITY_NEAR);
        } else if (gamepad1.b) {
            robot.cancel();
        }

        robot.launch(gamepad1.right_bumper);

        // --- GAMEPAD 2: Intake ---
        if (gamepad2.right_trigger >= 0.1) {
            robot.setIntakePower(1.0);
        } else if (gamepad2.left_trigger >= 0.1) {
            robot.setIntakePower(-1.0);
        } else {
            robot.setIntakePower(0);
        }

        // --- GAMEPAD 2: Manual stopper (only works when no shot is running) ---
        if (gamepad2.right_bumper) {
            robot.setStopperPower(1.0);
        } else if (gamepad2.left_bumper) {
            robot.setStopperPower(-1.0);
        } else {
            robot.setStopperPower(0);
        }

        // --- TELEMETRY ---
        robot.addTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.cancel();
        chassis.stopChasis();
    }
}
