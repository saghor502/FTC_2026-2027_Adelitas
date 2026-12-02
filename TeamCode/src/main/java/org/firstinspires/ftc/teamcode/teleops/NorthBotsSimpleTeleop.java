package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Chassis;


@TeleOp(name = "North-Bots starter")
public class NorthBotsSimpleTeleop extends OpMode {
    private Chassis chassis;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        chassis = new Chassis(hardwareMap, telemetry);
    }

    @Override
    public void loop(){
        double powerCapActual = 0.80;
        double driveInput  = -gamepad1.left_stick_y;
        double strafeInput =  gamepad1.left_stick_x;
        double turnInput   =  gamepad1.right_stick_x;
        chassis.mecanumDrive(driveInput * powerCapActual, strafeInput * powerCapActual, turnInput * powerCapActual, false);
    }
}
