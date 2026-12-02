package org.firstinspires.ftc.teamcode.dev.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.ImuTurning;
import org.firstinspires.ftc.teamcode.robot.Odometry;

// DELETE THIS FILE when the real autonomous is written.
// This OpMode drives nothing — it only reads the dead-wheel encoders and IMU every loop
// and shows the raw numbers. Use it for the manual push test: init, hit start, then push
// the robot by hand and watch the ticks/pose change on the Driver Station and in logcat
// (tag OdometryDebug).
@Disabled
@Autonomous(name = "Odometry Encoder Check (push test)", group = "Adelitas Examples")
public class OdometryEncoderCheck extends OpMode {

    private Chassis    chassis;
    private ImuTurning imuTurning;
    private Odometry   odometry;

    @Override
    public void init() {
        chassis    = new Chassis(hardwareMap, telemetry);
        imuTurning = new ImuTurning(hardwareMap, telemetry, chassis);
        odometry   = new Odometry(hardwareMap, telemetry, chassis, imuTurning);

        odometry.resetPose(0, 0, 0);
        telemetry.addLine("Odometry Encoder Check — ready. Push the robot by hand after START.");
    }

    @Override
    public void loop() {
        // Never drives — just reads. Push the robot by hand to see the numbers move.
        odometry.update();

        telemetry.addData("Pose X",  "%.2f\"", odometry.getX());
        telemetry.addData("Pose Y",  "%.2f\"", odometry.getY());
        telemetry.addData("Heading", "%.1f°",  odometry.getHeadingDeg());
        telemetry.update();
    }
}
