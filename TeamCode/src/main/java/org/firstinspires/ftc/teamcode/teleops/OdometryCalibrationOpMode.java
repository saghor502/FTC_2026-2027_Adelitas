// =============================================================================
// FILE:    OdometryCalibrationOpMode.java
// PACKAGE: org.firstinspires.ftc.teamcode.teleops
// =============================================================================
// PURPOSE: Measure FORWARD_POD_LATERAL_OFFSET_INCHES and
//          STRAFE_POD_FORWARD_OFFSET_INCHES for Odometry.java.
//
// PROCEDURE:
//   1. Run this OpMode. Place the robot at a marked point on the field mat.
//   2. TEST A — Pure rotation:
//        Manually spin the robot in place exactly 360° (use the mat's grid
//        lines as reference, or a printed protractor taped to the floor).
//        Read "Parallel ticks" and "Center ticks" in telemetry.
//        FORWARD_POD_LATERAL_OFFSET_INCHES = (parallelTicks / TICKS_PER_INCH) / (2*PI)
//        STRAFE_POD_FORWARD_OFFSET_INCHES  = -(centerTicks / TICKS_PER_INCH) / (2*PI)
//        (negative because the pod is BEHIND center — flip sign if it drifts wrong later)
//   3. TEST B — Pure forward line, 24 inches:
//        Push the robot straight forward exactly 24".
//        "Parallel ticks" should equal 24 * TICKS_PER_INCH.
//   4. TEST C — Pure strafe, 24 inches:
//        Push the robot sideways exactly 24".
//        "Center ticks" should equal 24 * TICKS_PER_INCH.
// =============================================================================
package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@Disabled
@TeleOp(name = "OdometryCalibration", group = "Calibration")
public class OdometryCalibrationOpMode extends LinearOpMode {

    // goBILDA Swingarm Odometry Pod: 2000 ticks/rev, 48mm wheel.
    private static final double TICKS_PER_REV         = 2000.0;
    private static final double WHEEL_DIAMETER_INCHES = 48.0 / 25.4;
    private static final double TICKS_PER_INCH = TICKS_PER_REV / (Math.PI * WHEEL_DIAMETER_INCHES);

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotor parallelPod = hardwareMap.get(DcMotor.class, "ptr");
        DcMotor centerPod   = hardwareMap.get(DcMotor.class, "ctr");
        parallelPod.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        centerPod.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        parallelPod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        centerPod.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Empuja el robot manualmente (motores apagados).");
        telemetry.addLine("Presiona START, luego sigue el procedimiento del header.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            int parallel = parallelPod.getCurrentPosition();
            int center   = centerPod.getCurrentPosition();

            telemetry.addData("Parallel ticks", parallel);
            telemetry.addData("Center ticks",   center);
            telemetry.addData("Parallel inches", "%.2f", parallel / TICKS_PER_INCH);
            telemetry.addData("Center inches",   "%.2f", center   / TICKS_PER_INCH);
            telemetry.addLine();
            telemetry.addData("Forward offset (si giraste 360°)", "%.2f in", (parallel / TICKS_PER_INCH) / (2 * Math.PI));
            telemetry.addData("Strafe offset (si giraste 360°)",  "%.2f in", -(center   / TICKS_PER_INCH) / (2 * Math.PI));
            telemetry.update();
        }
    }
}
