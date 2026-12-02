// =============================================================================
// FILE:    HuskyLensCalibrationOpMode.java
// PACKAGE: org.firstinspires.ftc.teamcode.teleops
// =============================================================================
// PROCEDURE:
//   1. Coloca el robot exactamente a la distancia de disparo que quieres,
//      apuntando al AprilTag de meta.
//   2. Corre este OpMode y lee "Tag width (px)" en telemetria.
//   3. Copia ese numero en TARGET_TAG_WIDTH_PX dentro de AprilTagAligner.java.
// =============================================================================
package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp(name = "HuskyLensCalibration", group = "Calibration")
public class HuskyLensCalibrationOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        HuskyLens huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        waitForStart();
        while (opModeIsActive()) {
            HuskyLens.Block[] blocks = huskyLens.blocks();
            telemetry.addData("Tags visibles", blocks.length);
            for (HuskyLens.Block b : blocks) {
                telemetry.addData("Tag " + b.id, "x=%d y=%d width=%d height=%d", b.x, b.y, b.width, b.height);
            }
            telemetry.update();
        }
    }
}
