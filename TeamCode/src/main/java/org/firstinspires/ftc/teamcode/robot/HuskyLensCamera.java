// =============================================================================
// FILE:    HuskyLensCamera.java
// PACKAGE: org.firstinspires.ftc.teamcode.robot
// =============================================================================
// DESCRIPTION:
//   Owns the HuskyLens AI camera (goBILDA case), connected via I2C.
//   Uses the built-in TAG_RECOGNITION algorithm to detect AprilTags (36h11).
//   Returns 2D pixel bounding-box data only — NOT true 3D pose/range.
//
// HARDWARE OWNERSHIP RULE:
//   Sole owner of the HuskyLens I2C device. No OpMode should call
//   hardwareMap.get(HuskyLens.class, ...) directly.
//
// HARDWARE REQUIRED (Driver Hub robot config):
//   "huskylens" — HuskyLens, I2C Bus 1/2/3 (avoid Bus 0, shared with built-in IMU)
//
// SCREEN: 320x240 px, center = (160, 120)
// =============================================================================
package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class HuskyLensCamera {

    public static final int SCREEN_CENTER_X = 160;
    public static final int SCREEN_CENTER_Y = 120;
    public static final int SCREEN_WIDTH    = 320;
    public static final int SCREEN_HEIGHT   = 240;

    private final HuskyLens huskyLens;
    private final Telemetry telemetry;

    public HuskyLensCamera(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);

        if (!huskyLens.knock()) {
            telemetry.addData("HuskyLens", "NOT RESPONDING — check I2C wiring/port");
        }
    }

    /** All currently visible AprilTag blocks. */
    public HuskyLens.Block[] getBlocks() {
        return huskyLens.blocks();
    }

    /** First visible block matching the given AprilTag ID, or null if not seen. */
    public HuskyLens.Block findTag(int tagId) {
        for (HuskyLens.Block b : getBlocks()) {
            if (b.id == tagId) return b;
        }
        return null;
    }

    public boolean isTagVisible(int tagId) {
        return findTag(tagId) != null;
    }

    /** Horizontal bearing error, normalized -1 (tag far left) to +1 (tag far right). 0 = centered. */
    public double getBearingError(HuskyLens.Block b) {
        return (b.x - SCREEN_CENTER_X) / (double) SCREEN_CENTER_X;
    }

    public void logTelemetry() {
        HuskyLens.Block[] blocks = getBlocks();
        telemetry.addData("Tags visible", blocks.length);
        for (HuskyLens.Block b : blocks) {
            telemetry.addData("Tag " + b.id, "x=%d y=%d w=%d h=%d", b.x, b.y, b.width, b.height);
        }
    }
}
