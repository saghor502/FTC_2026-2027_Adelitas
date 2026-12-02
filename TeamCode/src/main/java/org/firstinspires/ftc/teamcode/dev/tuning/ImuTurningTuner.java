package org.firstinspires.ftc.teamcode.dev.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.robot.Chassis;
import org.firstinspires.ftc.teamcode.robot.ImuTurning;

// DELETE THIS FILE when the real autonomous is written.
// Same 4-turn sequence as dev/examples/ImuTurningDemo.java — this copy exists so there's a
// dedicated Driver Station entry for actively tuning ImuTurning's PID constants (kP/kI/kD,
// TOLERANCE, SETTLE_LOOPS, DECEL_ANGLE_DEG, MIN_TURN_POWER — all in robot/ImuTurning.java), rather
// than reaching for the plain usage demo. The actual per-loop target/heading/error/power telemetry
// and the "ImuTurningDebug" logcat tag both live inside ImuTurning.update() itself, so they show up
// no matter which of these two files is run — this file just gives tuning sessions their own menu
// entry instead of sharing one with the "does it work at all" sanity check.
//
// TUNING WORKFLOW (see CLAUDE.md "Debugging on real hardware" for the full writeup):
//   1. adb connect 192.168.43.1:5555   (once per session)
//   2. adb logcat -c
//   3. adb logcat -s ImuTurningDebug:I > <somefile>.txt     (leave running)
//   4. INIT + START this OpMode on the Driver Station, let it run the full 4-turn sequence
//   5. Ctrl+C the logcat capture, read the file back for target/heading/error/power/ceiling per loop
//   6. Adjust constants in ImuTurning.java per their TODO comments, rebuild, redeploy, repeat
//
// FIELD LAYOUT (top-down view, robot starts at exact center of the 144" x 144" FTC field):
//
//           ↑ 90°
//           |
//   180° ←─[S]─→ 0°   [S] = robot start (field center), initially facing 0° (forward/right)
//           |
//           ↓ -90°
//
//   Turn sequence:
//     0°  → face right       (starting heading, no turn needed)
//     90° → face up/forward  (quarter turn left)
//    -90° → face down/back   (half turn from 90°, or 3/4 turn right from start)
//    180° → face left        (half turn from start)
//      0° → back to start    (full rotation complete)

@Disabled
@Autonomous(name = "IMU Turning Tuner", group = "Adelitas Tuning")
public class ImuTurningTuner extends OpMode {

    private Chassis    chassis;
    private ImuTurning imuTurning;

    private enum State {
        TURN_TO_90,     // from 0° → face up (quarter turn left)
        TURNING_TO_90,
        TURN_TO_NEG90,  // from 90° → face down (half turn)
        TURNING_TO_NEG90,
        TURN_TO_180,    // from -90° → face left (quarter turn left)
        TURNING_TO_180,
        TURN_TO_0,      // from 180° → back to start (half turn, full rotation complete)
        TURNING_TO_0,
        DONE
    }

    private State state;

    @Override
    public void init() {
        chassis    = new Chassis(hardwareMap, telemetry);
        imuTurning = new ImuTurning(hardwareMap, telemetry, chassis);

        // IMU yaw is a physical value that persists across OpMode re-inits and app redeploys —
        // it only resets on resetYaw() or a hub power cycle. Zero it here so 0° always means
        // "wherever the robot is physically pointed right now", not a stale reading from a
        // previous run. Point the robot the direction you want to call "forward" before INIT.
        imuTurning.resetYaw();

        state = State.TURN_TO_90;
        telemetry.addLine("IMU Turning Tuner — ready");
    }

    @Override
    public void loop() {
        switch (state) {

            case TURN_TO_90:
                // Robot is facing 0°. Turn left 90° to face up the field.
                imuTurning.startTurn(90);
                state = State.TURNING_TO_90;
                break;

            case TURNING_TO_90:
                // update() returns false when within tolerance and the robot has stopped.
                if (!imuTurning.update()) {
                    state = State.TURN_TO_NEG90;
                }
                break;

            case TURN_TO_NEG90:
                // Robot is facing 90°. Turn right 180° to face down the field (-90°).
                imuTurning.startTurn(-90);
                state = State.TURNING_TO_NEG90;
                break;

            case TURNING_TO_NEG90:
                if (!imuTurning.update()) {
                    state = State.TURN_TO_180;
                }
                break;

            case TURN_TO_180:
                // Robot is facing -90°. Turn left 90° to face left (180°).
                imuTurning.startTurn(180);
                state = State.TURNING_TO_180;
                break;

            case TURNING_TO_180:
                if (!imuTurning.update()) {
                    state = State.TURN_TO_0;
                }
                break;

            case TURN_TO_0:
                // Robot is facing 180°. Turn back to 0° — full rotation complete.
                imuTurning.startTurn(0);
                state = State.TURNING_TO_0;
                break;

            case TURNING_TO_0:
                if (!imuTurning.update()) {
                    state = State.DONE;
                }
                break;

            case DONE:
                chassis.stopChasis();
                telemetry.addLine("Turning complete — back at 0°");
                break;
        }

        telemetry.addData("State",   state);
        telemetry.addData("Heading", "%.1f°", imuTurning.getHeading());
        telemetry.update();
    }
}
