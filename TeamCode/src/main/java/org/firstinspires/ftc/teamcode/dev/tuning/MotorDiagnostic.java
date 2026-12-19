package org.firstinspires.ftc.teamcode.dev.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.ArrayList;
import java.util.List;

// Lists every motor in the active config with its hub + port, and runs one at a time.
// Use it to check that each config name is plugged where the config says.
//   Gamepad 1: dpad up/down = select motor, left stick Y = power (raw, no PID)
@TeleOp(name = "Motor Diagnostic", group = "dev")
public class MotorDiagnostic extends OpMode {
    private final List<DcMotorEx> motors = new ArrayList<>();
    private final List<String> names = new ArrayList<>();
    private int selected = 0;
    private boolean prevUp, prevDown;

    @Override
    public void init() {
        for (DcMotorEx motor : hardwareMap.getAll(DcMotorEx.class)) {
            motors.add(motor);
            names.add(hardwareMap.getNamesOf(motor).iterator().next());
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    @Override
    public void loop() {
        if (motors.isEmpty()) {
            telemetry.addLine("No motors in the active configuration");
            telemetry.update();
            return;
        }

        if (gamepad1.dpad_down && !prevDown) selected = (selected + 1) % motors.size();
        if (gamepad1.dpad_up && !prevUp) selected = (selected - 1 + motors.size()) % motors.size();
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;

        double power = -gamepad1.left_stick_y;
        for (int i = 0; i < motors.size(); i++) {
            motors.get(i).setPower(i == selected ? power : 0);
        }

        telemetry.addLine("dpad = select, left stick = power");
        for (int i = 0; i < motors.size(); i++) {
            DcMotorEx m = motors.get(i);
            telemetry.addLine(String.format("%s %s | %s | pos %d | vel %.0f",
                    i == selected ? ">>" : "  ",
                    names.get(i),
                    m.getConnectionInfo(),
                    m.getCurrentPosition(),
                    m.getVelocity()));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        for (DcMotorEx m : motors) m.setPower(0);
    }
}
