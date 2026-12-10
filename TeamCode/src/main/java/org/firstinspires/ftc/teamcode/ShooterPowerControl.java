package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Shooter Power Control", group = "Test")
public class ShooterPowerControl extends LinearOpMode {

    private DcMotorEx shootMotor;

    // กำหนดความแรงเป็นเปอร์เซ็นต์ (0.0 - 1.0)
    private double targetPower = 0.3; // เริ่มต้นที่ 30%
    private final double MAX_POWER = 1.0; // สูงสุด 100%
    private double currentPower = 0;

    private boolean lastGamepadX = false;
    private boolean lastGamepadY = false;

    @Override
    public void runOpMode() {

        shootMotor = hardwareMap.get(DcMotorEx.class, "shootMotor");
        shootMotor.setDirection(DcMotor.Direction.FORWARD);

        // เปลี่ยนเป็น RUN_WITHOUT_ENCODER เพื่อสั่งไฟตรงตามเปอร์เซ็นต์
        shootMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shootMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("SHOOTER READY (POWER MODE)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // ปุ่ม X: เพิ่มความแรงทีละ 0.05 (5%)
            if (gamepad1.x && !lastGamepadX) {
                targetPower += 0.05;
                if (targetPower > MAX_POWER) targetPower = MAX_POWER;
            }
            lastGamepadX = gamepad1.x;

            // ปุ่ม Y: ลดความแรงทีละ 0.05 (5%)
            if (gamepad1.y && !lastGamepadY) {
                targetPower -= 0.05;
                if (targetPower < 0) targetPower = 0;
            }
            lastGamepadY = gamepad1.y;

            // Ramp Down ชะลอความเร็ว
            if (gamepad1.a) {
                currentPower = targetPower;
            } else {
                currentPower *= 0.92;
                if (currentPower < 0.01) currentPower = 0;
            }

            shootMotor.setPower(currentPower);

            telemetry.addData("Shooter Status", gamepad1.a ? "FIRING" : (currentPower > 0 ? "RAMPING DOWN" : "IDLE"));
            telemetry.addData("Target Power (%)", String.format("%.0f%%", targetPower * 100));
            telemetry.addData("Motor Power Applied", currentPower);
            telemetry.addData("Actual Encoder Velocity", shootMotor.getVelocity());
            telemetry.update();
        }
    }
}
