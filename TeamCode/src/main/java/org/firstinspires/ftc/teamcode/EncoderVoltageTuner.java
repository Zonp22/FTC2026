package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Encoder Voltage Tuner", group = "Tuning")
public class EncoderVoltageTuner extends LinearOpMode {
    private static final String TURRET_SERVO_NAME = "pollenturret";
    private static final String TURRET_ENCODER_NAME = "pollenturretencoder";

    private static final double MAX_MANUAL_POWER = 0.10;
    private static final double SERVO_TURNS_PER_TURRET_TURN = 2.75;
    private static final double TURRET_DEGREES_PER_SERVO_TURN =
            360.0 / SERVO_TURNS_PER_TURRET_TURN;

    @Override
    public void runOpMode() {
        CRServo turret = hardwareMap.get(CRServo.class, TURRET_SERVO_NAME);
        AnalogInput encoder = hardwareMap.get(
                AnalogInput.class,
                TURRET_ENCODER_NAME
        );

        telemetry.addLine("Encoder Voltage Tuner ready");
        telemetry.addLine("Use G1 left stick X to rotate slowly");
        telemetry.addLine("Press G1 X to reset the recorded range");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            return;
        }

        double minimumVoltage = Double.POSITIVE_INFINITY;
        double maximumVoltage = Double.NEGATIVE_INFINITY;
        boolean previousX = false;

        try {
            while (opModeIsActive()) {
                boolean xPressed = gamepad1.x;
                if (xPressed && !previousX) {
                    minimumVoltage = Double.POSITIVE_INFINITY;
                    maximumVoltage = Double.NEGATIVE_INFINITY;
                }
                previousX = xPressed;

                double voltage = encoder.getVoltage();
                boolean voltageValid = Double.isFinite(voltage)
                        && voltage >= 0.0
                        && voltage <= encoder.getMaxVoltage();

                if (voltageValid) {
                    minimumVoltage = Math.min(minimumVoltage, voltage);
                    maximumVoltage = Math.max(maximumVoltage, voltage);
                }

                double turretPower = Range.clip(
                        gamepad1.left_stick_x,
                        -1.0,
                        1.0
                ) * MAX_MANUAL_POWER;
                turret.setPower(turretPower);

                boolean hasMeasurement = Double.isFinite(minimumVoltage)
                        && Double.isFinite(maximumVoltage);

                telemetry.addLine("Sweep the turret through more than one AXON turn");
                telemetry.addData(
                        "Required turret sweep",
                        "> %.2f deg",
                        TURRET_DEGREES_PER_SERVO_TURN
                );
                telemetry.addData("Encoder valid", voltageValid);
                telemetry.addData("Current voltage", "%.4f V", voltage);
                telemetry.addData(
                        "Minimum voltage",
                        hasMeasurement ? "%.4f V" : "No sample",
                        minimumVoltage
                );
                telemetry.addData(
                        "Maximum voltage",
                        hasMeasurement ? "%.4f V" : "No sample",
                        maximumVoltage
                );
                telemetry.addData(
                        "Voltage span",
                        hasMeasurement ? "%.4f V" : "No sample",
                        maximumVoltage - minimumVoltage
                );
                telemetry.addData("Turret power", "%.3f", turretPower);
                telemetry.addLine("Copy the stable min/max values into TurretAiming");
                telemetry.update();
            }
        } finally {
            turret.setPower(0.0);
        }
    }
}
