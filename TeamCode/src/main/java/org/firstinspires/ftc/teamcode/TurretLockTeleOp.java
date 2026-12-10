package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Lock TeleOp", group = "Main")
public class TurretLockTeleOp extends OpMode {
    private static final double ENCODER_SPAN_VOLTS = 3.236;
    private static final double ENCODER_MARGIN_VOLTS = 0.025;
    private static final double TURRET_RAD_PER_ENCODER_TURN = 2.0 * Math.PI / 2.75;
    private static final double INIT_STICK_DEADBAND = 0.05;
    private static final double MAX_INIT_POWER = 0.40;
    private static final double MAX_HOLD_POWER = 0.30;
    private static final double HOLD_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double TURRET_KP = 0.8;
    private static final double TURRET_KS = 0.04;

    private final System robot = new System();
    private AnalogInput turretEncoder;
    private boolean robotReady;

    private boolean hasEncoderSample;
    private double previousPhase;
    private double turretAngleRad;
    private double lockedAngleRad;
    private boolean holdEnabled;
    private double encoderVoltage;
    private double batteryVoltage;

    private boolean flowersUp = true;
    private boolean previousFlowerButton;
    private boolean previousGateButton;
    private boolean previousFeedButton;
    private boolean previousRpmUp;
    private boolean previousRpmDown;
    private boolean previousYawResetButton;
    private double nectarRpm = 1400.0;

    @Override
    public void init() {
        robot.motorSetup(hardwareMap, robot.motorConfigs);
        robot.servoSetup(hardwareMap, robot.servoConfigs);
        robot.setDirection(robot.motorReverses);
        robot.setEncoder(robot.motorEncodes);
        robotReady = true;

        robot.pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        robot.nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stopHardware();
        turretEncoder = hardwareMap.get(AnalogInput.class, "pollenturretencoder");
        robot.imuSetup(hardwareMap, robot.imuConfig,
                RevHubOrientationOnRobot.LogoFacingDirection.FORWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP);
        setFlowers();
    }

    @Override
    public void init_loop() {
        boolean encoderValid = sampleTurret();
        double stick = gamepad2.right_stick_x;
        double power = encoderValid && Math.abs(stick) > INIT_STICK_DEADBAND
                ? stick * MAX_INIT_POWER : 0.0;
        robot.pollenTurret.setPower(power);

        telemetry.addLine("G2 right stick X: position turret. START: lock angle.");
        telemetry.addData("Turret encoder", encoderValid ? "Ready" : "Invalid");
        telemetry.addData("G2 stick X / turret power", "%+.2f / %+.2f", stick, power);
        telemetry.addData("Turret angle from INIT", "%.1f deg",
                Math.toDegrees(turretAngleRad));
        telemetry.update();
    }

    @Override
    public void start() {
        robot.pollenTurret.setPower(0.0);
        holdEnabled = sampleTurret();
        lockedAngleRad = turretAngleRad;
        robot.imuResetYaw();
        previousYawResetButton = gamepad1.left_bumper;
        previousFlowerButton = gamepad2.a;
        previousGateButton = gamepad2.b;
        previousFeedButton = gamepad2.y;
        previousRpmUp = gamepad1.right_trigger_pressed;
        previousRpmDown = gamepad1.left_trigger_pressed;
    }

    @Override
    public void loop() {
        updateTurretHold();
        updateDrive();
        updateFeed();
        updateFlywheels();

        telemetry.addData("Turret hold", holdEnabled ? "Active" : "Disabled: encoder invalid");
        telemetry.addData("Turret current / locked", "%.1f / %.1f deg from INIT",
                Math.toDegrees(turretAngleRad), Math.toDegrees(lockedAngleRad));
        telemetry.addData("Turret encoder / power", "%.3f V / %+.2f",
                encoderVoltage, robot.pollenTurret.getPower());
        telemetry.addData("Pollen RPM", "%.0f / 2800",
                System.pollenTpsToRpm(robot.pollenShooter.getVelocity()));
        telemetry.addData("Nectar RPM", "%.0f / %.0f",
                System.nectarTpsToRpm(robot.nectarShooter.getVelocity()), nectarRpm);
        telemetry.addData("Flywheel power (P/N)", "%.2f / %.2f",
                robot.pollenShooter.getPower(), robot.nectarShooter.getPower());
        telemetry.addData("Battery", "%.2f V", batteryVoltage);
        telemetry.addData("Intake / transfer", "%+.2f / %+.2f",
                robot.intake.getPower(), robot.transfer.getPower());
        telemetry.addData("Pollen / nectar gate", "%s / %s",
                robot.pollenGate.getPosition() >= 0.75 ? "Closed" : "Open",
                robot.nectarGate.getPosition() >= 0.75 ? "Closed" : "Open");
        telemetry.addData("Flowers", flowersUp ? "Up" : "Down");
        telemetry.addData("Feed sequence", robot.isShootingSequenceActive()
                ? String.format("%.2f / %.2f s", robot.getShootingSequenceElapsedSeconds(),
                        robot.getShootingSequenceDurationSeconds())
                : "Idle");
        telemetry.update();
    }

    private boolean sampleTurret() {
        encoderVoltage = turretEncoder.getVoltage();
        if (!Double.isFinite(encoderVoltage) || encoderVoltage < -ENCODER_MARGIN_VOLTS
                || encoderVoltage > ENCODER_SPAN_VOLTS + ENCODER_MARGIN_VOLTS) {
            return false;
        }

        double phase = Range.clip(encoderVoltage / ENCODER_SPAN_VOLTS, 0.0, 1.0);
        if (hasEncoderSample) {
            double delta = phase - previousPhase;
            if (delta > 0.5) {
                delta -= 1.0;
            } else if (delta < -0.5) {
                delta += 1.0;
            }
            turretAngleRad += delta * TURRET_RAD_PER_ENCODER_TURN;
        }
        previousPhase = phase;
        hasEncoderSample = true;
        return true;
    }

    private void updateTurretHold() {
        if (!sampleTurret()) {
            holdEnabled = false;
        }
        double error = lockedAngleRad - turretAngleRad;
        double power = 0.0;
        if (holdEnabled && Math.abs(error) > HOLD_TOLERANCE_RAD) {
            power = TURRET_KP * error + Math.copySign(TURRET_KS, error);
        }
        robot.pollenTurret.setPower(Range.clip(power, -MAX_HOLD_POWER, MAX_HOLD_POWER));
    }

    private void updateDrive() {
        boolean yawResetButton = gamepad1.left_bumper;
        if (yawResetButton && !previousYawResetButton) {
            robot.imuResetYaw();
        }
        previousYawResetButton = yawResetButton;

        double x = gamepad1.left_stick_x;
        double y = -gamepad1.left_stick_y;
        double turn = gamepad1.right_stick_x * 0.8;
        if (Math.abs(x) <= 0.01 && Math.abs(y) <= 0.01 && Math.abs(turn) <= 0.01) {
            robot.stopDrive();
            return;
        }
        double heading = robot.getHeading();
        double strafe = x * Math.cos(heading) + y * Math.sin(heading);
        double forward = -x * Math.sin(heading) + y * Math.cos(heading);
        double scale = Math.max(1.0, Math.abs(strafe) + Math.abs(forward) + Math.abs(turn));
        robot.drive((forward + strafe + turn) / scale, (forward - strafe - turn) / scale,
                (forward - strafe + turn) / scale, (forward + strafe - turn) / scale);
    }

    private void updateFeed() {
        robot.updateShootingSequence();
        boolean feedButton = gamepad2.y;
        if (feedButton && !previousFeedButton) {
            robot.toggleShootingSequence();
        }
        previousFeedButton = feedButton;

        boolean gateButton = gamepad2.b;
        if (!robot.isShootingSequenceActive() && !robot.shootingSequenceStoppedThisLoop()) {
            double power = -gamepad2.left_stick_y;
            robot.collect(Math.abs(power) >= 0.05 ? power : 0.0);
            if (!gateButton && previousGateButton) {
                boolean gatesClosed = robot.pollenGate.getPosition() >= 0.75;
                robot.setPollenGate(gatesClosed ? 0.45 : 1.0);
                robot.setNectarGate(gatesClosed ? 0.0 : 1.0);
            }
        }
        previousGateButton = gateButton;

        boolean flowerButton = gamepad2.a;
        if (!flowerButton && previousFlowerButton) {
            flowersUp = !flowersUp;
            setFlowers();
        }
        previousFlowerButton = flowerButton;
    }

    private void setFlowers() {
        double position = flowersUp ? 0.2 : 1.0;
        robot.flowerL.setPosition(1.0 - position);
        robot.flowerR.setPosition(position);
    }

    private void updateFlywheels() {
        boolean rpmUp = gamepad1.right_trigger_pressed;
        boolean rpmDown = gamepad1.left_trigger_pressed;
        if (!rpmUp && previousRpmUp) {
            nectarRpm = Math.min(6000.0, nectarRpm + 20.0);
        }
        if (!rpmDown && previousRpmDown) {
            nectarRpm = Math.max(0.0, nectarRpm - 20.0);
        }
        previousRpmUp = rpmUp;
        previousRpmDown = rpmDown;

        batteryVoltage = robot.getBatteryVoltage(hardwareMap);
        double compensation = Double.isFinite(batteryVoltage) && batteryVoltage > 0.0
                ? 12.0 / batteryVoltage : 1.0;
        setFlywheel(robot.pollenShooter, System.pollenRpmToTps(2800.0),
                0.1, 0.00035, 0.00550, compensation);
        setFlywheel(robot.nectarShooter, System.nectarRpmToTps(nectarRpm),
                0.035, 0.00039, 0.0062, compensation);
    }

    private static void setFlywheel(DcMotorEx motor, double targetTps, double ks,
                                    double kv, double kp, double voltageCompensation) {
        double power = 0.0;
        if (targetTps > 0.0) {
            power = ks + kv * targetTps + kp * (targetTps - motor.getVelocity());
        }
        motor.setPower(Range.clip(power * voltageCompensation, 0.0, 1.0));
    }

    @Override
    public void stop() {
        if (robotReady) {
            stopHardware();
        }
    }

    private void stopHardware() {
        robot.pollenTurret.setPower(0.0);
        robot.nectarTurret.setPower(0.0);
        robot.stopDrive();
        robot.stopShooter();
        robot.cancelShootingSequence();
    }
}
