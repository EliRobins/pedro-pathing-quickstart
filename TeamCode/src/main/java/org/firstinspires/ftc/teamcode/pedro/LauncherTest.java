package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.MotorControlAlgorithm;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Launcher PIDF Tuning", group = "Tests")
public class LauncherTest extends OpMode {
    private static final DcMotor.RunMode VELOCITY_MODE = DcMotor.RunMode.RUN_USING_ENCODER;
    private static final String[] MOTOR_NAMES = {"mlf", "mlb"};
    private static final double RPM_STEP = 100.0;
    private static final double MAX_RPM = 6000.0;
    private static final double RECOVERY_TOLERANCE = 0.03;

    private enum Gain { P, I, D, F }
    private static final Gain[] GAINS = Gain.values();

    private final DcMotorEx[] motors = new DcMotorEx[MOTOR_NAMES.length];
    private final PIDFCoefficients[] startingGains = new PIDFCoefficients[MOTOR_NAMES.length];
    private final PIDFCoefficients[] currentGains = new PIDFCoefficients[MOTOR_NAMES.length];
    private Launcher launcher;
    private DcMotor intake;
    private DcMotor transfer;
    private int selectedMotor;
    private int selectedGain;
    private double targetRpm = 3000.0;
    private boolean spinning;
    private boolean atSpeed;
    private double dipStartedAt = -1.0;
    private double recoveryMs = -1.0;

    @Override
    public void init() {
        launcher = new Launcher(hardwareMap);
        launcher.stop();
        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        if (intake != null) {
            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            intake.setPower(0.0);
        }
        transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        if (transfer != null) {
            transfer.setPower(0.0);
        }
        for (int motor = 0; motor < motors.length; motor++) {
            motors[motor] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[motor]);
            startingGains[motor] = motors[motor].getPIDFCoefficients(VELOCITY_MODE);
            currentGains[motor] = startingGains[motor];
        }
        telemetry.setMsTransmissionInterval(50);
    }

    @Override
    public void init_loop() {
        showTelemetry(launcher.getRPM(), launcher.getRPM2());
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
    }

    @Override
    public void loop() {
        boolean toggleSpin = gamepad1.rightBumperWasPressed();
        if (gamepad1.b || toggleSpin) {
            spinning = !gamepad1.b && !spinning;
            if (!spinning) {
                launcher.stop();
            }
            resetRecovery();
        }

        if (gamepad1.aWasPressed()) {
            selectedMotor = (selectedMotor + 1) % motors.length;
        }
        if (gamepad1.yWasPressed()) {
            selectedGain = (selectedGain + 1) % GAINS.length;
        }
        int rpmDirection = (gamepad1.dpadUpWasPressed() ? 1 : 0) - (gamepad1.dpadDownWasPressed() ? 1 : 0);
        if (rpmDirection != 0) {
            targetRpm = Range.clip(targetRpm + rpmDirection * RPM_STEP, 0.0, MAX_RPM);
            resetRecovery();
        }
        int gainDirection = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (gamepad1.leftBumperWasPressed()) {
            applyGains(startingGains[selectedMotor]);
        } else if (gainDirection != 0) {
            adjustGain(gainDirection);
        }

        if (spinning) {
            launcher.setRPM(targetRpm);
            launcher.setRPM2(targetRpm);
        }
        if (intake != null) {
            double trigger = gamepad1.left_trigger;
            intake.setPower(!gamepad1.b && trigger > 0.05 ? trigger * 0.9 : 0.0);
        }
        if (transfer != null) {
            transfer.setPower(spinning && targetRpm > 0.0 && gamepad1.x ? 0.7 : 0.0);
        }

        double frontRpm = launcher.getRPM();
        double backRpm = launcher.getRPM2();
        if (spinning && targetRpm > 0.0) {
            updateRecovery(frontRpm, backRpm);
        }
        showTelemetry(frontRpm, backRpm);
    }

    private void adjustGain(int direction) {
        PIDFCoefficients gains = new PIDFCoefficients(currentGains[selectedMotor]);
        switch (GAINS[selectedGain]) {
            case P:
                gains.p = Math.max(0.0, gains.p + direction * 0.1);
                break;
            case I:
                gains.i = Math.max(0.0, gains.i + direction * 0.01);
                break;
            case D:
                gains.d = Math.max(0.0, gains.d + direction * 0.01);
                break;
            case F:
                gains.f = Math.max(0.0, gains.f + direction * 0.25);
                if (gains.f > 0.0) {
                    gains.algorithm = MotorControlAlgorithm.PIDF;
                }
                break;
        }
        applyGains(gains);
    }

    private void applyGains(PIDFCoefficients gains) {
        DcMotorEx motor = motors[selectedMotor];
        motor.setPIDFCoefficients(VELOCITY_MODE, gains);
        currentGains[selectedMotor] = motor.getPIDFCoefficients(VELOCITY_MODE);
        resetRecovery();
    }

    private void updateRecovery(double frontRpm, double backRpm) {
        double tolerance = targetRpm * RECOVERY_TOLERANCE;
        boolean bothInBand = Math.abs(frontRpm - targetRpm) <= tolerance
                && Math.abs(backRpm - targetRpm) <= tolerance;
        double now = getRuntime();
        if (atSpeed && Math.min(frontRpm, backRpm) < targetRpm - tolerance && dipStartedAt < 0.0) {
            dipStartedAt = now;
        }
        if (bothInBand && dipStartedAt >= 0.0) {
            recoveryMs = (now - dipStartedAt) * 1000.0;
            dipStartedAt = -1.0;
        }
        atSpeed = bothInBand;
    }

    private void resetRecovery() {
        atSpeed = false;
        dipStartedAt = -1.0;
        recoveryMs = -1.0;
    }

    private void showTelemetry(double frontRpm, double backRpm) {
        double commandedRpm = spinning ? targetRpm : 0.0;
        telemetry.addData("Wheels", "%s | %.0f RPM setpoint", spinning ? "ON" : "OFF", targetRpm);
        telemetry.addData("mlf", "%.0f RPM | %+.0f error", frontRpm, commandedRpm - frontRpm);
        telemetry.addData("mlb", "%.0f RPM | %+.0f error", backRpm, commandedRpm - backRpm);
        telemetry.addData("Adjusting", "%s %s", MOTOR_NAMES[selectedMotor], GAINS[selectedGain]);
        telemetry.addData("mlf gains", currentGains[0]);
        telemetry.addData("mlb gains", currentGains[1]);
        telemetry.addData("Selected initial gains", startingGains[selectedMotor]);
        telemetry.addData("Both within 3%", atSpeed);
        telemetry.addData("Last RPM recovery", recoveryMs < 0.0 ? "--" : Math.round(recoveryMs) + " ms");
        telemetry.addLine("A: motor | Y: gain | D-pad L/R: adjust gain | LB: reset selected motor");
        telemetry.addLine("D-pad U/D: target | RB: wheels on/off | B: stop | Hold X: feed");
        telemetry.addData("Intake", intake == null ? "Motor not configured" : "Hold left trigger");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (intake != null) {
            intake.setPower(0.0);
        }
        if (transfer != null) {
            transfer.setPower(0.0);
        }
        if (launcher != null) {
            launcher.stop();
        }
        for (int motor = 0; motor < motors.length; motor++) {
            if (currentGains[motor] != startingGains[motor]) {
                motors[motor].setPIDFCoefficients(VELOCITY_MODE, startingGains[motor]);
            }
        }
    }
}
