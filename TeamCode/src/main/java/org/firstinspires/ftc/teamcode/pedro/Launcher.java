package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class Launcher {
    private static final double TICKS_PER_REV = 28.0; // 1:1, 6000 RPM Yellow Jacket

    private final DcMotorEx mainLauncher, mainLauncher2;
    private final CRServo turretServo;
    private final AnalogInput turretEncoder;

    private final double q1 = 2.0 / 60; // first control point
    private final double q2 = 0.4; // second control point
    private final double m = 0.5; // height at which it switches
    private final double epsilon = 0.1;
    private final double r = 1.0; // radius

    public Launcher(HardwareMap hardwareMap) {
        mainLauncher = hardwareMap.get(DcMotorEx.class, "mlf");
        mainLauncher2 = hardwareMap.get(DcMotorEx.class, "mlb");
        mainLauncher.setDirection(DcMotorSimple.Direction.REVERSE);
        mainLauncher.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        mainLauncher2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        turretEncoder = hardwareMap.get(AnalogInput.class, "turretEncoder");
        turretServo = hardwareMap.get(CRServo.class, "turretServo");
    }

    public double interp(double t) {
        final double linearStart = 0.03;
        final double fullPowerAt = 0.5;
        final double startPower = 0.2;

        if (!Double.isFinite(t)) {
            return 0.0;
        }
        if (t < 0) {
            return -interp(-t);
        }
        if (t < linearStart) {
            double p = t / linearStart;
            return startPower * p * p;
        } else if (t < fullPowerAt) {
            double p = fullPowerAt - linearStart;
            return startPower + (1.0 - startPower) * (t - linearStart) / p;
        } else {
            return 1.0;
        }
    }

    public double getRPM() {
        return mainLauncher.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getRPM2() {
        return mainLauncher2.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public void setRPM(double rpm) {
        mainLauncher.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    public void setRPM2(double rpm) {
        mainLauncher2.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    private double modDistance(double currentAngle, double targetAngle) {
        return AngleUnit.normalizeDegrees(currentAngle - targetAngle) / 180.0;
    }

    public void updateAngle(double targetAngle) {
        double distance = modDistance(getAngle(), targetAngle);
        turretServo.setPower(interp(distance));
    }
    public void updateAngleChat(double targetAngle, double turretAngle) {
        double error = AngleUnit.normalizeDegrees(targetAngle - turretAngle);
        // Match updateAngle's servo direction while keeping target-minus-measured telemetry.
        double power = Range.clip(-0.004 * error, -0.35, 0.35);
        turretServo.setPower(Math.abs(error) <= 2.0 ? 0.0 : power);
    }

    public double findPowers(double targetAngle) {
        double currentAngle = getAngle();
        double distance = modDistance(currentAngle, targetAngle);
        double targetPower = interp(distance);
        if (Math.abs(targetPower - turretServo.getPower()) > epsilon) {
            return targetPower;
        } else {
            return -5;
        }
    }

    public double getAngle() {
        return mapValue(getTurretEncoderVoltage(), 0.0, 3.3, 0.0, 360.0);
    }

    public double getTurretEncoderVoltage() {
        return turretEncoder.getVoltage();
    }

    public void setTurretPower(double power) {
        turretServo.setPower(power);
    }

    public double getTurretPower() {
        return turretServo.getPower();
    }

    public void stop() {
        mainLauncher.setPower(0.0);
        mainLauncher2.setPower(0.0);
        setTurretPower(0.0);
    }

    public double mapValue(double value, double in_min, double in_max, double out_min, double out_max) {
        return (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }
}
