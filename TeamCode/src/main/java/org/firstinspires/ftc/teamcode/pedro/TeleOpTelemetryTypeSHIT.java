package org.firstinspires.ftc.teamcode.pedro;

import static java.lang.Math.PI;
import static java.lang.Math.atan2;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.Vector;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

@TeleOp(name = "Launcher and Limelight TeleOp", group = "Tests")
public class TeleOpTelemetryTypeSHIT extends OpMode {
    private static final double RPM_STEP = 50.0;
    private static final double MAX_RPM = 6000.0;
    private static final double MAX_TURRET_POWER = 0.5;
    private static final double TURRET_STICK_DEADBAND = 0.05;
    private static final int PIPELINE_COUNT = 10;
    private static final Vector2D RED_HIVE = Vector2D.cartesian(57.5,55.5);
    private boolean pressable = true;
    private boolean auto = false;
    private int neg = -1;
    private int powMode = 0;
    private double lastAngle, forwardAngle;
    private Drivetrain drivetrain;


    private DcMotor intake, transfer;
    private Launcher launcher;
    private Servo stopper;
    private Limelight limelight;
    private Limelight3A camera;
    private GoBildaPinpointDriver pinpoint;
    private ExecutorService cameraExecutor;
    private CompletableFuture<Boolean> pipelineSwitch;
    private int requestedPipeline;
    private double targetRpm1;
    private double targetRpm2;
    private boolean mode;

    @Override
    public void init() {
        stopper = hardwareMap.get(Servo.class, "stopper");
        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        intake = hardwareMap.tryGet(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        transfer = hardwareMap.tryGet(DcMotor.class, "transfer");
        launcher = new Launcher(hardwareMap);
        launcher.stop();
        camera = hardwareMap.get(Limelight3A.class, "limelight");
        limelight = new Limelight(camera);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
        cameraExecutor = Executors.newSingleThreadExecutor();
        camera.start();
        lastAngle = launcher.getAngle();
        if (pinpoint != null) {
            PinpointConfig cfg = Constants.localizerConfig;

            pinpoint.setOffsets(
                    cfg.xPodOffset.get(),
                    cfg.yPodOffset.get(),
                    cfg.offsetUnits.get()
            );

            pinpoint.setEncoderResolution(cfg.podType.get());

            pinpoint.setEncoderDirections(
                    cfg.xPodDirection.get(),
                    cfg.yPodDirection.get()
            );
            pinpoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, 9, 7.5,
                    AngleUnit.DEGREES, 90.0));
            pinpoint.recalibrateIMU();
        }
    }



    @Override
    public void init_loop() {
        showTelemetry();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();
        camera.start();
        forwardAngle = launcher.getAngle();
    }

    @Override
    public void loop() {
        if(gamepad1.left_stick_button) {
            auto = true;
        }
        if (gamepad1.right_stick_button) {
            auto = false;
        }
        if(gamepad1.yWasPressed()) {
            stopper.setPosition(stopper.getPosition() +(neg*.16));
            neg = -neg;
        }
        if(gamepad1.aWasPressed()) {
            powMode += 1;
        }
        if(((Math.abs(gamepad1.left_stick_x) > 0.5 || Math.abs(gamepad1.left_stick_y) > 0.5)) && (powMode % 3 ==0)) {
            lastAngle = Math.toDegrees(Math.atan2(gamepad1.left_stick_y, gamepad1.left_stick_x));
        }
        if (powMode % 3 == 2) {
            Pose2D pose = pinpoint.getPosition();
            Vector2D robot = Vector2D.cartesian(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
            double bearing = Math.toDegrees(Math.atan2(
                    RED_HIVE.y() - pose.getY(DistanceUnit.INCH),
                    RED_HIVE.x() - pose.getX(DistanceUnit.INCH)
            ));

            lastAngle = forwardAngle - bearing
                    + pose.getHeading(AngleUnit.DEGREES);
        }
        if(powMode % 3 != 1) {
            launcher.updateAngle(lastAngle);
        }

        updateLauncher();

//        if (gamepad1.xWasPressed()) {
//            if (camera.isRunning()) {
//                camera.stop();
//            } else {
//                camera.start();
//            }
        //}
        if (gamepad1.dpadLeftWasPressed()) {
            changePipeline(-1);
        } else if (gamepad1.dpadRightWasPressed()) {
            changePipeline(1);
        }
        showTelemetry();
        intake.setPower(Math.abs(gamepad1.left_trigger) > TURRET_STICK_DEADBAND ? gamepad1.left_trigger *.9 : 0.0);
        if (gamepad1.x) {
            transfer.setPower(0.7);
        } else {
            transfer.setPower(0);
        }
        drivetrain.drive(new DrivePowers(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        ), true);
    }

    private void updateLauncher() {
        if (gamepad1.b) {
            targetRpm1 = 0.0;
            targetRpm2 = 0.0;
            launcher.stop();
            return;
        }
        if(!auto) {
            if (gamepad1.rightBumperWasPressed() && pressable) {
                if (targetRpm1 + RPM_STEP <= MAX_RPM && targetRpm2 + RPM_STEP <= MAX_RPM) {
                    pressable = false;
                    targetRpm1 += RPM_STEP;
                    targetRpm2 += RPM_STEP;
                }
            }
            if (gamepad1.leftBumperWasPressed()) {
                if (targetRpm1 - RPM_STEP >= 0 && targetRpm2 - RPM_STEP >= 0) {
                    pressable = false;
                    targetRpm1 -= RPM_STEP;
                    targetRpm2 -= RPM_STEP;
                }
            }
        } else {
            Pose2D pose = pinpoint.getPosition();
            Vector2D robot = Vector2D.cartesian(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
            targetRpm1 = 14.2826 *robot.distance(RED_HIVE) + 3063.62378;
            targetRpm2 = 14.2826 *robot.distance(RED_HIVE) + 3063.62378;
        }
        if(gamepad1.left_stick_button) {
            auto = true;
        }
        if (!gamepad1.right_bumper && !gamepad1.left_bumper) {
            pressable = true;
        }
        launcher.setRPM(targetRpm1);
        launcher.setRPM2(targetRpm2);
        if (powMode % 3 == 1) {
            double pow = gamepad1.right_trigger;
            launcher.setTurretPower(Math.abs(pow) > TURRET_STICK_DEADBAND ? pow * MAX_TURRET_POWER : 0.0);
        }
    }

    private void changePipeline(int direction) {
        if (pipelineSwitch != null && !pipelineSwitch.isDone()) {
            return;
        }

        LLResult result = limelight.getLatestResult();
        int currentPipeline = result == null ? 0 : result.getPipelineIndex();
        if (pipelineSwitch != null && pipelineSwitch.getNow(false)) {
            currentPipeline = requestedPipeline;
        }
        int nextPipeline = (currentPipeline + direction + PIPELINE_COUNT) % PIPELINE_COUNT;
        requestedPipeline = nextPipeline;

        // The camera's HTTP request can block, so keep it off the OpMode loop.
        pipelineSwitch = CompletableFuture
                .supplyAsync(() -> camera.pipelineSwitch(nextPipeline), cameraExecutor)
                .exceptionally(error -> false);
    }

    private void showTelemetry() {
        telemetry.addData("stop class", stopper.getClass());
        telemetry.addData("stop pos", stopper.getPosition());
        telemetry.addData("last angle", lastAngle);
        telemetry.addData("servo pow", launcher.getTurretPower());
        telemetry.addData("powMode", powMode);
        telemetry.addData("tjin", launcher.findPowers(Math.toDegrees(Math.atan2(gamepad1.left_stick_y, gamepad1.left_stick_x))));
        telemetry.addLine("D-pad up/down: ML  |  Y/A: ML2  |  Bumpers: both RPMs");
        telemetry.addLine("Right stick X: turret  |  B: stop launcher and turret");
        telemetry.addLine("D-pad left/right: pipeline  |  X: pause/resume camera");

        telemetry.addData("ML RPM", "%.0f actual / %.0f target", launcher.getRPM(), targetRpm1);
        telemetry.addData("ML2 RPM", "%.0f actual / %.0f target", launcher.getRPM2(), targetRpm2);
        telemetry.addData("Turret angle", "%.1f deg", launcher.getAngle());
        telemetry.addData("Turret encoder", "%.3f V", launcher.getTurretEncoderVoltage());
        telemetry.addData("Turret power", "%.2f", launcher.getTurretPower());

        if (pinpoint == null) {
            telemetry.addData("Robot heading", "Pinpoint unavailable");
        } else {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            Vector2D robot = Vector2D.cartesian(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH));
            telemetry.addData("Red front hive (Pinpoint)", "%.1f in", robot.distance(RED_HIVE));
            telemetry.addData("Pinpoint status", pinpoint.getDeviceStatus());
            telemetry.addData("Robot heading (Pinpoint)", "%.1f deg", pinpoint.getHeading(AngleUnit.DEGREES));
        }

        showLimelightTelemetry();
        telemetry.update();
    }

    private void showLimelightTelemetry() {
        limelight.update();

        LLResult result = limelight.getLatestResult();
        telemetry.addData("Limelight polling", camera.isRunning());
        telemetry.addData("Limelight connected", camera.isConnected());
        if (pipelineSwitch != null) {
            String status = "switching";
            if (pipelineSwitch.isDone()) {
                status = pipelineSwitch.getNow(false) ? "accepted" : "failed";
            }
            telemetry.addData("Pipeline request", "%d (%s)", requestedPipeline, status);
        }
        telemetry.addData("Red hive (last seen)", limelight.getHiveState(Robot.Alliance.RED));
        telemetry.addData("Blue hive (last seen)", limelight.getHiveState(Robot.Alliance.BLUE));
        LLResultTypes.FiducialResult redTag = limelight.getRedFrontHiveTag();
        if (redTag == null) {
            telemetry.addData("Red front tag (Limelight)", "No fresh 3D pose");
        } else {
            Position tag = redTag.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.INCH);
            telemetry.addData("Red front tag (Limelight)", "#%d, %.1f in horizontal",
                    redTag.getFiducialId(), Math.hypot(tag.x, tag.y));
        }
        if (result == null) {
            return;
        }

        telemetry.addData("Active pipeline", "%d (%s)", result.getPipelineIndex(), result.getPipelineType());
        telemetry.addData("Limelight frame age", "%d ms", result.getStaleness());
        telemetry.addData("Limelight target valid", result.isValid());
        if (!result.isValid()) {
            return;
        }

        telemetry.addData("Limelight target", "tx %.2f deg, ty %.2f deg, area %.2f%%",
                result.getTx(), result.getTy(), result.getTa());
        telemetry.addData("AprilTag count", result.getFiducialResults().size());
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            double height = tag.getTargetPoseRobotSpace().getPosition().toUnit(DistanceUnit.INCH).z;
            telemetry.addData("AprilTag " + tag.getFiducialId(), "tx %.2f deg, ty %.2f deg, z %.1f in",
                    tag.getTargetXDegrees(), tag.getTargetYDegrees(), height);
        }

        if (result.getBotposeTagCount() > 0) {
            Pose3D pose = result.getBotpose();
            telemetry.addData("Limelight raw botpose", "x %.2f m, y %.2f m, heading %.1f deg",
                    pose.getPosition().x, pose.getPosition().y, pose.getOrientation().getYaw(AngleUnit.DEGREES));
        }
    }

    @Override
    public void stop() {
        if (launcher != null) {
            launcher.stop();
        }
        if (cameraExecutor != null) {
            cameraExecutor.shutdownNow();
        }
        if (camera != null) {
            camera.stop();
        }
    }
}
