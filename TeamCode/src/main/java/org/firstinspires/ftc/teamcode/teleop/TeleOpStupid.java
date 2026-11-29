package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Configurable
@TeleOp(name = "TeleOp-Stupid")
public class TeleOpStupid extends OpMode {

    public static double targetVelocity = 1080;
    public static double toleranceFractionHigh = 0.02;

    public static double velocitykP = 5;
    public static double velocitykI = 0.2;
    public static double velocitykD = 2;
    public static double velocitykF = 1 / 2800;

    public static double targetPower = 0.47;

    public static double[] rightFootPositions = { 0.16, 0.0 };        // { Extended, Retracted }
    public static double[] leftFootPositions = { 0.16, 0.0 };         // { Extended, Retracted }
    public static double[] wedgePositions = { 0.0, 0.6 };        // { Extended, Midpoint, Retracted }

    public static double inPerTick = 0.00193071191602763;
    public static double forwardPodY = 0;
    public static double strafePodX = 0;

    public static double driverForwardDeg = 180;

    public static double resetX = 141.5;
    public static double resetY = 141.5;
    public static double resetHeadingDeg = 180;

    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private DcMotorEx flywheelMotor, stage1IntakeMotor, stage2IntakeMotor;
    private Servo rightFootServo, leftFootServo, wedgeServo;

    private IMU imu;
    private TelemetryManager panelsTelemetry;

    private VoltageSensor batterySensor;

    private double headingOffsetRad;
    private double rawX, rawY, rawHeading;
    private double worldX, worldY, worldHeading;

    @Override
    public void init() {
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");
        stage1IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage1Intake");
        stage2IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage2Intake");

        rightFootServo = hardwareMap.get(Servo.class, "rightFoot");
        leftFootServo = hardwareMap.get(Servo.class, "leftFoot");
        wedgeServo = hardwareMap.get(Servo.class, "wedge");

        rightFront.setDirection(DcMotorEx.Direction.REVERSE);
        rightBack.setDirection(DcMotorEx.Direction.REVERSE);

        flywheelMotor.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setVelocityPIDFCoefficients(velocitykP, velocitykI, velocitykD, velocitykF);
        // PIDFCoefficients pidf = flywheelMotor.getPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER);

        batterySensor = hardwareMap.voltageSensor.iterator().next();

        stage1IntakeMotor.setDirection(DcMotor.Direction.REVERSE);
        stage2IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));

        // pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // double mmPerTick = inPerTick * 25.4;
        // pinpoint.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        // pinpoint.setOffsets(strafePodX, forwardPodY, DistanceUnit.INCH);
        // pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        // pinpoint.resetPosAndIMU();

        // rawX = 0;
        // rawY = 0;
        rawHeading = 0;
        // setFieldPose(resetX, resetY, Math.toRadians(resetHeadingDeg));
        headingOffsetRad = Math.toRadians(resetHeadingDeg);

        wedgeServo.setPosition(wedgePositions[1]);

        // telemetry.addData("Default kP: ", pidf.p);
        // telemetry.addData("Default kI: ", pidf.i);
        // telemetry.addData("Default kD: ", pidf.d);
        // telemetry.addData("Default kF: ", pidf.f);
        // telemetry.update();
    }

    /*
    private void updatePinpoint() {
        pinpoint.update();
        if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            rawX = pinpoint.getPosX(DistanceUnit.INCH);
            rawY = pinpoint.getPosY(DistanceUnit.INCH);
            rawHeading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
        }
    }
    */

    private void setFieldPose(double x, double y, double headingRad) {
        worldHeading = headingRad - rawHeading;
        worldX = x - (Math.cos(worldHeading) * rawX - Math.sin(worldHeading) * rawY);
        worldY = y - (Math.sin(worldHeading) * rawX + Math.cos(worldHeading) * rawY);
    }

    private double fieldX() { return worldX + Math.cos(worldHeading) * rawX - Math.sin(worldHeading) * rawY; }
    private double fieldY() { return worldY + Math.sin(worldHeading) * rawX + Math.cos(worldHeading) * rawY; }

    @Override
    public void loop() {
        updatePinpoint();

        if (gamepad1.options) { imu.resetYaw(); headingOffsetRad = Math.toRadians(driverForwardDeg); }

        if (gamepad1.shareWasPressed()) {
            setFieldPose(resetX, resetY, Math.toRadians(resetHeadingDeg));
            imu.resetYaw();
            headingOffsetRad = Math.toRadians(resetHeadingDeg);
        }

        double poseX = fieldX();
        double poseY = fieldY();
        double poseHeading = worldHeading + rawHeading;

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double fieldHeading = AngleUnit.normalizeRadians(botHeading + headingOffsetRad);
        double driveHeading = fieldHeading - Math.toRadians(driverForwardDeg);

        double inputAxial = -gamepad1.left_stick_y;
        double inputLateral = gamepad1.left_stick_x;
        double yaw = gamepad1.right_stick_x;

        double lateral = inputLateral * Math.cos(-driveHeading) - inputAxial * Math.sin(-driveHeading);
        double axial = inputLateral * Math.sin(-driveHeading) + inputAxial * Math.cos(-driveHeading);

        double leftFrontPower = axial + lateral + yaw;
        double rightFrontPower = axial - lateral - yaw;
        double leftBackPower = axial - lateral + yaw;
        double rightBackPower = axial + lateral - yaw;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) { leftFrontPower /= max; rightFrontPower /= max; leftBackPower /= max; rightBackPower /= max; }

        leftFront.setPower(leftFrontPower);
        rightFront.setPower(rightFrontPower);
        leftBack.setPower(leftBackPower);
        rightBack.setPower(rightBackPower);

        if (gamepad1.right_trigger > 0.1) { stage1IntakeMotor.setPower(1); }
        else if (gamepad1.left_trigger > 0.1) { stage1IntakeMotor.setPower(-1); stage2IntakeMotor.setPower(-1); }
        else { stage1IntakeMotor.setPower(0); stage2IntakeMotor.setPower(0); }

        // if (batterySensor.getVoltage() > flywheelSwitchVoltage) flywheelMotor.setPower(flywheelPowerBase);
        // else flywheelMotor.setPower(flywheelPowerBase + batterySensor.getVoltage() * flywheelPowerCoefficient);

        // flywheelMotor.setVelocity(targetVelocity);
        flywheelMotor.setPower(targetPower);

        double flywheelVelocity = flywheelMotor.getVelocity();
        boolean velocityInRange = flywheelVelocity >= targetVelocity && flywheelVelocity < targetVelocity * (1 + toleranceFractionHigh);

        if (gamepad1.a) {
            rightFootServo.setPosition(rightFootPositions[0]);
            leftFootServo.setPosition(leftFootPositions[0]);

            stage1IntakeMotor.setPower(1);
            stage2IntakeMotor.setPower(1);

            // if (velocityInRange) stage2IntakeMotor.setPower(1);
        } else {
            rightFootServo.setPosition(rightFootPositions[1]);
            leftFootServo.setPosition(leftFootPositions[1]);
        }

        if (gamepad1.dpad_up && wedgeServo.getPosition() != wedgePositions[1]) { wedgeServo.setPosition(wedgePositions[1]); }
        else if (gamepad1.dpad_up && wedgeServo.getPosition() != wedgePositions[0]) { wedgeServo.setPosition(wedgePositions[0]); }

        if (gamepad2.y) targetPower = targetPower + 0.01;
        if (gamepad2.a) targetPower = targetPower - 0.01;

        telemetry.addData("Flywheel Target Velocity", targetVelocity);
        telemetry.addData("Flywheel Current Velocity: ", flywheelMotor.getVelocity());
        telemetry.addData("Flywheel kP: ", velocitykP);
        telemetry.addData("Flywheel kI: ", velocitykI);
        telemetry.addData("Flywheel kD: ", velocitykD);
        telemetry.addData("Flywheel kF: ", velocitykF);
        telemetry.addData("Flywheel Power: ", flywheelMotor.getPower());

        telemetry.addData("Battery Voltage", batterySensor.getVoltage());
        telemetry.addData("Bot Heading (Degrees): ", Math.toDegrees(botHeading));
        telemetry.addData("Wedge Position: ", wedgeServo.getPosition());

        panelsTelemetry.debug("Flywheel Target Velocity: ", targetVelocity);
        panelsTelemetry.debug("Flywheel Current Velocity: ", flywheelMotor.getVelocity());
        panelsTelemetry.addData("Flywheel Power: ", flywheelMotor.getPower());
        panelsTelemetry.debug("Pose X: ", poseX);
        panelsTelemetry.debug("Pose Y: ", poseY);
        panelsTelemetry.debug("Pose Heading (Degrees): ", Math.toDegrees(poseHeading));
        panelsTelemetry.debug("Field Heading (Degrees): ", Math.toDegrees(fieldHeading));
        panelsTelemetry.debug("Pinpoint Status: ", String.valueOf(pinpoint.getDeviceStatus()));
        panelsTelemetry.update(telemetry);
    }
}