package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Configurable
@TeleOp(name = "TeleOp-Stupid")
public class TeleOpStupid extends OpMode {

    public static double targetVelocity = 1050;

    public static double velocitykP = 12;
    public static double velocitykI = 0;
    public static double velocitykD = 2.5;
    public static double velocitykF = 22;

    public static double[] rightFootPositions = {0.16, 0.0};
    public static double[] leftFootPositions = {0.16, 0.0};
    public static double[] wedgePositions = {0.0, 0.6};

    public static double driverForwardDeg = 180;

    private DcMotorEx leftFront, rightFront, leftBack, rightBack;
    private DcMotorEx flywheelMotor, stage1IntakeMotor, stage2IntakeMotor;

    private Servo rightFootServo, leftFootServo, wedgeServo;

    private IMU imu;
    private TelemetryManager panelsTelemetry;
    private VoltageSensor batterySensor;

    private double headingOffsetRad;

    // Shooting sequence timer
    private ElapsedTime shotTimer = new ElapsedTime();
    private boolean aWasPressed = false;

    @Override
    public void init() {

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        // Hardware mapping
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

        // Motor directions
        rightFront.setDirection(DcMotor.Direction.REVERSE);
        rightBack.setDirection(DcMotor.Direction.REVERSE);

        stage1IntakeMotor.setDirection(DcMotor.Direction.REVERSE);

        // Flywheel configuration
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flywheelMotor.setVelocityPIDFCoefficients(
                velocitykP,
                velocitykI,
                velocitykD,
                velocitykF
        );

        // Intake configuration
        stage2IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Drivetrain configuration
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Battery voltage
        batterySensor = hardwareMap.voltageSensor.iterator().next();

        // IMU configuration
        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));

        headingOffsetRad = Math.toRadians(driverForwardDeg);

        // Initial servo position
        wedgeServo.setPosition(wedgePositions[1]);
    }

    @Override
    public void loop() {

        // Reset field-centric heading
        if (gamepad1.options) {
            imu.resetYaw();
            headingOffsetRad = Math.toRadians(driverForwardDeg);
        }

        if (gamepad1.shareWasPressed()) {
            imu.resetYaw();
            headingOffsetRad = Math.toRadians(driverForwardDeg);
        }

        // Field-centric driving
        double botHeading = imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.RADIANS);

        double fieldHeading = AngleUnit.normalizeRadians(
                botHeading + headingOffsetRad
        );

        double driveHeading = fieldHeading - Math.toRadians(driverForwardDeg);

        double inputAxial = -gamepad1.left_stick_y;
        double inputLateral = gamepad1.left_stick_x;
        double yaw = gamepad1.right_stick_x;

        double lateral = inputLateral * Math.cos(-driveHeading)
                - inputAxial * Math.sin(-driveHeading);

        double axial = inputLateral * Math.sin(-driveHeading)
                + inputAxial * Math.cos(-driveHeading);

        double leftFrontPower = axial + lateral + yaw;
        double rightFrontPower = axial - lateral - yaw;
        double leftBackPower = axial - lateral + yaw;
        double rightBackPower = axial + lateral - yaw;

        double max = Math.max(
                Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower)),
                Math.max(Math.abs(leftBackPower), Math.abs(rightBackPower))
        );

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFront.setPower(leftFrontPower);
        rightFront.setPower(rightFrontPower);
        leftBack.setPower(leftBackPower);
        rightBack.setPower(rightBackPower);

        // Intake controls
        if (gamepad1.right_trigger > 0.1) {
            stage1IntakeMotor.setPower(1);
        }
        else if (gamepad1.left_trigger > 0.1) {
            stage1IntakeMotor.setPower(-1);
            stage2IntakeMotor.setPower(-1);
        }
        else {
            stage1IntakeMotor.setPower(0);
            stage2IntakeMotor.setPower(0);
        }

        // Flywheel velocity control
        flywheelMotor.setVelocity(targetVelocity);

        // Shooting sequence
        if (gamepad1.a) {

            rightFootServo.setPosition(rightFootPositions[0]);
            leftFootServo.setPosition(leftFootPositions[0]);

            // Stage 1 runs continuously
            stage1IntakeMotor.setPower(1);

            // Reset timer when A is initially pressed
            if (!aWasPressed) {
                shotTimer.reset();
                aWasPressed = true;
            }

            // Stage 2 pulses every second:
            // 0.5 seconds ON, 0.5 seconds OFF
            if (shotTimer.seconds() % 1.0 < 0.5) {
                stage2IntakeMotor.setPower(1);
            }
            else {
                stage2IntakeMotor.setPower(0);
            }

        }
        else {

            rightFootServo.setPosition(rightFootPositions[1]);
            leftFootServo.setPosition(leftFootPositions[1]);

            aWasPressed = false;
        }

        // Wedge controls
        if (gamepad1.dpad_up && wedgeServo.getPosition() != wedgePositions[1]) {
            wedgeServo.setPosition(wedgePositions[1]);
        }
        else if (gamepad1.dpad_up && wedgeServo.getPosition() != wedgePositions[0]) {
            wedgeServo.setPosition(wedgePositions[0]);
        }

        // Flywheel telemetry
        double currentVelocity = flywheelMotor.getVelocity();
        double velocityError = targetVelocity - currentVelocity;

        telemetry.addData("Flywheel Target Velocity", targetVelocity);
        telemetry.addData("Flywheel Current Velocity", currentVelocity);
        telemetry.addData("Flywheel Velocity Error", velocityError);
        telemetry.addData("Flywheel On Target",
                Math.abs(velocityError) < 20);

        telemetry.addData("Flywheel kP", velocitykP);
        telemetry.addData("Flywheel kI", velocitykI);
        telemetry.addData("Flywheel kD", velocitykD);
        telemetry.addData("Flywheel kF", velocitykF);
        telemetry.addData("Flywheel Power", flywheelMotor.getPower());

        // General telemetry
        telemetry.addData("Battery Voltage", batterySensor.getVoltage());
        telemetry.addData("Bot Heading (Degrees)", Math.toDegrees(botHeading));
        telemetry.addData("Wedge Position", wedgeServo.getPosition());

        // Panels telemetry
        panelsTelemetry.debug("Flywheel Target Velocity", targetVelocity);
        panelsTelemetry.debug("Flywheel Current Velocity", currentVelocity);
        panelsTelemetry.debug("Flywheel Velocity Error", velocityError);
        panelsTelemetry.addData("Flywheel Power", flywheelMotor.getPower());
        panelsTelemetry.debug("Field Heading (Degrees)", Math.toDegrees(fieldHeading));

        panelsTelemetry.update(telemetry);
    }
}