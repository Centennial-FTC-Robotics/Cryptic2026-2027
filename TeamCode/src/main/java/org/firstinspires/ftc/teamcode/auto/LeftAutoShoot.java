package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
@Autonomous(name = "Left-Autonomous-Shoot")
public class LeftAutoShoot extends OpMode {

    private DcMotorEx stage1IntakeMotor, stage2IntakeMotor, flywheelMotor;
    private Servo leftFootServo, rightFootServo, wedgeServo;

    public static double targetVelocity = 1140;
    public static double shootPower = 1;

    public static double velocitykP = 20;
    public static double velocitykI = 0;
    public static double velocitykD = 8;
    public static double velocitykF = 24;

    public static double pauseSeconds = 10;
    public static double shootingDuration = 4;

    public static double[] rightFootPositions = {0.16, 0.0};
    public static double[] leftFootPositions = {0.16, 0.0};

    public static double[] wedgePositions = {0.0, 0.6};

    private Follower follower;
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose startPose = poseFactory.of(118, 6, 90);
    private static final Pose drive1Pose = poseFactory.of(118, 24, 90);
    private static final Pose shot1Pose = poseFactory.of(84, 18, 90);
    private static final Pose parkPose = poseFactory.of(128, 42, 180);

    private Path score1()   { return curve(startPose, drive1Pose, shot1Pose).linear(startPose, shot1Pose); }
    private Path park()     { return line(shot1Pose, parkPose).linear(shot1Pose, parkPose); }

    private Command shootSequence(double delaySeconds) {
        final ElapsedTime timer = new ElapsedTime();

        return Command.build()
            .setStart(() -> { timer.reset(); })
                .setExecute(() -> {
                    flywheelMotor.setVelocity(targetVelocity);

                    if (timer.seconds() >= delaySeconds) {
                        leftFootServo.setPosition(leftFootPositions[0]);
                        rightFootServo.setPosition(rightFootPositions[0]);

                        stage1IntakeMotor.setPower(1);
                        stage2IntakeMotor.setPower(1);

                        flywheelMotor.setPower(shootPower);
                    } else {
                        leftFootServo.setPosition(leftFootPositions[1]);
                        rightFootServo.setPosition(rightFootPositions[1]);

                        stage2IntakeMotor.setPower(0);
                        flywheelMotor.setVelocity(targetVelocity);
                    }
                })
            .setDone(() -> timer.seconds() >= delaySeconds + shootingDuration)
            .setEnd(endCondition -> {
                stage1IntakeMotor.setPower(0);
                stage2IntakeMotor.setPower(0);

                leftFootServo.setPosition(leftFootPositions[1]);
                rightFootServo.setPosition(rightFootPositions[1]);

                flywheelMotor.setVelocity(targetVelocity);
            });
    }

    private Command autonomousRoutine() {
        return sequential(
                waitMs((pauseSeconds - 1) * 1000),
                follow(follower, score1()),
                shootSequence(0.5),
                follow(follower, park())
        );
    }


    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        stage1IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage1Intake");
        stage2IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage2Intake");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");

        leftFootServo = hardwareMap.get(Servo.class, "leftFoot");
        rightFootServo = hardwareMap.get(Servo.class, "rightFoot");
        wedgeServo = hardwareMap.get(Servo.class, "wedge");

        stage1IntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        stage2IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setDirection(DcMotorEx.Direction.REVERSE);
        flywheelMotor.setVelocityPIDFCoefficients(velocitykP, velocitykI, velocitykD, velocitykF);

        leftFootServo.setPosition(leftFootPositions[1]);
        rightFootServo.setPosition(rightFootPositions[1]);
        wedgeServo.setPosition(wedgePositions[1]);
    }


    @Override
    public void start() {
        flywheelMotor.setVelocity(targetVelocity);
        schedule(autonomousRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        double currentVelocity = flywheelMotor.getVelocity();
        double velocityError = targetVelocity - currentVelocity;

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));

        telemetry.addLine();

        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addLine();
        telemetry.addData("Flywheel Target Velocity", targetVelocity);
        telemetry.addData("Flywheel Current Velocity", currentVelocity);
        telemetry.addData("Flywheel Velocity Error", velocityError);

        telemetry.addLine();

        telemetry.addData("Flywheel kP", velocitykP);
        telemetry.addData("Flywheel kI", velocitykI);
        telemetry.addData("Flywheel kD", velocitykD);
        telemetry.addData("Flywheel kF", velocitykF);

        telemetry.addLine();

        telemetry.addData("Flywheel Power", flywheelMotor.getPower());

        telemetry.update();
    }
}