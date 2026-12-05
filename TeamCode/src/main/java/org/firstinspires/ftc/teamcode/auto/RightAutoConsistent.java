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
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
@Autonomous(name = "Right-Autonomous-Consistent")
public class RightAutoConsistent extends OpMode {

    private DcMotorEx stage1IntakeMotor, stage2IntakeMotor, flywheelMotor;
    private Servo leftFootServo, rightFootServo, wedgeServo;

    public static double targetVelocity = 1140;
    public static double shootPower = 1;

    public static double velocitykP = 20;
    public static double velocitykI = 0;
    public static double velocitykD = 8;
    public static double velocitykF = 24;

    public static double firstShotDelaySeconds = 10;
    public static double shootingDuration = 3;

    public static double[] rightFootPositions = {0.16, 0.0};
    public static double[] leftFootPositions = {0.16, 0.0};

    public static double[] wedgePositions = {0.0, 0.6};

    private Follower follower;
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose startPose = poseFactory.of(83, 128, 270);
    private static final Pose shot1Pose = poseFactory.of(84, 114, 270);

    private static final Pose intake0Pose = poseFactory.of(132, 120, 90);
    private static final Pose intake1Pose = poseFactory.of(132, 127, 90);

    private static final Pose drive1Pose = poseFactory.of(116, 120, 90);
    private static final Pose drive2Pose = poseFactory.of(116, 40, 90);
    private static final Pose parkPose = poseFactory.of(127, 40, 180);

    private Path score1()   { return line(startPose, shot1Pose).linear(startPose, shot1Pose); }
    private Path intake0()  { return line(shot1Pose, intake0Pose).linear(shot1Pose, intake0Pose); }
    private Path intake1()  { return line(intake0Pose, intake1Pose).constant(intake1Pose); }
    private Path score2()   { return line(intake1Pose, shot1Pose).linear(intake1Pose, shot1Pose); }
    private Path drive1()   { return line(shot1Pose, drive1Pose).linear(shot1Pose, drive1Pose); }
    private Path drive2()   { return line(drive1Pose, drive2Pose).linear(drive1Pose, drive2Pose); }
    private Path park()     { return line(drive2Pose, parkPose).linear(drive2Pose, parkPose); }

    private Command runIntake(float power) {
        return Command.build()
                .setStart(() -> { stage1IntakeMotor.setPower(power); })
                .setEnd(endCondition -> { stage1IntakeMotor.setPower(0); });
    }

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
                follow(follower, score1()),
                shootSequence(firstShotDelaySeconds),

                race(follow(follower, intake0()), runIntake(-1)),
                race(follow(follower, intake1()), runIntake(1)),
                race(runIntake(1), waitMs(1000)),

                follow(follower, score2()),
                shootSequence(0),

                follow(follower, drive1()),
                follow(follower, drive2()),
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

        telemetry.addData("Flywheel On Target", Math.abs(velocityError) < 20);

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