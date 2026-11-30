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
@Autonomous(name = "Right-Autonomous")
public class RightAuto extends OpMode {

    private DcMotorEx stage1IntakeMotor, stage2IntakeMotor, flywheelMotor;
    private Servo leftFootServo, rightFootServo, wedgeServo;

    // Shooter configuration
    public static double targetVelocity = 1050;

    public static double velocitykP = 12;
    public static double velocitykI = 0;
    public static double velocitykD = 3;
    public static double velocitykF = 22;

    // Shooting configuration
    public static double firstShotDelaySeconds = 8;
    public static double shootingDuration = 3;

    // Foot servo positions
    public static double[] rightFootPositions = {0.16, 0.0};
    public static double[] leftFootPositions = {0.16, 0.0};

    // Wedge positions
    public static double[] wedgePositions = {0.0, 0.6};

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(83, 128, 270);

    private final Pose shot1Pose = poseFactory.of(84, 110, 270);
    private final Pose shot2Pose = poseFactory.of(84, 24, 90);

    private final Pose intake01Pose = poseFactory.of(120, 129, 0);
    private final Pose intake02Pose = poseFactory.of(124, 129, 0);
    private final Pose intake03Pose = poseFactory.of(128, 129, 0);
    private final Pose intake04Pose = poseFactory.of(134, 129, 0);

    private final Pose intake2Pose = poseFactory.of(95, 16, 270);
    private final Pose intake2MidPose = poseFactory.of(95, 24, 270);

    private final Pose drive1Pose = poseFactory.of(78, 120, 90);
    private final Pose drive2Pose = poseFactory.of(78, 16, 90);

    private final Pose park = poseFactory.of(128, 42, 180);


    // Paths
    private Path score1() { return line(startPose, shot1Pose).linear(startPose, shot1Pose); }

    private Path intake0() { return line(shot1Pose, intake01Pose).linear(shot1Pose, intake01Pose); }
    private Path intake01() { return line(intake01Pose, intake02Pose).constant(intake01Pose); }
    private Path intake02() { return line(intake02Pose, intake03Pose).constant(intake01Pose); }
    private Path intake03() { return line(intake03Pose, intake04Pose).constant(intake01Pose); }

    private Path drive1() { return line(intake04Pose, drive1Pose).constant(shot2Pose); }
    private Path drive2() { return line(drive1Pose, drive2Pose).constant(shot2Pose); }

    private Path score3() { return line(drive2Pose, shot2Pose).constant(shot2Pose); }
    private Path intake2() { return curve(shot2Pose, intake2MidPose, intake2Pose).constant(intake2Pose); }
    private Path intake3() { return line(intake2Pose, intake2MidPose).constant(intake2Pose); }
    private Path score4() { return line(intake2MidPose, shot2Pose).linear(intake2MidPose, shot2Pose); }

    private Path park() { return line(shot2Pose, park).linear(shot2Pose, park); }


    private Command runIntake(float power) {
        return Command.build()
                .setStart(() -> { stage1IntakeMotor.setPower(power); })
                .setEnd(endCondition -> { stage1IntakeMotor.setPower(0); });
    }


    // Shooter command
    private Command shootSequence(double delaySeconds) {

        final ElapsedTime timer = new ElapsedTime();

        return Command.build()

                .setStart(() -> { timer.reset(); })

                .setExecute(() -> {

                    // Wait for shooting delay
                    if (timer.seconds() >= delaySeconds) {

                        // Extend foot servos
                        leftFootServo.setPosition(leftFootPositions[0]);
                        rightFootServo.setPosition(rightFootPositions[0]);

                        // Stage 1 runs continuously
                        stage1IntakeMotor.setPower(1);

                        // Stage 2 pulses every second
                        // 0.5 seconds ON, 0.5 seconds OFF
                        double shootingTime = timer.seconds() - delaySeconds;

                        if (shootingTime % 1.0 < 0.5) {
                            stage2IntakeMotor.setPower(1);
                        }
                        else {
                            stage2IntakeMotor.setPower(0);
                        }
                    }
                })

                .setDone(() -> timer.seconds() >= delaySeconds + shootingDuration)

                .setEnd(endCondition -> {

                    // Stop intake motors
                    stage1IntakeMotor.setPower(0);
                    stage2IntakeMotor.setPower(0);

                    // Retract foot servos
                    leftFootServo.setPosition(leftFootPositions[1]);
                    rightFootServo.setPosition(rightFootPositions[1]);
                });
    }


    // Autonomous routine
    private Command autonomousRoutine() {

        return sequential(

                follow(follower, score1()),
                shootSequence(firstShotDelaySeconds),

                race(follow(follower, intake0()), runIntake(-1)),

                race(follow(follower, intake01()), runIntake(1)),
                race(runIntake(1), waitMs(100)),

                race(follow(follower, intake02()), runIntake(1)),
                race(runIntake(1), waitMs(100)),

                race(follow(follower, intake03()), runIntake(1)),
                race(runIntake(1), waitMs(100)),

                follow(follower, drive1()),
                follow(follower, drive2()),

                follow(follower, score3()),
                shootSequence(0),

                follow(follower, park())
        );
    }


    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Hardware mapping
        stage1IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage1Intake");
        stage2IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage2Intake");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");

        leftFootServo = hardwareMap.get(Servo.class, "leftFoot");
        rightFootServo = hardwareMap.get(Servo.class, "rightFoot");
        wedgeServo = hardwareMap.get(Servo.class, "wedge");


        // Motor directions
        stage1IntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);


        // Intake configuration
        stage2IntakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        // Flywheel configuration
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        flywheelMotor.setVelocityPIDFCoefficients(
                velocitykP,
                velocitykI,
                velocitykD,
                velocitykF
        );


        // Initial servo positions
        leftFootServo.setPosition(leftFootPositions[1]);
        rightFootServo.setPosition(rightFootPositions[1]);

        wedgeServo.setPosition(wedgePositions[1]);
    }


    @Override
    public void start() {

        // Start flywheel velocity control
        flywheelMotor.setVelocity(targetVelocity);

        // Start autonomous routine
        schedule(autonomousRoutine());
    }


    @Override
    public void loop() {

        follower.update();
        Scheduler.execute();


        // Flywheel telemetry
        double currentVelocity = flywheelMotor.getVelocity();
        double velocityError = targetVelocity - currentVelocity;


        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));

        telemetry.addData("Follower Mode", follower.mode());


        telemetry.addData("Flywheel Target Velocity", targetVelocity);
        telemetry.addData("Flywheel Current Velocity", currentVelocity);
        telemetry.addData("Flywheel Velocity Error", velocityError);

        telemetry.addData(
                "Flywheel On Target",
                Math.abs(velocityError) < 20
        );

        telemetry.addData("Flywheel kP", velocitykP);
        telemetry.addData("Flywheel kI", velocitykI);
        telemetry.addData("Flywheel kD", velocitykD);
        telemetry.addData("Flywheel kF", velocitykF);

        telemetry.addData("Flywheel Power", flywheelMotor.getPower());

        telemetry.update();
    }
}