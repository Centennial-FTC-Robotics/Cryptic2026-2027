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
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
@Autonomous(name = "Blue-Right-Autonomous")
public class BlueRightAuto extends OpMode {

    private DcMotorEx stage1IntakeMotor, stage2IntakeMotor, flywheelMotor;
    private Servo leftFootServo, rightFootServo, wedgeServo;

    public static double targetPower = 0.47;
    public static double firstShotDelaySeconds = 5;
    public static double shootingDuration = 3;

    public static double velocitykP = 5;
    public static double velocitykI = 0.2;
    public static double velocitykD = 2;
    public static double velocitykF = 1 / 2800;

    public static double[] footPositions = { 0.12, 0.0 }; // { Extended, Retracted }

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPose = poseFactory.of(83, 128, 270);

    private final Pose shot1Pose = poseFactory.of(84, 122, 270);
    private final Pose shot2Pose = poseFactory.of(84, 12, 90);

    private final Pose intake01Pose = poseFactory.of(120, 129, 0);
    private final Pose intake02Pose = poseFactory.of(124, 129, 0);
    private final Pose intake03Pose = poseFactory.of(128, 129, 0);
    private final Pose intake04Pose = poseFactory.of(133, 129, 0);
    private final Pose intake2Pose = poseFactory.of(95, 16, 270);
    private final Pose intake2MidPose = poseFactory.of(95, 24, 270);

    private final Pose drive1Pose = poseFactory.of(82, 120, 90);
    private final Pose drive2Pose = poseFactory.of(82, 16, 90);

    private final Pose park = poseFactory.of(128, 42, 180);

    private Path score1()   { return line(startPose, shot1Pose).linear(startPose, shot1Pose); }
    private Path intake0()  { return line(shot1Pose, intake01Pose).linear(shot1Pose, intake01Pose); }
    private Path intake01() { return line(intake01Pose, intake02Pose).constant(intake01Pose); }
    private Path intake02() { return line(intake02Pose, intake03Pose).constant(intake01Pose); }
    private Path intake03() { return line(intake03Pose, intake04Pose).constant(intake01Pose); }

    private Path drive1()   { return line(intake04Pose, drive1Pose).constant(shot2Pose); }
    private Path drive2()   { return line(drive1Pose, drive2Pose).constant(shot2Pose); }

    private Path score3()   { return line(drive2Pose, shot2Pose).constant(shot2Pose); }
    private Path intake2()  { return curve(shot2Pose, intake2MidPose, intake2Pose).constant(intake2Pose); }
    private Path intake3()  { return line(intake2Pose, intake2MidPose).constant(intake2Pose); }

    private Path score4()   { return line(intake2MidPose, shot2Pose).linear(intake2MidPose, shot2Pose); }

    private Path park()     { return line(shot2Pose, park).linear(shot2Pose, park); }


    private Command runIntake() {
        return Command.build()
                .setStart(() -> { stage1IntakeMotor.setPower(1); })
                .setEnd(endCondition -> { stage1IntakeMotor.setPower(0); });
    }

    private Command shootSequence(double delaySeconds) {
        final ElapsedTime timer = new ElapsedTime();

        return Command.build()
                .setStart(timer::reset)
                .setExecute(() -> {
                    if (timer.seconds() >= delaySeconds) {
                        leftFootServo.setPosition(footPositions[0]);
                        rightFootServo.setPosition(footPositions[0]);
                        stage1IntakeMotor.setPower(1);
                        stage2IntakeMotor.setPower(1);
                    }
                })
                .setDone(() -> timer.seconds() >= delaySeconds + shootingDuration)
                .setEnd(endCondition -> {
                    stage1IntakeMotor.setPower(0);
                    stage2IntakeMotor.setPower(0);

                    leftFootServo.setPosition(footPositions[1]);
                    rightFootServo.setPosition(footPositions[1]);
                });
    }

    private Command autonomousRoutine() {
        return sequential(
                follow(follower, score1()),
                shootSequence(firstShotDelaySeconds),

                follow(follower, intake0()),
                race(follow(follower, intake01()), runIntake()),
                race(runIntake(), waitMs(100)),
                race(follow(follower, intake02()), runIntake()),
                race(runIntake(), waitMs(100)),
                race(follow(follower, intake03()), runIntake()),
                race(runIntake(), waitMs(100)),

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

        stage1IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage1Intake");
        stage2IntakeMotor = hardwareMap.get(DcMotorEx.class, "stage2Intake");
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");

        leftFootServo = hardwareMap.get(Servo.class, "leftFoot");
        rightFootServo = hardwareMap.get(Servo.class, "rightFoot");
        wedgeServo = hardwareMap.get(Servo.class, "wedge");

        stage1IntakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelMotor.setVelocityPIDFCoefficients(velocitykP, velocitykI, velocitykD, velocitykF);
    }

    @Override
    public void start() { flywheelMotor.setPower(targetPower); schedule(autonomousRoutine()); }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Flywheel Current Power", flywheelMotor.getPower());
        telemetry.addData("Flywheel Current Velocity", flywheelMotor.getVelocity());
        telemetry.update();
    }
}
