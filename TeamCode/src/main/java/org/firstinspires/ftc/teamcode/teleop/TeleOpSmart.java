package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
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

import java.util.List;

@Configurable
@TeleOp(name = "TeleOp-Smart")
public class TeleOpSmart extends OpMode {

    private enum DriveState { NORMAL, SLOW;}
    private enum DriveMode { FIELD, ROBOT;}
        private DriveState driveState = DriveState.NORMAL;
        private DriveMode driveMode = DriveMode.FIELD;

    private enum FlywheelState { STATIC, RUNNING, DRIVING;}
    private enum ShootState { IDLE, SPINUP, FEEDING, FEED_FALLBACK;}
        private FlywheelState flywheelState = FlywheelState.DRIVING;
        private ShootState shootState = ShootState.IDLE;

    private enum Stage1IntakeState { STATIC, INTAKE, REVERSE, FEED;}
    private enum Stage2IntakeState { STATIC, TRANSFER, REVERSE;}
        private Stage1IntakeState stage1IntakeState = Stage1IntakeState.STATIC;
        private Stage2IntakeState stage2IntakeState = Stage2IntakeState.STATIC;

    private enum FeetState { RETRACTED, EXTENDED;}
    private enum WedgeState { RETRACTED, EXTENDED;}
        private FeetState feetState = FeetState.RETRACTED;
        private WedgeState wedgeState = WedgeState.RETRACTED;

    public static double[] driveMultipliers = { 1.0, 0.4 };                  // { Normal, Slow }
    public static double driveSlewPerSec = 8.0;                              // accel limit, 0 disables
    public static double stickDeadband = 0.05;
    public static double driverForwardDeg = 180;

    public static boolean headingHoldDefault = true;
    public static double headingKp = 1.5;
    public static double headingKi = 0.0;
    public static double headingKd = 0.12;
    public static double headingIntegralLimit = 0.1;
    public static double headingHoldLimit = 0.4;
    public static double headingSettleSec = 0.25;                            // wait after rotating before holding

    public static double targetVelocity = 1140;
    public static double kS = 0.0;
    public static double kV = 0.000357;                                      // about 1 / (6000 rpm * 28 / 60)
    public static double nominalVoltage = 12.0;                              // voltage kS and kV were tuned at
    public static double[] spinUpGains = { 0.0008, 0.0020, 0.0 };            // { kP, kI, kD } empty flywheel
    public static double[] feedGains = { 0.0015, 0.0030, 0.0 };              // { kP, kI, kD } while feeding
    public static double flywheelIntegralLimit = 0.15;
    public static double flywheelSlewPerSec = 4.0;                           // power rise limit, 0 disables
    public static double velocityFilterAlpha = 0.35;

    public static double readyEnterFrac = 0.03;                              // tight band to become ready
    public static double readyExitFrac = 0.08;                               // wide band to lose ready
    public static double readyRiseSec = 0.04;
    public static double readyFallSec = 0.0;
    public static double spinUpTimeoutSec = 2.5;                             // then feed anyway

    public static double[] stage1IntakePower = { 0.0, 1.0, -1.0, 1.0 };      // { Static, Intake, Reverse, Feed }
    public static double[] stage2IntakePower = { 0.0, 1.0, -1.0 };           // { Static, Transfer, Reverse }

    public static double[] rightFootPositions = { 0.16, 0.0 };               // { Extended, Retracted }
    public static double[] leftFootPositions = { 0.16, 0.0 };                // { Extended, Retracted }
    public static double[] wedgePositions = { 0.0, 0.6 };                    // { Extended, Retracted }
    public static double wedgeMaxVel = 3.0;                                  // servo units per second
    public static double wedgeMaxAccel = 12.0;                               // servo units per second squared

    public static double powerEpsilon = 0.005;
    public static double positionEpsilon = 0.002;

    public static double poseMaxAgeSec = 120.0;
    public static double voltageRefreshSec = 0.25;

    private List<LynxModule> hubs;

    private DcMotorEx flywheelMotor;                                         // raw handle for velocity reads
    private CachedMotor leftFront, rightFront, leftBack, rightBack;
    private CachedMotor flywheel, stage1Intake, stage2Intake;
    private CachedServo rightFootServo, leftFootServo, wedgeServo;

    private IMU imu;
    private VoltageSensor batterySensor;
    private TelemetryManager panelsTelemetry;

    private final Pid flywheelPid = new Pid();
    private final Pid headingPid = new Pid();

    private final LowPass velocityFilter = new LowPass();
    private final LowPass loopHzFilter = new LowPass();
    private final Debouncer readyDebouncer = new Debouncer();

    private final SlewLimiter axialSlew = new SlewLimiter();
    private final SlewLimiter lateralSlew = new SlewLimiter();
    private final SlewLimiter flywheelSlew = new SlewLimiter();

    private ProfiledPosition wedgeProfile;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopHz = 0;
    private double maxLoopMs = 0;

    private double batteryVoltage = 12.0;
    private double lastVoltageReadTime = -1000;

    private double flywheelVelocity = 0;
    private double flywheelPower = 0;
    private boolean flywheelReadyRaw = false;
    private boolean flywheelReady = false;

    private double shootStateStart = 0;

    private double headingOffsetRad;
    private double headingTarget = 0;
    private double lastYawInputTime = -1000;
    private boolean headingHoldEnabled;
    private boolean poseHandoffUsed = false;

    @Override
    public void init() {

        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        DcMotorEx lf = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx rf = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx lb = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotorEx rb = hardwareMap.get(DcMotorEx.class, "rightBack");

        flywheelMotor = hardwareMap.get(DcMotorEx.class, "flywheel");
        DcMotorEx s1 = hardwareMap.get(DcMotorEx.class, "stage1Intake");
        DcMotorEx s2 = hardwareMap.get(DcMotorEx.class, "stage2Intake");

        rightFootServo = new CachedServo(hardwareMap.get(Servo.class, "rightFoot"));
        leftFootServo = new CachedServo(hardwareMap.get(Servo.class, "leftFoot"));
        wedgeServo = new CachedServo(hardwareMap.get(Servo.class, "wedge"));

        batterySensor = hardwareMap.voltageSensor.iterator().next();
        batteryVoltage = batterySensor.getVoltage();

        rf.setDirection(DcMotor.Direction.REVERSE);
        rb.setDirection(DcMotor.Direction.REVERSE);
        s1.setDirection(DcMotor.Direction.REVERSE);
        flywheelMotor.setDirection(DcMotor.Direction.REVERSE);

        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rb.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flywheelMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheelMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        s2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront = new CachedMotor(lf);
        rightFront = new CachedMotor(rf);
        leftBack = new CachedMotor(lb);
        rightBack = new CachedMotor(rb);
        flywheel = new CachedMotor(flywheelMotor);
        stage1Intake = new CachedMotor(s1);
        stage2Intake = new CachedMotor(s2);

        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));
        imu.resetYaw();

        if (PoseStorage.isFresh(poseMaxAgeSec)) { headingOffsetRad = PoseStorage.headingRad; poseHandoffUsed = true; }
        else { headingOffsetRad = Math.toRadians(driverForwardDeg); }

        headingHoldEnabled = headingHoldDefault;

        wedgeProfile = new ProfiledPosition(wedgePositions[1]);
        wedgeServo.setPosition(wedgePositions[1]);
    }

    @Override
    public void start() { loopTimer.reset(); }

    @Override
    public void loop() {

        for (LynxModule hub : hubs) hub.clearBulkCache();

        double now = getRuntime();
        double dt = clamp(loopTimer.seconds(), 0.001, 0.1);
        loopTimer.reset();

        updateLoopStats(dt);
        updateBattery(now);

        updateSensors(now);
        handleInputs();
        updateShooting(now);
        updateActuators(now, dt);
        updateTelemetry();
    }

    private void updateLoopStats(double dt) {
        loopHz = loopHzFilter.update(1.0 / dt, 0.1);
        maxLoopMs = Math.max(maxLoopMs, dt * 1000.0);
    }

    private void updateBattery(double now) {
        if (now - lastVoltageReadTime > voltageRefreshSec) {
            batteryVoltage = batterySensor.getVoltage();
            lastVoltageReadTime = now;
        }
    }

    private double getFlywheelTarget() { return flywheelState == FlywheelState.STATIC ? 0.0 : targetVelocity; }

    private void updateSensors(double now) {
        flywheelVelocity = velocityFilter.update(flywheelMotor.getVelocity(), velocityFilterAlpha);

        double target = getFlywheelTarget();
        double errorFrac = target > 0 ? Math.abs(target - flywheelVelocity) / target : 1.0;
        double tolerance = flywheelReadyRaw ? readyExitFrac : readyEnterFrac;
        flywheelReadyRaw = target > 0 && errorFrac <= tolerance;

        flywheelReady = readyDebouncer.update(flywheelReadyRaw, now, readyRiseSec, readyFallSec);
    }

    private void handleInputs() {
        boolean shootHeld = gamepad1.a;

        if (gamepad1.dpadDownWasPressed()) driveState = (driveState == DriveState.SLOW) ? DriveState.NORMAL : DriveState.SLOW;
        if (gamepad1.dpadLeftWasPressed()) driveMode = (driveMode == DriveMode.FIELD) ? DriveMode.ROBOT : DriveMode.FIELD;
        if (gamepad1.dpadRightWasPressed()) headingHoldEnabled = !headingHoldEnabled;

        if (gamepad1.dpadUpWasPressed() && !shootHeld) { wedgeState = (wedgeState == WedgeState.EXTENDED) ? WedgeState.RETRACTED : WedgeState.EXTENDED; }

        boolean resetHeading = gamepad1.optionsWasPressed();
        resetHeading |= gamepad1.shareWasPressed();

        if (resetHeading) {
            imu.resetYaw();
            headingOffsetRad = Math.toRadians(driverForwardDeg);
            headingTarget = 0;
            headingPid.reset();
        }

        stage1IntakeState = Stage1IntakeState.STATIC;
        stage2IntakeState = Stage2IntakeState.STATIC;

        if (gamepad1.right_trigger > 0.1 || wedgeState == WedgeState.EXTENDED) { stage1IntakeState = Stage1IntakeState.INTAKE;
        } else if (gamepad1.left_trigger > 0.1) { stage1IntakeState = Stage1IntakeState.REVERSE; stage2IntakeState = Stage2IntakeState.REVERSE; }
    }

    private void enterShootState(ShootState newState, double now) {
        shootState = newState;
        shootStateStart = now;
    }

    private void updateShooting(double now) {
        if (!gamepad1.a) {
            shootState = ShootState.IDLE;
            flywheelState = FlywheelState.DRIVING;
            feetState = FeetState.RETRACTED;
            return;
        }

        flywheelState = FlywheelState.RUNNING;
        feetState = FeetState.EXTENDED;
        wedgeState = WedgeState.RETRACTED;

        if (shootState == ShootState.IDLE) enterShootState(ShootState.SPINUP, now);

        switch (shootState) {
            case SPINUP:
                if (flywheelReady) { enterShootState(ShootState.FEEDING, now); }
                else if (now - shootStateStart > spinUpTimeoutSec) { enterShootState(ShootState.FEED_FALLBACK, now); }
                break;
            case FEEDING:
                if (!flywheelReady) enterShootState(ShootState.SPINUP, now);
                break;
            case FEED_FALLBACK:
            default:
                break;
        }

        if (shootState == ShootState.FEEDING || shootState == ShootState.FEED_FALLBACK) {
            stage1IntakeState = Stage1IntakeState.FEED;
            stage2IntakeState = Stage2IntakeState.TRANSFER;
        }
    }

    private void updateActuators(double now, double dt) {
        updateDrive(now, dt);
        updateFlywheel(dt);
        updateIntake();
        updateServos(dt);
    }

    private void updateDrive(double now, double dt) {

        double stickAxial = deadband(-gamepad1.left_stick_y);
        double stickLateral = deadband(gamepad1.left_stick_x);
        double stickYaw = deadband(gamepad1.right_stick_x);

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double fieldHeading = AngleUnit.normalizeRadians(botHeading + headingOffsetRad);
        double driveHeading = fieldHeading - Math.toRadians(driverForwardDeg);

        double axial = stickAxial;
        double lateral = stickLateral;

        if (driveMode == DriveMode.FIELD) {
            lateral = stickLateral * Math.cos(-driveHeading) - stickAxial * Math.sin(-driveHeading);
            axial = stickLateral * Math.sin(-driveHeading) + stickAxial * Math.cos(-driveHeading);
        }

        boolean rotating = stickYaw != 0;
        boolean translating = Math.abs(stickAxial) + Math.abs(stickLateral) > 0.05;
        if (rotating) lastYawInputTime = now;
        boolean settling = now - lastYawInputTime < headingSettleSec;

        double yaw = stickYaw;

        if (rotating || settling || !headingHoldEnabled || !translating) {
            headingTarget = botHeading;
            headingPid.reset();
        } else {
            headingPid.setGains(headingKp, headingKi, headingKd);
            double error = AngleUnit.normalizeRadians(headingTarget - botHeading);
            yaw = -headingPid.update(error, dt, 0.0, -headingHoldLimit, headingHoldLimit, headingIntegralLimit);
        }

        axial = axialSlew.update(axial, driveSlewPerSec, dt);
        lateral = lateralSlew.update(lateral, driveSlewPerSec, dt);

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

        double driveScale = driveMultipliers[driveState == DriveState.SLOW ? 1 : 0];

        leftFront.setPower(leftFrontPower * driveScale);
        rightFront.setPower(rightFrontPower * driveScale);
        leftBack.setPower(leftBackPower * driveScale);
        rightBack.setPower(rightBackPower * driveScale);
    }

    private void updateFlywheel(double dt) {

        double target = getFlywheelTarget();

        if (target <= 0) {
            flywheelPid.reset();
            flywheelPower = flywheelSlew.update(0.0, flywheelSlewPerSec, dt);
            flywheel.setPower(flywheelPower);
            return;
        }

        boolean loaded = shootState == ShootState.FEEDING || shootState == ShootState.FEED_FALLBACK;
        double[] gains = loaded ? feedGains : spinUpGains;
        flywheelPid.setGains(gains[0], gains[1], gains[2]);

        double voltageScale = nominalVoltage / Math.max(batteryVoltage, 1.0);
        double feedforward = (kS + kV * target) * voltageScale;
        double command = flywheelPid.update(target - flywheelVelocity, dt, feedforward, 0.0, 1.0, flywheelIntegralLimit);

        flywheelPower = flywheelSlew.update(command, flywheelSlewPerSec, dt);
        flywheel.setPower(flywheelPower);
    }

    private void updateIntake() {
        switch (stage1IntakeState) {
            case STATIC:    stage1Intake.setPower(stage1IntakePower[0]); break;
            case INTAKE:    stage1Intake.setPower(stage1IntakePower[1]); break;
            case REVERSE:   stage1Intake.setPower(stage1IntakePower[2]); break;
            case FEED:      stage1Intake.setPower(stage1IntakePower[3]); break;
        }

        switch (stage2IntakeState) {
            case STATIC:    stage2Intake.setPower(stage2IntakePower[0]); break;
            case TRANSFER:  stage2Intake.setPower(stage2IntakePower[1]); break;
            case REVERSE:   stage2Intake.setPower(stage2IntakePower[2]); break;
        }
    }

    private void updateServos(double dt) {
        switch (feetState) {
            case EXTENDED:
                rightFootServo.setPosition(rightFootPositions[0]);
                leftFootServo.setPosition(leftFootPositions[0]);
                break;
            case RETRACTED:
                rightFootServo.setPosition(rightFootPositions[1]);
                leftFootServo.setPosition(leftFootPositions[1]);
                break;
        }

        double wedgeGoal = (wedgeState == WedgeState.EXTENDED) ? wedgePositions[0] : wedgePositions[1];
        wedgeServo.setPosition(wedgeProfile.update(wedgeGoal, wedgeMaxVel, wedgeMaxAccel, dt));
    }

    private void updateTelemetry() {

        double target = getFlywheelTarget();
        double error = target - flywheelVelocity;

        telemetry.addData("driveState", driveState);
        telemetry.addData("driveMode", driveMode);
        telemetry.addData("headingHold", headingHoldEnabled);
        telemetry.addData("poseHandoff", poseHandoffUsed);
        telemetry.addData("shootState", shootState);
        telemetry.addData("wedgeState", wedgeState);

        telemetry.addData("flywheelTarget", target);
        telemetry.addData("flywheelVelocity", flywheelVelocity);
        telemetry.addData("flywheelError", error);
        telemetry.addData("flywheelReady", flywheelReady);
        telemetry.addData("flywheelPower", flywheelPower);

        telemetry.addData("batteryVoltage", batteryVoltage);
        telemetry.addData("loopHz", loopHz);
        telemetry.addData("maxLoopMs", maxLoopMs);

        if (shootState == ShootState.FEED_FALLBACK) telemetry.addLine("WARNING: flywheel never reached speed, feeding anyway");

        panelsTelemetry.debug("flywheelTarget", target);
        panelsTelemetry.debug("flywheelVelocity", flywheelVelocity);
        panelsTelemetry.debug("flywheelError", error);
        panelsTelemetry.debug("flywheelPower", flywheelPower);
        panelsTelemetry.debug("flywheelReady", flywheelReady ? 1 : 0);
        panelsTelemetry.debug("batteryVoltage", batteryVoltage);
        panelsTelemetry.debug("loopHz", loopHz);

        panelsTelemetry.update(telemetry);
    }

    public static class PoseStorage {

        public static double x = 0;
        public static double y = 0;
        public static double headingRad = 0;

        private static long savedAtMs = 0;

        public static void save(double x, double y, double headingRad) {
            PoseStorage.x = x;
            PoseStorage.y = y;
            PoseStorage.headingRad = headingRad;
            savedAtMs = System.currentTimeMillis();
        }

        public static boolean isFresh(double maxAgeSec) {
            return savedAtMs > 0 && (System.currentTimeMillis() - savedAtMs) <= maxAgeSec * 1000.0;
        }

        public static void clear() {
            savedAtMs = 0;
        }
    }

    private static double clamp(double value, double min, double max) { return Math.max(min, Math.min(max, value)); }

    private double deadband(double value) { return Math.abs(value) < stickDeadband ? 0.0 : value; }

    private static class CachedMotor {
        private final DcMotorEx motor;
        private double lastPower = Double.NaN;

        CachedMotor(DcMotorEx motor) { this.motor = motor; }

        void setPower(double power) {
            boolean stopped = power == 0.0 && lastPower != 0.0;

            if (Double.isNaN(lastPower) || stopped || Math.abs(power - lastPower) > powerEpsilon) { motor.setPower(power); lastPower = power; }
        }
    }

    private static class CachedServo {
        private final Servo servo;
        private double lastPosition = Double.NaN;

        CachedServo(Servo servo) { this.servo = servo; }

        void setPosition(double position) {
            if (Double.isNaN(lastPosition) || Math.abs(position - lastPosition) > positionEpsilon) {
                servo.setPosition(position);
                lastPosition = position;
            }
        }
    }

    private static class ProfiledPosition {
        private double position;
        private double velocity = 0;

        ProfiledPosition(double start) { position = start; }

        double update(double target, double maxVel, double maxAccel, double dt) {
            double error = target - position;
            double desiredVel = Math.signum(error) * Math.min(maxVel, Math.sqrt(2.0 * maxAccel * Math.abs(error)));
            velocity += clamp(desiredVel - velocity, -maxAccel * dt, maxAccel * dt);

            double next = position + velocity * dt;

            if ((target - position) * (target - next) <= 0) { position = target; velocity = 0; }
            else { position = next; }
            return position;
        }
    }

    public static class Pid {

        private double kP, kI, kD;
        private double integral = 0;
        private double lastError = 0;
        private boolean first = true;

        public void setGains(double kP, double kI, double kD) {
            this.kP = kP;
            this.kI = kI;
            this.kD = kD;
        }

        public void reset() {
            integral = 0;
            lastError = 0;
            first = true;
        }

        public double update(double error, double dt, double feedforward, double minOut, double maxOut, double integralLimit) {
            double derivative = first ? 0.0 : (error - lastError) / dt;
            first = false;
            lastError = error;

            double unclamped = feedforward + kP * error + kI * integral + kD * derivative;
            boolean pushingIntoLimit = (unclamped > maxOut && error > 0) || (unclamped < minOut && error < 0);

            if (!pushingIntoLimit) integral += error * dt;
            if (kI > 0) integral = clamp(integral, -integralLimit / kI, integralLimit / kI);

            double output = feedforward + kP * error + kI * integral + kD * derivative;
            return clamp(output, minOut, maxOut);
        }
    }

    public static class LowPass {

        private double value = 0;
        private boolean initialized = false;

        public double update(double input, double alpha) {
            if (!initialized) {
                value = input;
                initialized = true;
            } else {
                value += alpha * (input - value);
            }
            return value;
        }
    }

    public static class Debouncer {
        private boolean output = false;
        private double changeStart = -1;

        public boolean update(boolean input, double now, double riseSec, double fallSec) {
            if (input == output) {
                changeStart = -1;
                return output;
            }

            if (changeStart < 0) changeStart = now;
            double required = input ? riseSec : fallSec;

            if (now - changeStart >= required) { output = input; changeStart = -1; }
            return output;
        }
    }

    public static class SlewLimiter {
        private double value = 0;

        public double update(double target, double riseRatePerSec, double dt) {
            if (riseRatePerSec <= 0) { value = target; return value; }

            boolean decelerating = Math.abs(target) < Math.abs(value) && target * value >= 0;

            if (decelerating) { value = target; }
            else {
                double maxDelta = riseRatePerSec * dt;
                value += clamp(target - value, -maxDelta, maxDelta);
            }

            return value;
        }
    }
}