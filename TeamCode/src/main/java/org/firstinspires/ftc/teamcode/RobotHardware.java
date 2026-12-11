package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

public class RobotHardware {

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotorEx shooterMotor;
    private DcMotor intakeMotor;

    private Servo wallServo;
    private Servo swayServo;
    private Servo flowerRampServo;

    public GoBildaPinpointDriver odo;
    public Limelight3A limelight;

    public static final double MAX_SHOOTER_VELOCITY = 2450.0;
    public static final double STRAFE_CORRECTION = 1.1;

    public static final double WALL_FLAT = 0.5;
    public static final double WALL_UP   = 0.4;

    // Flower Ramp Servo Positions
    public static final double RAMP_RETRACTED = 1.0;
    public static final double RAMP_OUT       = 0.0;

    // ==========================================================
    // LIMELIGHT 3A APRILTAG GROUPS (BIOBUZZ BINS)
    // ==========================================================
    public static final int[] RED_LEFT_BUMPER_TAG_IDS   = {34, 35, 36, 37};
    public static final int[] RED_RIGHT_BUMPER_TAG_IDS  = {30, 31, 32, 33};

    public static final int[] BLUE_LEFT_BUMPER_TAG_IDS  = {42, 43, 44, 45};
    public static final int[] BLUE_RIGHT_BUMPER_TAG_IDS = {38, 39, 40, 41};

    // Kept for backwards compatibility with existing Autonomous files
    public static final int RED_BUCKET_TAG_ID  = 35;
    public static final int BLUE_BUCKET_TAG_ID = 43;

    // Adjust if the camera is offset left/right from the shooter centerline
    public static final double CAMERA_TX_OFFSET_DEG = 0.0;
    public static final double AIM_TOLERANCE_DEG    = 1.5;
    public static final double KP_AIM               = 0.018;
    public static final double MIN_AIM_POWER        = 0.08;
    public static final double MAX_AIM_POWER        = 0.45;

    private double wallPosition = WALL_FLAT;
    private double rampPosition = RAMP_RETRACTED;

    public void init(HardwareMap hardwareMap) {

        frontLeft  = hardwareMap.get(DcMotor.class, "front_left");
        frontRight = hardwareMap.get(DcMotor.class, "front_right");
        backLeft   = hardwareMap.get(DcMotor.class, "back_left");
        backRight  = hardwareMap.get(DcMotor.class, "back_right");

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter_motor");
        intakeMotor  = hardwareMap.get(DcMotor.class, "intake_motor");

        wallServo       = hardwareMap.get(Servo.class, "wall_servo");
        swayServo       = hardwareMap.get(Servo.class, "sway_servo");
        flowerRampServo = hardwareMap.get(Servo.class, "flower_ramp");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        frontLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        frontLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ==========================================================
        // SHOOTER PIDF TUNING
        // ==========================================================
        PIDFCoefficients shooterPIDF = new PIDFCoefficients(100.0, 0.0, 0.0, 13.0);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, shooterPIDF);

        wallPosition = WALL_FLAT;
        wallServo.setPosition(wallPosition);
        swayServo.setPosition(0.5);

        rampRetracted();

        // ==========================================================
        // PINPOINT ODOMETRY
        // ==========================================================
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(210, -20, DistanceUnit.MM);
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odo.resetPosAndIMU();

        // ==========================================================
        // LIMELIGHT 3A CAMERA
        // ==========================================================
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0); // Pipeline 0 = AprilTag pipeline
        limelight.start();
    }

    public void driveMecanum(double y, double x, double rx, double speedMultiplier) {
        double correctedX = x * STRAFE_CORRECTION;
        double denominator = Math.max(Math.abs(y) + Math.abs(correctedX) + Math.abs(rx), 1.0);

        frontLeft.setPower(((y + correctedX + rx) / denominator) * speedMultiplier);
        backLeft.setPower(((y - correctedX + rx) / denominator) * speedMultiplier);
        frontRight.setPower(((y - correctedX - rx) / denominator) * speedMultiplier);
        backRight.setPower(((y + correctedX - rx) / denominator) * speedMultiplier);
    }

    public void setShooterVelocity(double ticksPerSecond) {
        shooterMotor.setVelocity(ticksPerSecond);
    }

    public double getShooterVelocity() {
        return shooterMotor.getVelocity();
    }

    public void setIntakePower(double power) {
        intakeMotor.setPower(clamp(power, -1.0, 1.0));
    }

    public void wallUp() {
        wallPosition = WALL_UP;
        wallServo.setPosition(wallPosition);
    }

    public void wallFlat() {
        wallPosition = WALL_FLAT;
        wallServo.setPosition(wallPosition);
    }

    public void setSwayPosition(double position) {
        swayServo.setPosition(position);
    }

    public void rampOut() {
        rampPosition = RAMP_OUT;
        flowerRampServo.setPosition(rampPosition);
    }

    public void rampRetracted() {
        rampPosition = RAMP_RETRACTED;
        flowerRampServo.setPosition(rampPosition);
    }

    public double getWallPosition() { return wallPosition; }
    public double getRampPosition() { return rampPosition; }

    public int getFrontLeftPosition()  { return frontLeft.getCurrentPosition(); }
    public int getFrontRightPosition() { return frontRight.getCurrentPosition(); }
    public int getBackLeftPosition()   { return backLeft.getCurrentPosition(); }
    public int getBackRightPosition()  { return backRight.getCurrentPosition(); }
    public int getIntakePosition()     { return intakeMotor.getCurrentPosition(); }

    // ==========================================================
    // LIMELIGHT AUTO-AIM METHODS
    // ==========================================================
    public static class TagTarget {
        public final boolean found;
        public final int tagId;
        public final int matchedCount;
        public final double tx;
        public final double ty;
        public final double ta;

        public TagTarget(boolean found, int tagId, int matchedCount, double tx, double ty, double ta) {
            this.found = found;
            this.tagId = tagId;
            this.matchedCount = matchedCount;
            this.tx = tx;
            this.ty = ty;
            this.ta = ta;
        }
    }

    /**
     * Finds all visible AprilTags matching targetTagIds and returns a TagTarget
     * whose tx is the exact horizontal midpoint between the leftmost and rightmost visible tags.
     */
    public TagTarget getGroupCenterTag(int[] targetTagIds) {
        if (limelight == null) {
            return new TagTarget(false, -1, 0, 0, 0, 0);
        }

        LLResult result = limelight.getLatestResult();
        int count = 0;
        int firstId = -1;
        double minTx = Double.POSITIVE_INFINITY;
        double maxTx = Double.NEGATIVE_INFINITY;
        double sumTy = 0.0;
        double totalArea = 0.0;

        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int id = fiducial.getFiducialId();
                if (matchesAnyId(id, targetTagIds)) {
                    if (count == 0) {
                        firstId = id;
                    }
                    double tx = fiducial.getTargetXDegrees();
                    if (tx < minTx) minTx = tx;
                    if (tx > maxTx) maxTx = tx;
                    sumTy += fiducial.getTargetYDegrees();
                    totalArea += fiducial.getTargetArea();
                    count++;
                }
            }
        }

        if (count > 0) {
            double centerTx = (minTx + maxTx) / 2.0;
            return new TagTarget(true, firstId, count, centerTx, sumTy / count, totalArea);
        }
        return new TagTarget(false, -1, 0, 0, 0, 0);
    }

    // Single-tag helper kept for existing Autonomous OpModes
    public TagTarget getBucketTag(int targetTagId) {
        return getGroupCenterTag(new int[]{targetTagId});
    }

    private boolean matchesAnyId(int id, int[] validIds) {
        for (int validId : validIds) {
            if (id == validId) {
                return true;
            }
        }
        return false;
    }

    public double getAutoAimTurnPower(TagTarget target) {
        if (!target.found) {
            return 0.0;
        }

        double error = target.tx - CAMERA_TX_OFFSET_DEG;
        if (Math.abs(error) <= AIM_TOLERANCE_DEG) {
            return 0.0;
        }

        double turn = error * KP_AIM;
        if (turn > 0) {
            turn = Math.max(MIN_AIM_POWER, Math.min(MAX_AIM_POWER, turn));
        } else {
            turn = Math.min(-MIN_AIM_POWER, Math.max(-MAX_AIM_POWER, turn));
        }
        return turn;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}