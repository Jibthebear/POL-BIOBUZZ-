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
    // LIMELIGHT 3A APRILTAG GROUPS (ORDERED LEFT TO RIGHT)
    // ==========================================================
    public static final int[] RED_LEFT_BUMPER_TAG_IDS   = {34, 35, 36, 37};
    public static final int[] RED_RIGHT_BUMPER_TAG_IDS  = {30, 31, 32, 33};

    public static final int[] BLUE_LEFT_BUMPER_TAG_IDS  = {42, 43, 44, 45};
    public static final int[] BLUE_RIGHT_BUMPER_TAG_IDS = {38, 39, 40, 41};

    // Physical center-to-center offsets (inches) from the exact middle of the 4-tag hive:
    // Left pair = 4" apart (-7", -3"), center gap = 6" (-3" to +3"), right pair = 4" apart (+3", +7")
    public static final double[] HIVE_TAG_OFFSETS_INCHES = {-7.0, -3.0, 3.0, 7.0};

    // Kept for backwards compatibility with existing Autonomous files
    public static final int RED_BUCKET_TAG_ID  = 35;
    public static final int BLUE_BUCKET_TAG_ID = 43;

    // ==========================================================
    // SHOOTER-TO-CAMERA PARALLAX OFFSET
    // ==========================================================
    // Limelight is 3.0 inches to the LEFT of the shooter centerline
    public static final double CAMERA_LEFT_OF_SHOOTER_INCHES = 3.0;
    // Optional fine-tune trim (degrees) if the camera bracket is slightly angled
    public static final double CAMERA_MOUNT_TRIM_DEG         = 0.0;

    public static final double AIM_TOLERANCE_DEG = 1.5;
    public static final double KP_AIM            = 0.018;
    public static final double MIN_AIM_POWER     = 0.08;
    public static final double MAX_AIM_POWER     = 0.45;

    // Used when only 1 edge tag is visible; auto-calibrates whenever 2+ tags are seen
    private double learnedDegPerInchPerSqrtArea = 2.2;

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
        limelight.setPollRateHz(50);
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
        public final double distanceInches;

        public TagTarget(boolean found, int tagId, int matchedCount, double tx, double ty, double ta, double distanceInches) {
            this.found = found;
            this.tagId = tagId;
            this.matchedCount = matchedCount;
            this.tx = tx;
            this.ty = ty;
            this.ta = ta;
            this.distanceInches = distanceInches;
        }
    }

    /**
     * Uses the left-to-right tag order and physical spacing (-7", -3", +3", +7")
     * to calculate the exact center of the hive and estimate distance in inches.
     */
    public TagTarget getGroupCenterTag(int[] orderedTagIds) {
        if (limelight == null || orderedTagIds == null || orderedTagIds.length == 0) {
            return new TagTarget(false, -1, 0, 0, 0, 0, 60.0);
        }

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            return new TagTarget(false, -1, 0, 0, 0, 0, 60.0);
        }

        int n = orderedTagIds.length;
        boolean[] seen = new boolean[n];
        double[] txByIdx = new double[n];
        double[] tyByIdx = new double[n];
        double[] taByIdx = new double[n];

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        for (LLResultTypes.FiducialResult fiducial : fiducials) {
            int id = fiducial.getFiducialId();
            int idx = indexOfId(id, orderedTagIds);
            if (idx >= 0) {
                double area = fiducial.getTargetArea();
                if (!seen[idx] || area > taByIdx[idx]) {
                    seen[idx] = true;
                    txByIdx[idx] = fiducial.getTargetXDegrees();
                    tyByIdx[idx] = fiducial.getTargetYDegrees();
                    taByIdx[idx] = area;
                }
            }
        }

        int count = 0;
        int firstId = -1;
        int minIdx = n;
        int maxIdx = -1;
        double sumTy = 0.0;
        double totalArea = 0.0;

        for (int i = 0; i < n; i++) {
            if (seen[i]) {
                if (count == 0) {
                    firstId = orderedTagIds[i];
                }
                if (i < minIdx) minIdx = i;
                if (i > maxIdx) maxIdx = i;
                sumTy += tyByIdx[i];
                totalArea += taByIdx[i];
                count++;
            }
        }

        if (count == 0) {
            return new TagTarget(false, -1, 0, 0, 0, 0, 60.0);
        }

        // Single-tag fallback (e.g., Autonomous single-tag calls)
        if (n == 1) {
            double singleDist = 60.0;
            if (taByIdx[0] > 0.001) {
                double estDegPerInch = clamp(learnedDegPerInchPerSqrtArea * Math.sqrt(taByIdx[0]), 0.3, 6.0);
                singleDist = clamp(1.0 / Math.tan(Math.toRadians(estDegPerInch)), 18.0, 180.0);
            }
            return new TagTarget(true, firstId, 1, txByIdx[0], tyByIdx[0], taByIdx[0], singleDist);
        }

        double avgTa = totalArea / count;
        double degPerInch;

        if (count >= 2 && maxIdx > minIdx) {
            double inchSpan = HIVE_TAG_OFFSETS_INCHES[maxIdx] - HIVE_TAG_OFFSETS_INCHES[minIdx];
            degPerInch = (txByIdx[maxIdx] - txByIdx[minIdx]) / inchSpan;
            degPerInch = clamp(degPerInch, 0.3, 6.0);

            if (avgTa > 0.001) {
                learnedDegPerInchPerSqrtArea = degPerInch / Math.sqrt(avgTa);
            }
        } else {
            // Only 1 tag visible: estimate degrees-per-inch from apparent tag size
            degPerInch = clamp(learnedDegPerInchPerSqrtArea * Math.sqrt(Math.max(avgTa, 0.001)), 0.3, 6.0);
        }

        double sumEstimatedCenterTx = 0.0;
        for (int i = 0; i < n; i++) {
            if (seen[i]) {
                double offsetFromCenterInches = (i < HIVE_TAG_OFFSETS_INCHES.length)
                        ? HIVE_TAG_OFFSETS_INCHES[i]
                        : (i - (n - 1) / 2.0) * 4.0;
                sumEstimatedCenterTx += txByIdx[i] - (offsetFromCenterInches * degPerInch);
            }
        }

        double centerTx = sumEstimatedCenterTx / count;
        double estimatedDistInches = clamp(1.0 / Math.tan(Math.toRadians(degPerInch)), 18.0, 180.0);

        return new TagTarget(true, firstId, count, centerTx, sumTy / count, totalArea, estimatedDistInches);
    }

    // Single-tag helper kept for existing Autonomous OpModes
    public TagTarget getBucketTag(int targetTagId) {
        return getGroupCenterTag(new int[]{targetTagId});
    }

    private int indexOfId(int id, int[] orderedIds) {
        for (int i = 0; i < orderedIds.length; i++) {
            if (orderedIds[i] == id) {
                return i;
            }
        }
        return -1;
    }

    /**
     * Aims the SHOOTER (not the camera) at the center of the hive by compensating
     * for the 3.0-inch lateral distance between the Limelight and the shooter.
     */
    public double getAutoAimTurnPower(TagTarget target) {
        if (!target.found) {
            return 0.0;
        }

        double desiredTxDeg = Math.toDegrees(Math.atan2(CAMERA_LEFT_OF_SHOOTER_INCHES, target.distanceInches))
                + CAMERA_MOUNT_TRIM_DEG;

        double error = target.tx - desiredTxDeg;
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