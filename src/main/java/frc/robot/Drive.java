package frc.robot;

import choreo.trajectory.SwerveSample;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import frc.robot.util.AllianceUtil;

import com.studica.frc.Navx;
import com.studica.frc.Navx.Acceleration3d;
import com.studica.frc.Navx.AngularVelocity3d;
import com.studica.frc.Navx.Message;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.DegreesPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.ArrayList;
import java.util.List;
import org.photonvision.EstimatedRobotPose;

public class Drive {
    public static final double SWERVE_DIST_FROM_CENTER = UnitConversions.feetToMeters(27.0 / 24.0);
    public static final Translation2d centerLocation = new Translation2d(0, 0);
    public static final Translation2d frontLeftLocation = new Translation2d(
        SWERVE_DIST_FROM_CENTER,
        SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d frontRightLocation = new Translation2d(
        SWERVE_DIST_FROM_CENTER,
        -SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d backLeftLocation = new Translation2d(
        -SWERVE_DIST_FROM_CENTER,
        SWERVE_DIST_FROM_CENTER
    );
    public static final Translation2d backRightLocation = new Translation2d(
        -SWERVE_DIST_FROM_CENTER,
        -SWERVE_DIST_FROM_CENTER
    );

    public static SwerveDriveKinematics swerveDriveKinematics;

    private SwerveModule frontLeft;
    private SwerveModule frontRight;
    private SwerveModule backLeft;
    private SwerveModule backRight;

    // on-the-fly drive variables
    private final double ROBOT_MASS_KG = 37; // robot mass in kilograms (for pathPlanner)
    private final double ROBOT_MOI = 3.5; // robot moment of inertia, from the cad so approximate (for pathPlanner)
    private PathPlannerPath otfPath; // OTF means on-the-fly
    private PathPlannerTrajectory otfTrajectory;
    private boolean otfFirstTime = true;
    private Timer otfTimer;
    private RobotConfig robotConfig;

    // AprilTag PID controllers
    private PIDController otfStrafePID;
    private PIDController otfForwardPID;
    private PIDController otfRotatePID;
    private PIDController choreoRotatePID;

    // OTF PID values
    private final double OTF_S_P = 8;
    private final double OTF_S_I = 0;
    private final double OTF_S_D = 2;
    private final double OTF_S_I_RANGE = 0;
    private final double OTF_S_I_ZONE = 0;

    private final double OTF_F_P = 8;
    private final double OTF_F_I = 0;
    private final double OTF_F_D = 2;
    private final double OTF_F_I_RANGE = 0;
    private final double OTF_F_I_ZONE = 0;

    private final double OTF_R_P = 0.1;
    private final double OTF_R_I = 0;
    private final double OTF_R_D = 0;
    private final double OTF_R_I_RANGE = 0;
    private final double OTF_R_I_ZONE = 0;

    private final double CHOREO_R_P = 7; // 1
    private final double CHOREO_R_I = 0;
    private final double CHOREO_R_D = 0.125; // 0.00125
    private final double CHOREO_R_I_RANGE = 0;
    private final double CHOREO_R_I_ZONE = 0;

    private final double OTF_SF_TOLERANCE = 0.08;
    private final double OTF_R_TOLERANCE = 5;
    private final double CHOREO_R_TOLERANCE = UnitConversions.degreesToRadians(5);

    private PIDController rotatePID;
    private final double ROTATE_P = 0.02;
    private final double ROTATE_I = 0.0;
    private final double ROTATE_D = 0.001;

    private final double MAX_WHEEL_POWER = 1;

    // Standard deviations (trust values) for encoders and April Tags
    // The lower the numbers the more trustworthy the prediction from that source is
    private final Vector<N3> ENCODER_STD_DEV = VecBuilder.fill(0.03, 0.03, 0.025);
    private final Vector<N3> BUMP_STD_DEV = VecBuilder.fill(0.05, 0.05, 0.045);

    private SwerveDrivePoseEstimator aprilTagsEstimator;


    // private AHRS ahrs;
    private Navx navx;
    private final int NAVX_CAN_ID = 3;
    private final CANPort NAVX_CAN_PORT = CANPort.CAN_S0;

    public Drive() {
        // try {
        //     ahrs = new AHRS(NavXComType.kMXP_SPI);
        // } catch (RuntimeException ex) {
        //     System.out.println("Failed to instanciate navX");
        // }

        // ahrs.reset();

        // while (ahrs.isConnected() == false) {
        //     System.out.print(".");
        // }

        // while (ahrs.isCalibrating() == true) {
        //     System.out.print(".");
        // }

        navx = new Navx(NAVX_CAN_ID, NAVX_CAN_PORT);
        navx.use9AxisYaw(false);
        navx.enableMessages(
            Message.YAW,
            Message.ANGULAR_VELOCITY,
            Message.LINEAR_ACCELERATION
        );

        // ahrs.zeroYaw();
        navx.resetYaw();

        swerveDriveKinematics = new SwerveDriveKinematics(
            frontLeftLocation,
            frontRightLocation,
            backLeftLocation,
            backRightLocation
        );

        frontLeft = new SwerveModule(CANPort.CAN_S0, 14, CANPort.CAN_S0, 15, true);
        frontRight = new SwerveModule(CANPort.CAN_S0, 16, CANPort.CAN_S0, 17, false);
        backLeft = new SwerveModule(CANPort.CAN_S0, 12, CANPort.CAN_S0, 13, true);
        backRight = new SwerveModule(CANPort.CAN_S0, 10, CANPort.CAN_S0, 11, false);

        rotatePID = new PIDController(ROTATE_P, ROTATE_I, ROTATE_D);
        rotatePID.enableContinuousInput(-180, 180);

        // Strafe PID for OTF drive
        otfStrafePID = new PIDController(OTF_S_P, OTF_S_I, OTF_S_D);
        otfStrafePID.setTolerance(OTF_SF_TOLERANCE);
        otfStrafePID.setIntegratorRange(-OTF_S_I_RANGE, OTF_S_I_RANGE);
        otfStrafePID.setIZone(OTF_S_I_ZONE);

        // Forward PID for OTF drive
        otfForwardPID = new PIDController(OTF_F_P, OTF_F_I, OTF_F_D);
        otfForwardPID.setTolerance(OTF_SF_TOLERANCE);
        otfForwardPID.setIntegratorRange(-OTF_F_I_RANGE, OTF_F_I_RANGE);
        otfForwardPID.setIZone(OTF_F_I_ZONE);

        // Rotate PID for OTF drive
        otfRotatePID = new PIDController(OTF_R_P, OTF_R_I, OTF_R_D);
        otfRotatePID.setTolerance(OTF_R_TOLERANCE);
        otfRotatePID.setIntegratorRange(-OTF_R_I_RANGE, OTF_R_I_RANGE);
        otfRotatePID.setIZone(OTF_R_I_ZONE);
        otfRotatePID.enableContinuousInput(-180, 180);

        choreoRotatePID = new PIDController(CHOREO_R_P, CHOREO_R_I, CHOREO_R_D);
        choreoRotatePID.setTolerance(CHOREO_R_TOLERANCE);
        choreoRotatePID.setIntegratorRange(-CHOREO_R_I_RANGE, CHOREO_R_I_RANGE);
        choreoRotatePID.setIZone(CHOREO_R_I_ZONE);
        choreoRotatePID.enableContinuousInput(-Math.PI, Math.PI);

        otfTimer = new Timer();

        SwerveModulePosition[] initialPosition = getModulePositions();
        Rotation2d initialRotation = new Rotation2d(getGyroYawRadians());

        aprilTagsEstimator = new SwerveDrivePoseEstimator(
            swerveDriveKinematics,
            initialRotation,
            initialPosition,
            new Pose2d(0, 0, new Rotation2d(0)),
            ENCODER_STD_DEV,
            BUMP_STD_DEV
        );

        robotConfig = new RobotConfig(
            ROBOT_MASS_KG,
            ROBOT_MOI,
            SwerveModule.swerveModuleConfig,
            frontLeftLocation,
            frontRightLocation,
            backLeftLocation,
            backRightLocation
        );

        otfTimer.restart();
    }

    public void teleopDrive(
        double forwardPowerFwdPos,
        double strafePowerLeftPos,
        double rotatePowerCcwPos,
        boolean fieldDrive
    ) {
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from alliance wall
         *  Positive for left from alliance wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisVelocities:
         *  Positive for forward (forwardPower)
         *  Positive for left (strafePower)
         *  Positive for counter clockwise (rotatePower)
         */
        ChassisVelocities chassisVelocity = new ChassisVelocities(forwardPowerFwdPos, strafePowerLeftPos, rotatePowerCcwPos);
        SwerveModuleVelocity[] swerveModuleVelocities = swerveDriveKinematics.toSwerveModuleVelocities(chassisVelocity);

        swerveModuleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(swerveModuleVelocities, MAX_WHEEL_POWER);

        setModuleStates(swerveModuleVelocities, true);
    }

    /**
     * <p> Drive in teleop, either relative to the robot or the field
     * <p> Allows a center of rotation different from the center of the robot
     * @param forwardPower Positive goes forward
     * @param strafePower Positive goes right
     * @param rotatePower Positive is counter clockwise (might be clockwise)
     * @param fieldDrive Whether to drive with field relative speeds
     * @param centerOfRotation The offset for the center of rotation (in meters)
     */
    public void teleopDrive(
        double forwardPowerFwdPos,
        double strafePowerLeftPos,
        double rotatePowerCcwPos,
        boolean fieldDrive,
        Translation2d centerOfRotation
    ) {
        // TODO implement centerOfRotation for 2027 WPILib
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from alliance wall
         *  Positive for left from alliance wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisVelocities:
         *  Positive for forward (forwardPower)
         *  Positive for left (strafePower)
         *  Positive for counter clockwise (rotatePower) (might be clockwise)
         */

        // System.out.println("fwd" + forwardPower + " ---- strf" + strafePower*-1 + " ---- rot:" + rotatePower);

        ChassisVelocities chassisVelocity = new ChassisVelocities(forwardPowerFwdPos, strafePowerLeftPos, rotatePowerCcwPos);
        if (fieldDrive == true) {
            chassisVelocity = chassisVelocity.toRobotRelative(getPose().getRotation());
        }

        Telemetry.log("pose/currentPoseRotationDegrees", getPose().getRotation().getDegrees());

        SwerveModuleVelocity[] swerveModuleVelocities = swerveDriveKinematics.toSwerveModuleVelocities(chassisVelocity);

        swerveModuleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(swerveModuleVelocities, MAX_WHEEL_POWER);

        setModuleStates(swerveModuleVelocities, true);
    }

    /**
     * Drives using velocities instead of a -1 to 1 value, either relative to the robot or the field. Check SwerveModule.java for max velocity.
     * (this actually uses the odometry instead of the AHRS so it is consistently facing one direction)
     * @param forwardMPS Positive goes forward or towards the opposite alliance wall
     * @param strafeMPS Positive goes right or towards your alliance's right wall
     * @param rotateDPS Positive is counter clockwise (might be clockwise actually)
     * @param fieldDrive Whether to drive with field relative speeds
     * @param isRedAlliance Whether the robot is on the red alliance or not. Set to false if using for autonomous. (if true, changes robot rotation by 180 degrees so it is facing the other way)
     */
    public void velocityDrive(
        double forwardMPS,
        double strafeMPS,
        double rotateDPS,
        boolean fieldDrive,
        boolean isRedAlliance
    ) {
        /*
         * FieldRelativeSpeeds:
         *  Positive for away from your alliance wall
         *  Positive for away from your alliance's right wall
         *  Positive for counter clockwise
         *  0 for facing down the field, counter clockwise positive
         * ChassisVelocities:
         *  Positive for forward, in meters per second (strafeMPS)
         *  Positive for left, in meters per second (strafeMPS)
         *  Positive for counter clockwise rotation in degrees per second (rotateDPS)
         */

        Rotation2d fieldRotation;

        if (isRedAlliance) {
            fieldRotation = getPose().getRotation().rotateBy(Rotation2d.k180deg);
        } else {
            fieldRotation = getPose().getRotation();
        }

        ChassisVelocities chassisVelocity = new ChassisVelocities(
            forwardMPS / SwerveModule.MAX_DRIVE_VEL_MPS,
            strafeMPS / SwerveModule.MAX_DRIVE_VEL_MPS,
            rotateDPS / SwerveModule.MAX_ROTATE_VEL_DPS
        );

        if (fieldDrive == true) {
            chassisVelocity = chassisVelocity.toRobotRelative(fieldRotation);
        }

        SwerveModuleVelocity[] swerveModuleVelocities = swerveDriveKinematics.toSwerveModuleVelocities(chassisVelocity);

        swerveModuleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(swerveModuleVelocities, MAX_WHEEL_POWER);

        setModuleStates(swerveModuleVelocities, true);
    }

    /**
     * <p> Drives the robot to a target pose on the field.
     * <p> OTF means on-the-fly
     * @param targetPose
     * The target robot pose to drive to based on field coordinates (x = 0, y = 0 at the blue alliance's right corner from blue driver perspective)
     */
    public int otfDriveTo(Translation2d startVelocity, Pose2d... targetPoses) {
        Pose2d pose = getPose();

        if (
            otfForwardPID.atSetpoint() &&
            otfStrafePID.atSetpoint() &&
            otfRotatePID.atSetpoint() &&
            otfTimer.get() >= otfTrajectory.getTotalTimeSeconds()
        ) {
            System.out.println("OTF drive finished");

            otfFirstTime = true;

            stopWheels();

            otfTimer.stop();
            otfTimer.reset();

            return Robot.DONE;
        }

        if (otfFirstTime == true) {
            Pose2d initialPose = getPose();

            // make a list of the target poses with the initial pose appended to the front
            ArrayList<Pose2d> allPoses = new ArrayList<Pose2d>((List.of(targetPoses)));
            allPoses.add(0, initialPose);

            List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(allPoses);

            PathConstraints constraints = new PathConstraints(
                7, // max velocity MPS
                2.75, // max accel MPS^2
                UnitConversions.degreesToRadians(270), // max rotational vel RADPS
                UnitConversions.degreesToRadians(270), // max rotational accel RADPS^2
                12, // nominal voltage
                false // constraints are not unlimited
            );

            otfPath = new PathPlannerPath(
                waypoints,
                constraints,
                new IdealStartingState(startVelocity.getNorm(), startVelocity.getAngle().get()), // bezier curve start
                new GoalEndState(0, targetPoses[targetPoses.length - 1].getRotation()) // bezier curve end
            );

            ChassisVelocities initialSpeeds = new ChassisVelocities(startVelocity.getX(), startVelocity.getY(), getYawRateRadians());

            otfTrajectory = new PathPlannerTrajectory(
                otfPath,
                initialSpeeds,
                initialPose.getRotation(),
                robotConfig
            );

            otfFirstTime = false;

            otfTimer.stop();
            otfTimer.reset();
            otfTimer.start();
        }

        PathPlannerTrajectoryState sampleState = otfTrajectory.sample(otfTimer.get());
        Pose2d samplePose = sampleState.pose;
        ChassisVelocities sampleSpeeds = sampleState.fieldSpeeds;

        velocityDrive(
            sampleSpeeds.vx + otfForwardPID.calculate(pose.getX(), samplePose.getX()),
            sampleSpeeds.vy + otfStrafePID.calculate(pose.getY(), samplePose.getY()),
            UnitConversions.radiansToDegrees(sampleSpeeds.omega) +
            otfRotatePID.calculate(pose.getRotation().getDegrees(), samplePose.getRotation().getDegrees()),
            true,
            false
        );

        return Robot.CONT;
    }

    public void otfReset() {
        otfFirstTime = true;
    }

    /**
     * Follows a choreo SwerveSample.
     * @param sample The sample to follow
     */
    public int followSample(SwerveSample sample) {
        Pose2d pose = getPose();

        velocityDrive(
            sample.vx + otfForwardPID.calculate(pose.getX(), sample.x),
            sample.vy + otfStrafePID.calculate(pose.getY(), sample.y),
            sample.omega + choreoRotatePID.calculate(pose.getRotation().getRadians(), sample.heading),
            true,
            false
        );

        if (otfForwardPID.atSetpoint() && otfStrafePID.atSetpoint() && choreoRotatePID.atSetpoint()) {
            return Robot.DONE;
        }

        return Robot.CONT;
    }

    public void printSwerveState() {
        Telemetry.log("drive/SwerveModuleVelocities", new SwerveModuleVelocity[] {
            frontLeft.getModuleVelocity(), frontRight.getModuleVelocity(), 
            backLeft.getModuleVelocity(), backRight.getModuleVelocity()
        });

        // Logger.logStruct(
        //     "Drive/CurrentVelocity",  
        //     new ChassisVelocities(getVelocity().getX(), getVelocity().getY(), getVelocity().getRotation().getRadians())
        // );
    }

    public double getGyroYawRadians() {
        Telemetry.log("pose/rawGyroYawDegrees", navx.getYaw().get().in(Degrees));
        return navx.getYaw().get().in(Radians);
    }

    public double getGyroYawDegrees() {
        return navx.getYaw().get().in(Degrees);
    }

    public Rotation2d getGyroYawRotation2d() {
        return navx.getRotation2d().get();
    }

    /**
     * Rotation of the robot from pose adjusted for which alliance you are on; 
     * a 0 radian rotation for a blue alliance robot is a PI radian rotation for a red alliance robot.
     * @return Current alliance-adjusted robot rotation in radians.
     */
    public double getFieldRotationRadians() {
        Rotation2d currentRotation = getPose().getRotation();
        
        if (AllianceUtil.isRedAlliance()) {
            currentRotation = currentRotation.rotateBy(Rotation2d.k180deg);
        }

        return currentRotation.getRadians();
    }

    /**
     * Rotation of the robot from pose adjusted for which alliance you are on; 
     * a 0 degree rotation for a blue alliance robot is a 180 degree rotation for a red alliance robot.
     * @return Current alliance-adjusted robot rotation in degrees.
     */
    public double getFieldRotationDegrees() {
        Rotation2d currentRotation = getPose().getRotation();
        
        if (AllianceUtil.isRedAlliance()) {
            currentRotation = currentRotation.rotateBy(Rotation2d.k180deg);
        }

        return currentRotation.getDegrees();
    }

    public void stopWheels() {
        frontLeft.setDriveMotorPower(0.0);
        frontLeft.setRotateMotorPower(0.0);

        frontRight.setDriveMotorPower(0.0);
        frontRight.setRotateMotorPower(0.0);

        backLeft.setDriveMotorPower(0.0);
        backLeft.setRotateMotorPower(0.0);

        backRight.setDriveMotorPower(0.0);
        backRight.setRotateMotorPower(0.0);
    }

    /**
     * Zero the gyro
     */
    public void resetGyro() {
        navx.resetYaw();
    }

    /**
     * Crosses the wheels and makes the robot impossible to move.
     */
    public void lockWheels() {
        frontLeft.setDesiredState(new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4)), false);
        frontRight.setDesiredState(new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)), false);
        backLeft.setDesiredState(new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)), false);
        backRight.setDesiredState(new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4)), false);
    }

    /**
     * Sets module state
     * @param moduleStates Input module states
     * @param optimize Whether to optimize the state or use absolute positions
     */
    public void setModuleStates(SwerveModuleVelocity[] moduleStates, boolean optimize) {
        frontLeft.setDesiredState(moduleStates[0], optimize);
        frontRight.setDesiredState(moduleStates[1], optimize);
        backLeft.setDesiredState(moduleStates[2], optimize);
        backRight.setDesiredState(moduleStates[3], optimize);
    }

    /**
     * @return The robot yaw rate, measured in degrees per second.
     */
    public double getYawRateDegrees() {
        return navx.getAngularVelocity().orElse(
            new AngularVelocity3d(
                AngularVelocity.ofBaseUnits(0, DegreesPerSecond), 
                AngularVelocity.ofBaseUnits(0, DegreesPerSecond), 
                AngularVelocity.ofBaseUnits(0, DegreesPerSecond)
            )
        ).z().in(DegreesPerSecond);
    }

    /**
     * @return The robot yaw rate, measured in radians per second.
     */
    public double getYawRateRadians() {
        return navx.getAngularVelocity().orElse(
            new AngularVelocity3d(
                AngularVelocity.ofBaseUnits(0, RadiansPerSecond), 
                AngularVelocity.ofBaseUnits(0, RadiansPerSecond), 
                AngularVelocity.ofBaseUnits(0, RadiansPerSecond)
            )
        ).z().in(RadiansPerSecond);
    }

    /**
     * @return A SwerveModulePosition[] containing each module's current position.
     */
    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getModulePosition(),
            frontRight.getModulePosition(),
            backLeft.getModulePosition(),
            backRight.getModulePosition(),
        };
    }

    public Translation2d getCenterOfRotation(double rotatePowerCcwPos, double rightStickY) {
        Translation2d centerOfRotation = centerLocation;

        if (rightStickY >= 0.9) {
            if (rotatePowerCcwPos < 0) {
                centerOfRotation = frontRightLocation;
            } else if (rotatePowerCcwPos > 0) {
                centerOfRotation = Drive.frontLeftLocation;
            } else {
                centerOfRotation = Drive.centerLocation;
            }
        } else if (rightStickY <= -0.9) {
            if (rotatePowerCcwPos < 0) {
                centerOfRotation = Drive.backRightLocation;
            } else if (rotatePowerCcwPos > 0) {
                centerOfRotation = Drive.backLeftLocation;
            } else {
                centerOfRotation = Drive.centerLocation;
            }
        } else {
            centerOfRotation = Drive.centerLocation;
        }

        return centerOfRotation;
    }

    public void updatePoseEstimator() {
        SwerveModulePosition[] currentPosition = getModulePositions();
        Rotation2d currentRotation = new Rotation2d(getGyroYawRadians());

        // Update vision estimator with encoder data
        aprilTagsEstimator.update(currentRotation, currentPosition);
    }

    /**
     * Adds a vision pose estimate to the pose estimator. Call this once per AprilTag camera per loop.
     * Does not need to be called every loop as long as updatePoseEstimator is called.
     * @param visionEst The estimated pose from the cameras.
     */
    public void addVisionMeasurement(EstimatedRobotPose visionEst, Matrix<N3, N1> stdDevs) {
        aprilTagsEstimator.addVisionMeasurement(
            visionEst.estimatedPose.toPose2d(),
            Timer.getMonotonicTimestamp(),
            stdDevs
        );
    }

    /**
     * </p> Resets the estimator to a given pose.
     * </p> Gyro angle and swerve module positions don't have to be reset beforehand
     *      as the estimators automatically creates offsets.
     *
     * @param newPose The Pose2d to reset to.
     */
    public void resetPose(Pose2d newPose) {
        SwerveModulePosition[] currentPosition = getModulePositions();
        Rotation2d gyro = new Rotation2d(getGyroYawRadians());

        aprilTagsEstimator.resetPosition(gyro, currentPosition, newPose);
    }

    /**
     * </p> Gets the current AprilTag-assisted field position.
     *      If there is no vision estimate it relies on encoder pose.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public Pose2d getPose() {
        return aprilTagsEstimator.getEstimatedPosition();
    }

    /**
     * Returns the current field-relative velocity of the robot (meters/S, degrees/S) as a Transform2d.
     */
    public Transform2d getFieldVelocity() {
        ChassisVelocities swerveChassisVelocities = swerveDriveKinematics.toChassisVelocities(
            frontLeft.getModuleVelocity(),
            frontRight.getModuleVelocity(),
            backLeft.getModuleVelocity(),
            backRight.getModuleVelocity()
        );

        Transform2d velocityMeters = new Transform2d(
            new Translation2d(
                swerveChassisVelocities.vx, 
                swerveChassisVelocities.vy
            ).rotateBy(getPose().getRotation()),
            Rotation2d.fromRadians(getYawRateRadians())
        );

        Telemetry.log("CurrentRobotVelocity", velocityMeters);

        return velocityMeters;
    }

    /**
     * Returns the current field-relative acceleration of the robot (meters/S^2, degrees/S^2) as a Transform2d.
     */
    public Translation2d getFieldAcceleration() {
        Translation2d accelMPSPerSecond = new Translation2d(
                navx.getLinearAcceleration().orElse(
                    new Acceleration3d(
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond), 
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond), 
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond)
                    )
                ).x().abs(MetersPerSecondPerSecond), 

                navx.getLinearAcceleration().orElse(
                    new Acceleration3d(
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond), 
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond), 
                        LinearAcceleration.ofBaseUnits(0, MetersPerSecondPerSecond)
                    )
                ).y().abs(MetersPerSecondPerSecond)
                
        ).rotateBy(getPose().getRotation());

        Telemetry.log("CurrentRobotAccel", accelMPSPerSecond);

        return accelMPSPerSecond;
    }

    public void log() {
        Telemetry.log("currents/fl drive current",  frontLeft.getInputCurrents()[0]);
        Telemetry.log("currents/fl rotate current",  frontLeft.getInputCurrents()[1]);
        Telemetry.log("currents/fr drive current",  frontRight.getInputCurrents()[0]);
        Telemetry.log("currents/fr rotate current",  frontRight.getInputCurrents()[1]);
        Telemetry.log("currents/bl drive current",  backLeft.getInputCurrents()[0]);
        Telemetry.log("currents/bl rotate current",  backLeft.getInputCurrents()[1]);
        Telemetry.log("currents/br drive current",  backRight.getInputCurrents()[0]);
        Telemetry.log("currents/br rotate current",  backRight.getInputCurrents()[1]);

        Robot.totalCurrent += frontLeft.getInputCurrents()[0];
        Robot.totalCurrent += frontLeft.getInputCurrents()[1];
        Robot.totalCurrent += frontRight.getInputCurrents()[0];
        Robot.totalCurrent += frontRight.getInputCurrents()[1];
        Robot.totalCurrent += backLeft.getInputCurrents()[0];
        Robot.totalCurrent += backLeft.getInputCurrents()[1];
        Robot.totalCurrent += backRight.getInputCurrents()[0];
        Robot.totalCurrent += backRight.getInputCurrents()[1];
    }
}