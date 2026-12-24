package frc.robot;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.UnitConversions;
import java.util.ArrayList;
import java.util.List;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

/** my odom is so etry */
public class Odometry {

    public static List<PhotonPipelineResult> cameraResults;
    public static PhotonPipelineResult latestResult;

    private final int REQUIRED_APRILTAGS = 2; // Number of required AprilTags to update the AprilTag estimator
    private final double MAX_YAW_RATE_DEGREES = 360; // Maximum angular velocity(degrees/s) to update AprilTag estimator
    private final double AMBIGUITY_CUTOFF = 0.1;

    /***********************************************************************************************************************/
    /*                Standard deviations for each camera, with X and Y in meters and rotation in radians.                 */
    /***********************************************************************************************************************/
    /*                                                                  | X |   | Y |            | ROTATION |             */
    public static final Vector<N3> CAMERA1_STD_DEVS = VecBuilder.fill(0.8, 0.8, UnitConversions.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA2_STD_DEVS = VecBuilder.fill(0.8, 0.8, UnitConversions.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA3_STD_DEVS = VecBuilder.fill(0.8, 0.8, UnitConversions.degreesToRadians(7.5));
    public static final Vector<N3> CAMERA4_STD_DEVS = VecBuilder.fill(0.8, 0.8, UnitConversions.degreesToRadians(7.5));

    // Distances from bottom center of robot to each camera
    // When rotation is 0 for all axes the Z axis is parallel to the front of the robot.
    private final Transform3d ROBOT_TO_CAMERA1 = new Transform3d(
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        new Rotation3d(UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0))
    );

    private final Transform3d ROBOT_TO_CAMERA2 = new Transform3d(
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        new Rotation3d(UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0))
    );

    private final Transform3d ROBOT_TO_CAMERA3 = new Transform3d(
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        new Rotation3d(UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0))
    );

    private final Transform3d ROBOT_TO_CAMERA4 = new Transform3d(
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        UnitConversions.inchesToMeters(0),
        new Rotation3d(UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0), UnitConversions.degreesToRadians(0))
    );

    // Photon Vision cameras
    private static PhotonCamera camera1;
    private List<PhotonPipelineResult> camera1Results;
    private static PhotonCamera camera2;
    private List<PhotonPipelineResult> camera2Results;
    private static PhotonCamera camera3;
    private List<PhotonPipelineResult> camera3Results;
    private static PhotonCamera camera4;
    private List<PhotonPipelineResult> camera4Results;

    private CameraPackage camera1Package;
    private CameraPackage camera2Package;
    private CameraPackage camera3Package;
    private CameraPackage camera4Package;

    private EstimatedRobotPose camera1RobotPose;
    private EstimatedRobotPose camera2RobotPose;
    private EstimatedRobotPose camera3RobotPose;
    private EstimatedRobotPose camera4RobotPose;

    public Drive drive;

    public Odometry(Drive drive) {
        this.drive = drive;

        // Instantiate the PhotonCameras
        camera1 = new PhotonCamera("BRCamera");
        camera2 = new PhotonCamera("BLCamera");
        camera3 = new PhotonCamera("FRCamera");
        camera4 = new PhotonCamera("FLCamera");

        // Instantiate CameraPackages
        // CameraPackage creates a PhotonPoseEstimator in the backend instead of here in order to make code more readable.
        camera1Package = new CameraPackage(camera1, ROBOT_TO_CAMERA1, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera2Package = new CameraPackage(camera2, ROBOT_TO_CAMERA2, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera3Package = new CameraPackage(camera3, ROBOT_TO_CAMERA3, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
        camera4Package = new CameraPackage(camera4, ROBOT_TO_CAMERA4, AMBIGUITY_CUTOFF, MAX_YAW_RATE_DEGREES);
    }

    /**
     * <p> Updates the pose estimators. Calling this outside of robotPeriodic is unnecesary.
     * <p> Call once per loop.
     */
    public void updateVisionEstimators() {
        int tagCount = 0;

        tagCount += camera1Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera2Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera3Package.updateCamera(drive.getYawRateDegrees());
        tagCount += camera4Package.updateCamera(drive.getYawRateDegrees());

        if (tagCount < REQUIRED_APRILTAGS) {
            camera1RobotPose = null;
            camera2RobotPose = null;
            camera3RobotPose = null;
            camera4RobotPose = null;
        }
        else {
            camera1RobotPose = camera1Package.getPose();
            camera2RobotPose = camera2Package.getPose();
            camera3RobotPose = camera3Package.getPose();
            camera4RobotPose = camera4Package.getPose();
        }
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera1.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera1Pose() {
        return camera1RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera2.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera2Pose() {
        return camera2RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera3.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera3Pose() {
        return camera3RobotPose;
    }

    /**
     * </p> Gets the current AprilTag-assisted field position from camera4.
     *      If no tags are seen or the Orange PIs haven't produced a new result, returns null.
     * </p> Refer to the WPILib docs for specifics on field-based odometry.
     *
     * @return The estimated Pose. (in meters)
     */
    public EstimatedRobotPose getCamera4Pose() {
        return camera4RobotPose;
    }

    /**
     * Gets every tag seen by each camera. May contain duplicates of the same tag.
     * @return A list of each tag seen by each camera.
     */
    public List<PhotonTrackedTarget> getAllTags() {
        ArrayList<PhotonTrackedTarget> allTags = new ArrayList<PhotonTrackedTarget>();

        allTags.addAll(camera1Results.get(camera1Results.size() - 1).getTargets());
        allTags.addAll(camera2Results.get(camera2Results.size() - 1).getTargets());
        allTags.addAll(camera3Results.get(camera3Results.size() - 1).getTargets());
        allTags.addAll(camera4Results.get(camera4Results.size() - 1).getTargets());

        return (List<PhotonTrackedTarget>) allTags;
    }

    /**
     * @return
     * The fiducial ID of the primary april tag.
     */
    public int primaryTagID() {
        return latestResult.getBestTarget().getFiducialId();
    }

    /**
     * @return
     * How many april tags the camera sees.
     */
    public int targetCount() {
        return latestResult.getTargets().size();
    }

    /**
     * @return
     * Whether the camera sees any targets.
     */
    public boolean hasTargets() {
        return !getAllTags().isEmpty();
    }

    /*************************/
    /* CAMERA HANDLERS BELOW */
    /*************************/

    /**
     * A class containing the camera and pose estimator that handles the many nested if statements required to update pose.
     */
    public static class CameraPackage {
        private PhotonCamera camera;
        private PhotonPoseEstimator poseEstimator;

        private double ambiguityCutoff;
        private double maxYawRateDegrees;

        private EstimatedRobotPose currentPose;
        private List<PhotonPipelineResult> cameraResults;

        /**
         * Instantiator.
         * @param camera 
         * The PhotonCamera that should be used to update the pose estimator.
         * @param cameraOffset 
         * The camera offset from the center of the robot.
         * @param ambiguityCutoff 
         * The ambiguity cutoff for an AprilTag to be considered for pose, with a range from 0 to 1.
         * A cutoff of 0.1 will disregard any tags that have an ambiguity higher than 0.1.
         * (Higher ambiguity = worse pose accuracy)
         * @param maxYawRateDegrees 
         * The max yaw rate that the robot can acheive before we assume motion blur is affecting tag readings.
         */
        public CameraPackage(
            PhotonCamera camera, 
            Transform3d cameraOffset,
            double ambiguityCutoff, 
            double maxYawRateDegrees
        ) {
            this.camera = camera;
            this.poseEstimator = new PhotonPoseEstimator(
                Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK), 
                cameraOffset
            );
            this.ambiguityCutoff = ambiguityCutoff;
            this.maxYawRateDegrees = maxYawRateDegrees;
        }

        public int updateCamera(double currentYawRateDegrees) {
            cameraResults = camera.getAllUnreadResults();

            int tagCount = 0;

            if (Math.abs(currentYawRateDegrees) > maxYawRateDegrees) {
                currentPose = null;
            }

            if (cameraResults != null) { // If the camera hasn't connected yet this can be null
                if (!cameraResults.isEmpty()) { // Has the camera processed any new results?
                    PhotonPipelineResult newResult = cameraResults.get(cameraResults.size() - 1); // Getting newest result

                    if (newResult.hasTargets()) { // Does the camera see any targets?
                        tagCount += newResult.targets.size();

                        boolean allTargetsGood = true;

                        for (PhotonTrackedTarget target:newResult.targets) {
                            if (target.poseAmbiguity > ambiguityCutoff) {
                                allTargetsGood = false;
                                break;
                            }
                        }

                        // Get the estimated field pose from this camera
                        if (newResult.targets.size() >= 2 && allTargetsGood) {
                            currentPose = poseEstimator.estimateCoprocMultiTagPose(newResult).orElse(null);
                        } else {
                            if (newResult.getBestTarget().poseAmbiguity < ambiguityCutoff) {
                                currentPose = poseEstimator.estimateLowestAmbiguityPose(newResult).orElse(null);
                            }
                        }
                    } else {
                        currentPose = null;
                    }
                } else {
                    currentPose = null;
                }
            }

            return tagCount;
        }

        public EstimatedRobotPose getPose() {
            return currentPose;
        }

        public List<PhotonPipelineResult> getRawResults() {
            return cameraResults;
        }
    }
}
