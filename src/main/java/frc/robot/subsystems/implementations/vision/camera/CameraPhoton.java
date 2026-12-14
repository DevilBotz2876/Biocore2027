package frc.robot.subsystems.implementations.vision.camera;

import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.fields.Field;
import java.util.List;
import java.util.Optional;
import java.util.Properties;
import java.util.function.ToIntFunction;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.MultiTargetPNPResult;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class CameraPhoton extends CameraBase {
    public static CameraPhoton createCameraPhoton(
            Properties properties, String name, Field field) {

        Transform3d robotToCamera = new Transform3d(
                new Translation3d(
                        Double.parseDouble(properties.getProperty(name + ".robotToCamera.xMeters")),
                        Double.parseDouble(properties.getProperty(name + ".robotToCamera.yMeters")),
                        Double.parseDouble(properties.getProperty(name + ".robotToCamera.zMeters"))),
                new Rotation3d(
                        Units.degreesToRadians(
                                Double.parseDouble(
                                        properties.getProperty(name + ".robotToCamera.rollDegrees"))),
                        Units.degreesToRadians(
                                Double.parseDouble(
                                        properties.getProperty(name + ".robotToCamera.pitchDegrees"))),
                        Units.degreesToRadians(
                                Double.parseDouble(
                                        properties.getProperty(name + ".robotToCamera.yawDegrees")))));

        CameraSettings settings = CameraSettings.getSettings(properties, name);

        return new CameraPhoton(name, robotToCamera, settings, field);
    }

    private final PhotonCamera camera;
    private final Field field;
    private VisionPoseMeasurement[] poseMeasurements;
    private final PhotonPoseEstimator photonPoseEstimator;

    private TunableDouble tunableX;
    private TunableDouble tunableY;
    private TunableDouble tunableZ;
    private TunableDouble tunableRoll;
    private TunableDouble tunablePitch;
    private TunableDouble tunableYaw;

    public CameraPhoton(
            String name,
            Transform3d robotToCamera,
            CameraSettings settings,
            Field field) {
        super(name, robotToCamera, settings);
        camera = new PhotonCamera(getName());
        this.field = field;
        photonPoseEstimator = new PhotonPoseEstimator(this.field, robotToCamera);

        tunableX = Tunables.addDouble("Vision/" + getName() + "/x", robotToCamera.getX());
        tunableY = Tunables.addDouble("Vision/" + getName() + "/y", robotToCamera.getY());
        tunableZ = Tunables.addDouble("Vision/" + getName() + "/z", robotToCamera.getZ());
        tunableRoll = Tunables.addDouble("Vision/" + getName() + "/rols",
                Units.radiansToDegrees(robotToCamera.getRotation().getX()));
        tunablePitch = Tunables.addDouble("Vision/" + getName() + "/pitch",
                Units.radiansToDegrees(robotToCamera.getRotation().getY()));
        tunableYaw = Tunables.addDouble("Vision/" + getName() + "/yaw",
                Units.radiansToDegrees(robotToCamera.getRotation().getZ()));
    }

    @Override
    public void update(CameraInputs inputs) {
        inputs.isConnected = camera.isConnected();
        List<PhotonPipelineResult> results = camera.getAllUnreadResults();

        if (results.isEmpty() || !inputs.isConnected) {
            this.poseMeasurements = new VisionPoseMeasurement[0];
            return;
        }

        PhotonPipelineResult result = results.get(results.size() - 1); // get latest result
        this.poseMeasurements = new VisionPoseMeasurement[1];

        // no tags
        if (!result.hasTargets()) {
            inputs.targetIds = new int[0];
            inputs.cameraDistanceToTargetMeters = -1.0;
            poseMeasurements[0] = new VisionPoseMeasurement();
            return;
        }

        // 2+ tags
        if (result.multitagResult.isPresent()) {
            MultiTargetPNPResult multitagResult = result.multitagResult.get();
            inputs.cameraPose = new Pose3d(Translation3d.ZERO, Rotation3d.ZERO)
                    .plus(multitagResult.estimatedPose.best)
                    .toPose2d();
            inputs.targetIds = multitagResult.fiducialIDsUsed.stream().mapToInt(Short::toUnsignedInt).toArray();
            poseMeasurements[0] = createMeasurement(result);
            return;
        }

        // one tag
        else {
            // use location on field to determine pose
            Pose3d aprilTagPose = field.getTagPose(result.getBestTarget().fiducialId).get();
            inputs.cameraPose = new Pose3d(aprilTagPose.getTranslation(), aprilTagPose.getRotation())
                    .plus(result.getBestTarget().bestCameraToTarget.inverse())
                    .toPose2d();
            inputs.targetIds = new int[1];
        }

        inputs.cameraDistanceToTargetMeters = result
                .getBestTarget()
                .getBestCameraToTarget()
                .getTranslation()
                .getDistance(Translation3d.ZERO);

        // poseMeasurements[0] = createMeasurement(result, inputs.cameraPose,
        // inputs.targetIds);

        double possibleTunedX = tunableX.get();
        double possibleTunedY = tunableY.get();
        double possibleTunedZ = tunableZ.get();
        double possibleTunedRoll = Units.degreesToRadians(tunableRoll.get());
        double possibleTunedYaw = Units.degreesToRadians(tunableYaw.get());
        double possibleTunedPitch = Units.degreesToRadians(tunablePitch.get());
        Transform3d currentRobotToCamera = getRobotToCamera();
        if (possibleTunedX != currentRobotToCamera.getX() || possibleTunedY != currentRobotToCamera.getY()
                || possibleTunedZ != currentRobotToCamera.getZ() || possibleTunedRoll != currentRobotToCamera.getX()
                || possibleTunedPitch != currentRobotToCamera.getRotation().getY() || possibleTunedYaw != currentRobotToCamera.getX()) {
            setRobotToCamera(currentRobotToCamera);
            photonPoseEstimator.setRobotToCameraTransform(getRobotToCamera());
        }
        poseMeasurements[0] = createMeasurement(result);
        inputs.targetIds = poseMeasurements[0].targetIds;
    }

    @Override
    public VisionPoseMeasurement[] getVisionPoseMeasurements() {
        return poseMeasurements;
    }

    public PhotonCamera getPhotonCamera() {
        return camera;
    }

    private VisionPoseMeasurement createMeasurement(PhotonPipelineResult result) {
        VisionPoseMeasurement measurement = new VisionPoseMeasurement();
        Optional<EstimatedRobotPose> estPose = photonPoseEstimator.estimateLowestAmbiguityPose(result);

        if (estPose.isEmpty()) {
            return measurement;
        }

        measurement.targetIds = estPose.get().targetsUsed.stream()
                .mapToInt(
                        new ToIntFunction<PhotonTrackedTarget>() {
                            public int applyAsInt(PhotonTrackedTarget value) {
                                return value.fiducialId;
                            }
                        })
                .toArray();
        measurement.timestamp = estPose.get().timestampSeconds;

        Transform3d robotToCamera = getRobotToCamera();
        measurement.robotPose = estPose.get().estimatedPose.toPose2d();
        // robot to camera + camera to target = robot to target
        // TODO Add offset for easier verification of distance
        // the distance should be measured at a place that is easy to verify in person
        measurement.robotToBestTargetDistanceInMeters = robotToCamera
                .plus(result.getBestTarget().getBestCameraToTarget())
                .getTranslation()
                .getDistance(Translation3d.ZERO);

        return measurement;
    }

    @Override
    public void setRobotToCamera(Transform3d transform3d) {
        tunableX.set(transform3d.getX());
        tunableY.set(transform3d.getY());
        tunableZ.set(transform3d.getZ());
        tunableRoll.set(Units.radiansToDegrees(transform3d.getRotation().getX()));
        tunablePitch.set(Units.radiansToDegrees(transform3d.getRotation().getY()));
        tunableYaw.set(Units.radiansToDegrees(transform3d.getRotation().getZ()));
        super.setRobotToCamera(transform3d);
    }
}
