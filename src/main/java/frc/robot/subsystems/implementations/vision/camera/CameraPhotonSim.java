package frc.robot.subsystems.implementations.vision.camera;

import java.util.Properties;
import java.util.function.Supplier;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.UnitConversions;

public class CameraPhotonSim extends CameraPhoton {
  public static CameraPhotonSim createCameraPhotonSim(
      Properties properties, String name, Field field, Supplier<Pose2d> poseSupplier) {

    Transform3d robotToCamera =
        new Transform3d(
            new Translation3d(
                Double.parseDouble(properties.getProperty(name + ".robotToCamera.xMeters")),
                Double.parseDouble(properties.getProperty(name + ".robotToCamera.yMeters")),
                Double.parseDouble(properties.getProperty(name + ".robotToCamera.zMeters"))),
            new Rotation3d(
                UnitConversions.degreesToRadians(
                    Double.parseDouble(
                        properties.getProperty(name + ".robotToCamera.rollDegrees"))),
                UnitConversions.degreesToRadians(
                    Double.parseDouble(
                        properties.getProperty(name + ".robotToCamera.pitchDegrees"))),
                UnitConversions.degreesToRadians(
                    Double.parseDouble(
                        properties.getProperty(name + ".robotToCamera.yawDegrees")))));

    CameraSettings settings = CameraSettings.getSettings(properties, name);

    return new CameraPhotonSim(name, robotToCamera, settings, field, poseSupplier);
  }

  private final SimCameraProperties simCameraProperties;
  private final PhotonCameraSim simCamera;
  private static VisionSystemSim simVision;
  private final Supplier<Pose2d> poseSupplier;

  public CameraPhotonSim(
      String name,
      Transform3d robotToCamera,
      CameraSettings settings,
      Field field,
      Supplier<Pose2d> poseSupplier) {
    super(name, robotToCamera, settings, field);
    // from last year
    simCameraProperties = new SimCameraProperties();
    simCameraProperties.setCalibration(
        settings.resWidth, settings.resHeight, Rotation2d.fromDegrees(70));
    simCameraProperties.setFPS(120);
    simCameraProperties.setAvgLatencyMs(50);
    simCameraProperties.setLatencyStdDevMs(15);

    simCamera = new PhotonCameraSim(getPhotonCamera(), simCameraProperties, field);

    this.poseSupplier = poseSupplier;

    // on fist sim camera, make the VisionSystemSim, rest of simulated camera use the same system
    if (simVision == null) {
      simVision = new VisionSystemSim("main");
      simVision.addAprilTags(field);
    }

    simVision.addCamera(simCamera, robotToCamera);
    simCamera.enableDrawWireframe(true);
  }

  @Override
  public void update(CameraInputs inputs) {
    simVision.update(poseSupplier.get());
    super.update(inputs);
  }
}
