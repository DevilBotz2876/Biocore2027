package frc.robot.subsystems.interfaces;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import java.util.List;
import java.util.Properties;
import org.littletonrobotics.junction.AutoLog;

public interface Vision {
  public static class VisionSettings {
    public double timestampToleranceSeconds;
    // maximum distance between robot and tag for poseMeasurement to be valid to be considered
    public double maximumSingleTagDistanceMeters; // need to tune to robot
    public double maximumMultiTagDistanceMeters; // need to tune to robot
    // show if pose measurement is valid, reason (and matching pose if there is one) and
    // poseMeasurement data at
    // AdvantageKit/RealOutputs/Vision/'cameraName'/PoseMeasurements/'poseIndex'/
    public boolean visionLoggingDebug;

    public static VisionSettings getSettings(Properties properties) {
      VisionSettings settings = new VisionSettings();
      settings.timestampToleranceSeconds =
          Double.parseDouble(properties.getProperty("vision.settings.timestampToleranceSeconds"));
      settings.maximumSingleTagDistanceMeters =
          Double.parseDouble(
              properties.getProperty("vision.settings.maximumSingleTagDistanceMeters"));
      settings.maximumMultiTagDistanceMeters =
          Double.parseDouble(
              properties.getProperty("vision.settings.maximumMultiTagDistanceMeters"));
      settings.visionLoggingDebug =
          Boolean.parseBoolean(properties.getProperty("vision.settings.visionLoggingDebug"));
      return settings;
    }
  }

  @FunctionalInterface
  interface VisionMeasurementConsumer {
    void add(Pose2d robotPose, double timestamp, Matrix<N3, N1> stdDevs);
  }

  public interface Camera {
    @AutoLog
    public class CameraInputs {
      public boolean isConnected = false;
      public int[] targetIds = new int[0];
      public double cameraDistanceToTargetMeters = -1;
      public Pose2d cameraPose;
    }

    public static class CameraSettings {
      public int fps;
      public int resWidth;
      public int resHeight;

      public static CameraSettings getSettings(Properties properties, String name) {
        CameraSettings settings = new CameraSettings();
        settings.fps = Integer.parseInt(properties.getProperty(name + ".settings.fps"));
        settings.resWidth = Integer.parseInt(properties.getProperty(name + ".settings.resWidth"));
        settings.resHeight = Integer.parseInt(properties.getProperty(name + ".settings.resHeight"));

        return settings;
      }
    }

    public class VisionPoseMeasurement {
      public double timestamp = -1.0;
      public Pose2d robotPose = new Pose2d();
      public int[] targetIds = new int[0];
      public double robotToBestTargetDistanceInMeters = -1.0;
    }

    /**
     * Updates the camera, creates pose measurement for that cycle and populates the inputs
     *
     * @param inputs the inputs associatied with the camera
     */
    public void update(CameraInputs inputs);

    /**
     * Returns the 3D transform from the robot to the camera
     *
     * @return the transform from the robot to the camera
     */
    public Transform3d getRobotToCamera();

    /**
     * set the 3D transform from the robot to the camera
     *
     * @param transform3d the 3D transform from the robot to the camera
     */
    public void setRobotToCamera(Transform3d transform3d);

    /**
     * Returns the name of the camera
     *
     * @return the name
     */
    public String getName();

    /**
     * Returns the array of vision pose measurement that may be used in pose estimation
     *
     * @return the array of vision measurement
     */
    public VisionPoseMeasurement[] getVisionPoseMeasurements();

    /**
     * Returns the settings of the camera
     *
     * @return camera settings
     */
    public CameraSettings getCameraSettings();
  }

  /**
   * Update the specified camera and proccess it's inputs can vision measurment
   *
   * @param index the index of the camera to update
   */
  public void updateCamera(int index);

  /**
   * Add a camera to the subsytem
   *
   * @param camera the camera to add
   */
  public void addCamera(Camera camera);

  /**
   * Returns the cameras used by the subsystem
   *
   * @return thw list of cameras
   */
  public List<Camera> getCameras();

  /**
   * Returns the camera inputs of the cameras with in the subsystem
   *
   * @return a list of cameras inputs
   */
  public List<CameraInputsAutoLogged> getCameraInputs();

  /**
   * Returns the field used by the subsystem
   *
   * @return the field 
   */
  public Field getField();
}
