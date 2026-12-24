package frc.robot.subsystems.controls.combination;

// import com.pathplanner.lib.auto.AutoBuilder;
// import com.pathplanner.lib.path.PathConstraints;

public enum DynamicLocation {
  ORIGIN("Origin", 0.0, 0.0);

  private String name;
  private double x;
  private double y;

  DynamicLocation(String name, double x, double y) {
    this.name = name;
    this.x = x;
    this.y = y;
  }

  public double getX() {
    return x;
  }

  public double getY() {
    return y;
  }

  public String getName() {
    return name;
  }

  public boolean equal(DynamicLocation location) {
    return this.x == location.getX()
        && this.y == location.getY()
        && this.name == location.getName();
  }

  // public static Command createPathfindingToLocationCommand(
  //     DynamicLocation location, Rotation2d endRot, PathConstraints constraints) {
  //   return createPathfindingToLocationCommand(
  //       new Pose2d(location.x, location.y, endRot), constraints, 0.0);
  // }

  // public static Command createPathfindingToLocationCommand(
  //     DynamicLocation location,
  //     Rotation2d endRot,
  //     PathConstraints constraints,
  //     double endVelocity) {
  //   return createPathfindingToLocationCommand(
  //       new Pose2d(location.x, location.y, endRot), constraints, endVelocity);
  // }

  // public static Command createPathfindingToLocationCommand(
  //     Pose2d target, PathConstraints constraints, double endVelocity) {
  //   return AutoBuilder.pathfindToPoseFlipped(target, constraints, endVelocity);
  // }
}
