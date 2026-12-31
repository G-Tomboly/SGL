package frc.robot.sharks.sgl;

/** Small, dependency-free geometry layer. Coordinates are always meters and radians. */
public final class SglGeometry {
  private SglGeometry() {}

  public record Point(double x, double y) {
    public boolean finite() { return Double.isFinite(x) && Double.isFinite(y); }
    public double distance(Point other) { return Math.hypot(x - other.x, y - other.y); }
  }

  public record Pose(Point point, double yaw) {
    public boolean finite() { return point != null && point.finite() && Double.isFinite(yaw); }
    public double bearing(Point target) {
      return wrap(Math.atan2(target.y() - point.y(), target.x() - point.x()) - yaw);
    }
    public Pose camera(SglConfig.Camera mount) {
      return new Pose(new Point(
          point.x() + mount.x() * Math.cos(yaw) - mount.y() * Math.sin(yaw),
          point.y() + mount.x() * Math.sin(yaw) + mount.y() * Math.cos(yaw)),
          wrap(yaw + mount.yaw()));
    }
    public Point project(double range, double bearing) {
      return new Point(point.x() + range * Math.cos(yaw + bearing),
          point.y() + range * Math.sin(yaw + bearing));
    }
  }

  /** A bearing is left-positive. Missing range means alignment only. */
  public record Detection(double bearing, double range, double area) {
    public boolean valid() {
      return Double.isFinite(bearing) && Math.abs(bearing) <= SglConfig.HALF_FOV_RAD
          && Double.isFinite(area) && area > 0 && area <= 100;
    }
    public boolean hasRange() {
      return Double.isFinite(range) && range > 0 && range <= SglConfig.MAX_RANGE_M;
    }
  }

  public static double wrap(double radians) {
    return Math.atan2(Math.sin(radians), Math.cos(radians));
  }

  /**
   * Projects the center ray onto a horizontal plane through the piece center. Limelight tx is
   * right-positive, ty is up-positive. Do not infer a distance when the ray misses the plane.
   */
  public static Detection fromAngles(double txDeg, double tyDeg, double area,
      SglConfig.Camera camera, boolean calibrated) {
    double tx = Math.toRadians(txDeg);
    double ty = Math.toRadians(tyDeg);
    if (!Double.isFinite(tx) || Math.abs(tx) >= Math.PI / 2)
      return new Detection(Double.NaN, Double.NaN, area);
    if (!calibrated || !Double.isFinite(ty) || Math.abs(ty) >= Math.PI / 2) {
      return new Detection(-tx, Double.NaN, area);
    }
    double x = Math.cos(camera.depression()) + Math.sin(camera.depression()) * Math.tan(ty);
    double y = -Math.tan(tx);
    double z = -Math.sin(camera.depression()) + Math.cos(camera.depression()) * Math.tan(ty);
    double height = camera.height() - camera.pieceCenterHeight();
    double range = z < -0.02 && x > 0 && height > 0
        ? height / -z * Math.hypot(x, y) : Double.NaN;
    return new Detection(Math.atan2(y, x), range, area);
  }
}
