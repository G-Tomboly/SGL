package frc.robot.sharks.sgl;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.sharks.Constants;
import frc.robot.sharks.telemetry.AdvantageScopeView;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.vision.Vision;
import frc.robot.sharks.sgl.SglGeometry.*;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/** Lifecycle and telemetry for SGL. Only the acquisition command owns drivetrain motion. */
public final class GamepieceLocalization extends SubsystemBase {
  private final Drive drive;
  private final Vision vision;
  private final GamepieceIO io;
  private final SglConfig.Camera mount;
  private final GamepieceIOInputsAutoLogged inputs = new GamepieceIOInputsAutoLogged();
  private final GamepieceMemory memory;
  private final Field2d field = new Field2d();
  private final AdvantageScopeView scopeView = new AdvantageScopeView();
  private String searchPhase = "IDLE";
  private int searchId;
  private double searchElapsed;
  private List<Detection> live = List.of();
  private double capture = -1;
  private double resetAt = -1;
  private long poseRevision = -1;
  private long simulationRevision = -1;
  private final boolean sharedCamera;
  private final java.util.ArrayDeque<Pose2d> trail = new java.util.ArrayDeque<>();

  public GamepieceLocalization(Drive drive, Vision vision) {
    this.drive = drive;
    this.vision = vision;
    var layout = AprilTagFieldLayout.loadField(Constants.Vision.CAMPO);
    memory = new GamepieceMemory(layout.getFieldLength(), layout.getFieldWidth());
    boolean simulation = Constants.MODO_ATUAL == Constants.Mode.SIM;
    mount = simulation ? SglConfig.SIM_CAMERA : SglConfig.REAL_CAMERA;
    sharedCamera = Constants.MODO_ATUAL == Constants.Mode.REAL && !SglConfig.USE_DEDICATED_CAMERA;
    io = switch (Constants.MODO_ATUAL) {
      case SIM -> new GamepieceIOSim(drive.getSimulationWorld());
      case REAL -> new GamepieceIOReal(sharedCamera ? Constants.Vision.NOME_LIMELIGHT
          : SglConfig.DEDICATED_CAMERA_NAME, !sharedCamera);
      case REPLAY -> new GamepieceIO() {};
    };
    SmartDashboard.putData("SGL/Campo", field);
    SmartDashboard.putBoolean("SGL/Calibrated", simulation || SglConfig.REAL_CALIBRATED);
  }

  @Override
  public void periodic() {
    double now = Timer.getFPGATimestamp();
    long currentSimRevision = Constants.MODO_ATUAL == Constants.Mode.SIM
        ? drive.getSimulationWorld().resetRevision() : -1;
    if (poseRevision != drive.getPoseRevision() || simulationRevision != currentSimRevision) {
      poseRevision = drive.getPoseRevision();
      simulationRevision = currentSimRevision;
      resetMemory();
    }
    io.updateInputs(inputs);
    Logger.processInputs("SGL/Camera", inputs);
    double timestamp = inputs.captureTimestamp;
    if (!Double.isFinite(timestamp) || timestamp <= resetAt || timestamp > now
        || now - timestamp > SglConfig.FRAME_MAX_AGE_S || !drive.isFieldHeadingAvailable()) {
      live = List.of();
      capture = -1;
    } else if (timestamp > capture) {
      capture = timestamp;
      live = decode(inputs.detections);
      // Projection uses capture-time odometry; never substitute today's robot pose.
      drive.getPoseAtTimestamp(capture).ifPresent(p ->
          memory.observe(capture, toPose(p).camera(mount), live));
    }
    memory.expire(now);
    publish(now);
  }

  public void beginTracking() {
    if (sharedCamera) {
      vision.enableGamepieceTracking();
      live = List.of();
      capture = -1;
    }
  }

  public void endTracking() {
    if (sharedCamera) {
      vision.disableGamepieceTracking();
      live = List.of();
      capture = -1;
    }
  }

  public GamepieceMemory memory() { return memory; }
  public List<Detection> live() { return live; }
  public double captureTimestamp() { return capture; }
  public Pose cameraPose() { return toPose(drive.getPose()).camera(mount); }
  public double cameraYaw() { return mount.yaw(); }

  public void resetMemory() {
    memory.clear();
    trail.clear();
    searchId = 0;
    searchPhase = "IDLE";
    searchElapsed = 0;
    live = List.of();
    capture = -1;
    resetAt = Timer.getFPGATimestamp();
  }

  public void removeSimPiece() {
    if (io instanceof GamepieceIOSim simulated) simulated.removeFirst();
  }

  public void resetSimScene() {
    if (io instanceof GamepieceIOSim simulated) simulated.resetScene();
    resetMemory();
  }

  public void resetSimExerciseScene() {
    if (io instanceof GamepieceIOSim simulated) simulated.resetExerciseScene();
    resetMemory();
  }

  public void resetSimCompetitionScene() {
    if (io instanceof GamepieceIOSim simulated) simulated.resetCompetitionScene();
    resetMemory();
  }

  private static List<Detection> decode(double[] packet) {
    if (packet == null || packet.length % 3 != 0) return List.of();
    List<Detection> result = new ArrayList<>();
    for (int i = 0; i < packet.length; i += 3) {
      var detection = new Detection(packet[i], packet[i + 1], packet[i + 2]);
      if (detection.valid()) result.add(detection);
    }
    return List.copyOf(result);
  }

  private static Pose toPose(Pose2d p) {
    return new Pose(new Point(p.getX(), p.getY()), p.getRotation().getRadians());
  }

  private static Pose2d marker(Point p) { return new Pose2d(p.x(), p.y(), new Rotation2d()); }

  private void publish(double now) {
    var tracks = memory.tracks();
    var visible = tracks.stream().filter(t -> memory.visible(t, now) && capture >= 0)
        .map(t -> marker(t.point())).toList();
    var remembered = tracks.stream().filter(t -> !memory.visible(t, now) || capture < 0)
        .map(t -> marker(t.point())).toList();
    Pose2d robot = drive.getPose();
    field.setRobotPose(robot);
    if (trail.isEmpty() || trail.peekLast().getTranslation().getDistance(robot.getTranslation()) >= 0.05) {
      trail.addLast(robot);
      if (trail.size() > 120) trail.removeFirst();
    }
    var camera = cameraPose();
    List<Pose2d> fov = new ArrayList<>();
    fov.add(marker(camera.point()));
    for (int i = 0; i <= 24; i++) {
      double angle = -SglConfig.HALF_FOV_RAD + 2 * SglConfig.HALF_FOV_RAD * i / 24;
      fov.add(marker(camera.project(SglConfig.MAX_RANGE_M, angle)));
    }
    fov.add(marker(camera.point()));
    publish2d("CameraFOV", fov);
    publish2d("RobotTrail", List.copyOf(trail));
    publish2d("MemoryHigh", tracks.stream().filter(t -> (!memory.visible(t, now) || capture < 0)
        && t.confidence(now) >= 0.5).map(t -> marker(t.point())).toList());
    publish2d("MemoryLow", tracks.stream().filter(t -> (!memory.visible(t, now) || capture < 0)
        && t.confidence(now) < 0.5).map(t -> marker(t.point())).toList());
    field.getObject("Visiveis").setPoses(visible);
    field.getObject("Memoria").setPoses(remembered);
    Logger.recordOutput("SGL/2D/Robot", drive.getPose());
    Logger.recordOutput("SGL/2D/Visiveis", visible.toArray(Pose2d[]::new));
    Logger.recordOutput("SGL/2D/Memoria", remembered.toArray(Pose2d[]::new));
    double[] map = tracks.stream().flatMapToDouble(t -> java.util.stream.DoubleStream.of(
        t.id(), t.point().x(), t.point().y(), t.confidence(now), now - t.lastSeen(),
        memory.visible(t, now) && capture >= 0 ? 1 : 0)).toArray();
    SmartDashboard.putNumberArray("SGL/Mapa", map);
    Logger.recordOutput("SGL/Mapa", map);
    SmartDashboard.putNumber("SGL/Visiveis", live.size());
    SmartDashboard.putNumber("SGL/Memoria", remembered.size());
    SmartDashboard.putBoolean("SGL/CameraFresh", capture >= 0);
    scopeView.publishSgl(visible, remembered, fov, List.copyOf(trail), now, live.size(), capture >= 0);
    // Publish from the periodic loop even when the acquisition command has never run.
    // A removed/expired memory cannot leave an old red target behind in the new view.
    var selected = searchId == 0 ? null : memory.get(searchId);
    List<Pose2d> targetPoses = selected == null ? List.of() : List.of(marker(selected.point()));
    List<Pose2d> bearing = selected == null ? List.of()
        : List.of(marker(camera.point()), marker(selected.point()));
    scopeView.publishSearch(targetPoses, bearing, searchPhase, selected == null ? 0 : searchId,
        searchElapsed, selected == null ? 0 : selected.confidence(now), now);
  }

  private void publish2d(String label, List<Pose2d> poses) {
    field.getObject(label).setPoses(poses);
    Logger.recordOutput("SGL/2D/" + label, poses.toArray(Pose2d[]::new));
  }

  public void publishSearch(GamepieceSearch.Output output, double elapsed) {
    searchPhase = output.phase().name();
    searchId = output.targetId();
    searchElapsed = elapsed;
    SmartDashboard.putString("SGL/Estado", output.phase().name());
    SmartDashboard.putNumber("SGL/AlvoID", output.targetId());
    SmartDashboard.putNumber("SGL/TempoBusca_s", elapsed);
    Logger.recordOutput("SGL/Estado", output.phase().name());
    SmartDashboard.putString("Gamepiece/Estado", output.phase().name());
    SmartDashboard.putBoolean("Gamepiece/TemAlvo", !live.isEmpty());
    Logger.recordOutput("SGL/AlvoID", output.targetId());
    Logger.recordOutput("SGL/TempoBusca_s", elapsed);
    var target = memory.get(output.targetId());
    var point = target == null ? new Pose2d[0] : new Pose2d[] {marker(target.point())};
    field.getObject("Alvo").setPoses(java.util.Arrays.asList(point));
    Logger.recordOutput("SGL/2D/Alvo", point);
    publish2d("TargetBearing", target == null ? List.of()
        : List.of(marker(cameraPose().point()), marker(target.point())));
    Logger.recordOutput("SGL/TargetConfidence", target == null ? 0
        : target.confidence(Timer.getFPGATimestamp()));
  }

  public void endSearch(boolean interrupted) {
    searchId = 0;
    if (interrupted) searchPhase = "INTERRUPTED";
    field.getObject("Alvo").setPoses(List.of());
    publish2d("TargetBearing", List.of());
    SmartDashboard.putNumber("SGL/AlvoID", 0);
    Logger.recordOutput("SGL/AlvoID", 0);
    Logger.recordOutput("SGL/2D/Alvo", new Pose2d[0]);
    if (interrupted) {
      SmartDashboard.putString("SGL/Estado", "INTERRUPTED");
      Logger.recordOutput("SGL/Estado", "INTERRUPTED");
    }
  }
}
