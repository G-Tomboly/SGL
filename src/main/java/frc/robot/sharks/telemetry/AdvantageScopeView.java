package frc.robot.sharks.telemetry;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;
import edu.wpi.first.networktables.NetworkTableInstance;

/**
 * Curated, read-only telemetry for the team's dashboard. Live signals are published
 * directly under /Inserir and mirrored to AdvantageKit/RealOutputs/Inserir for log playback.
 * Nothing in this class feeds back into robot control or the localization estimator.
 */
public final class AdvantageScopeView implements AutoCloseable {
  private static final String FIELD = "Inserir/2D/";
  private static final String GRAPH = "Inserir/Graficos/";
  private static final int TRAINING_SLOTS = 6;
  private final ScopeOutput output;

  public AdvantageScopeView() { this(NetworkTableInstance.getDefault()); }
  AdvantageScopeView(NetworkTableInstance instance) { output = new ScopeOutput(instance); }

  @Override public void close() { output.close(); }

  // The 2026 MapleSim fuel collider has a 7.5 cm radius. SGL rings are deliberately
  // larger to distinguish uncertain camera estimates from the physical piece.
  static final double FUEL_RADIUS_M = 0.075;
  static final double VISIBLE_RADIUS_M = 0.13;
  static final double MEMORY_RADIUS_M = 0.19;
  static final double TARGET_RADIUS_M = 0.25;

  private final CircleOverlay fuel = new CircleOverlay(
      FIELD + "Fuels/Circulos", FUEL_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay visible = new CircleOverlay(
      FIELD + "SGL/Visiveis/Circulos", VISIBLE_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay memory = new CircleOverlay(
      FIELD + "SGL/Memoria/Circulos", MEMORY_RADIUS_M, TRAINING_SLOTS);
  private final CircleOverlay target = new CircleOverlay(
      FIELD + "SGL/Alvo/Circulo", TARGET_RADIUS_M, 1);

  public void publishDrive(Pose2d estimate, ChassisSpeeds speed,
      List<Pose2d> path, List<Pose2d> pathTarget) {
    output.put("Inserir/Status/Publicacao", "Sharks 2027 - NT direto");
    output.put(FIELD + "Robo/Odometria", estimate);
    output.put(FIELD + "Autonomo/Trajetoria", path.toArray(Pose2d[]::new));
    output.put(FIELD + "Autonomo/PoseAlvo", pathTarget.toArray(Pose2d[]::new));
    output.put(GRAPH + "Drive/Velocidade_mps",
        Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond));
    output.put(GRAPH + "Drive/VelocidadeAngular_rad_s", speed.omegaRadiansPerSecond);
  }

  public void publishPhysics(Pose2d truth, Pose2d estimate, List<Pose2d> centers,
      String scene, double now) {
    output.put(FIELD + "Robo/Fisico", truth);
    output.put(FIELD + "Fuels/Centros", centers.toArray(Pose2d[]::new));
    output.put(GRAPH + "Simulacao/QuantidadeFuels", centers.size());
    output.put(GRAPH + "Simulacao/ErroPose_m",
        estimate.getTranslation().getDistance(truth.getTranslation()));
    output.put(GRAPH + "Simulacao/Cena", scene);
    fuel.publish(centers, now, output::put);
  }

  public void publishSgl(List<Pose2d> seen, List<Pose2d> remembered, List<Pose2d> fov,
      List<Pose2d> trail, double now, int detectionCount, boolean cameraFresh) {
    output.put(FIELD + "SGL/CameraFOV", fov.toArray(Pose2d[]::new));
    output.put(FIELD + "SGL/Rastro", trail.toArray(Pose2d[]::new));
    output.put(FIELD + "SGL/Visiveis/Centros", seen.toArray(Pose2d[]::new));
    output.put(FIELD + "SGL/Memoria/Centros", remembered.toArray(Pose2d[]::new));
    output.put(GRAPH + "SGL/Visiveis", seen.size());
    output.put(GRAPH + "SGL/Deteccoes", detectionCount);
    output.put(GRAPH + "SGL/Memoria", remembered.size());
    output.put(GRAPH + "SGL/CameraFresh", cameraFresh);
    visible.publish(seen, now, output::put);
    memory.publish(remembered, now, output::put);
  }

  /** A target circle exists only while a field-positioned memory target exists. */
  public void publishSearch(List<Pose2d> targetPoses, List<Pose2d> bearing, String phase,
      int targetId, double elapsed, double confidence, double now) {
    output.put(FIELD + "SGL/Alvo/Centro", targetPoses.toArray(Pose2d[]::new));
    output.put(FIELD + "SGL/Alvo/Direcao", bearing.toArray(Pose2d[]::new));
    target.publish(targetPoses, now, output::put);
    output.put(GRAPH + "SGL/Estado", phase);
    output.put(GRAPH + "SGL/AlvoID", targetId);
    output.put(GRAPH + "SGL/TempoBusca_s", elapsed);
    output.put(GRAPH + "SGL/ConfiancaAlvo", confidence);
  }
}
