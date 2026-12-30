package frc.robot.sharks;

import static frc.robot.sharks.sgl.Localizer.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.*;
import edu.wpi.first.wpilibj2.command.*;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.sharks.commands.swerve.DriveToPose;
import frc.robot.sharks.sgl.*;
import frc.robot.sharks.subsystems.swerve.control.SnapController;
import frc.robot.sharks.subsystems.swerve.control.HeadingController;
import frc.robot.sharks.subsystems.swerve.Drive;
import java.util.*;
import org.littletonrobotics.junction.Logger;

public final class RobotContainer {
  private final Drive drive = Drive.criarSwerve();
  private static final int DRIVER_PORT = 0;
  // Raw axes reported by the DualSense on the driver's Linux setup.
  private static final int AXIS_FORWARD = 1;
  private static final int AXIS_STRAFE = 0;
  private static final int AXIS_ROTATION = 3;
  private final CommandPS5Controller pad = new CommandPS5Controller(DRIVER_PORT);
  private final Localizer map = new Localizer();
  private final Scene scene = new Scene();
  private final Field2d field = new Field2d();
  private final FieldOverlay overlay = new FieldOverlay();
  private boolean searching;
  private final SendableChooser<Command> autos;
  private final SnapController snap = new SnapController();
  private final HeadingController heading = new HeadingController();
  private double nextFrame;
  private String status;
  private int target;
  private double elapsed;

  public RobotContainer() {
    SmartDashboard.putData("SGL/Campo", field);
    SmartDashboard.putBoolean("SGL/MostrarGabarito", true);
    SmartDashboard.putNumber("SGL/GiroInicialGraus", 115);
    reset();
    drive.setDefaultCommand(Commands.runEnd(this::manual, this::endManual, drive));
    Trigger enabled = new Trigger(this::connected);
    Trigger memory = enabled.and(pad.R1());
    Trigger camera = enabled.and(pad.L1());
    memory.whileTrue(seek(true));
    camera.and(memory.negate()).whileTrue(seek(false));
    enabled.and(pad.triangle()).onTrue(Commands.runOnce(this::reset, drive));
    enabled.and(pad.circle()).and(memory.negate()).onTrue(Commands.runOnce(scene::removeFirst));
    enabled.and(pad.cross()).onTrue(Commands.runOnce(drive::alternarModoLento));
    for (int i = 1; i <= 4; i++)
      NamedCommands.registerCommand("Corrigir Path " + i, new DriveToPose(drive, "Path " + i));
    NamedCommands.registerCommand("TrackGamepiece", seek(true));
    NamedCommands.registerCommand("SGL", seek(true));
    autos = AutoBuilder.isConfigured() ? AutoBuilder.buildAutoChooser() : new SendableChooser<>();
    autos.addOption("SGL | Memoria", trial(true, false));
    autos.addOption("SGL | So camera", trial(false, false));
    autos.addOption("SGL | Peca retirada", trial(true, true));
    SmartDashboard.putData("SGL/Autonomo", autos);
  }

  public void reset() {
    stop();
    snap.reset();
    heading.desativar();
    drive.setPose(new Pose2d(2, 4, new Rotation2d()));
    scene.reset();
    map.reset();
    overlay.reset();
    searching = false;
    double a = SmartDashboard.getNumber("SGL/GiroInicialGraus", 115);
    trialAngle = Double.isFinite(a) ? Math.copySign(MathUtil.clamp(Math.abs(a), 45, 150), a) : 115;
    nextFrame = 0;
    target = 0;
    elapsed = 0;
    status = "Pronto";
  }

  public void stop() {
    drive.stopImmediately();
    drive.limparAlvoAutonomo();
  }

  public Command autonomous() {
    Command selected = autos.getSelected();
    return selected != null ? selected : Commands.none();
  }

  private boolean connected() {
    return DriverStation.isTeleopEnabled()
        && DriverStation.isJoystickConnected(DRIVER_PORT)
        && DriverStation.getStickButtonCount(DRIVER_PORT) >= 6
        && DriverStation.getStickAxisCount(DRIVER_PORT) > AXIS_ROTATION;
  }

  private void endManual() {
    snap.reset();
    heading.desativar();
    drive.stop();
  }

  private void manual() {
    if (!connected()) {
      endManual();
      return;
    }
    double forward = -pad.getRawAxis(AXIS_FORWARD);
    double left = -pad.getRawAxis(AXIS_STRAFE);
    double turn = -pad.getRawAxis(AXIS_ROTATION);
    Translation2d velocity = snap.process(forward, left).times(drive.getVelocidadeMaximaAtual());
    double rotation = MathUtil.applyDeadband(turn, Constants.Swerve.DEADBAND_JOYSTICK);
    double omega =
        Math.copySign(rotation * rotation, rotation) * drive.getVelocidadeAngularMaximaAtual();
    if (rotation != 0 || velocity.getNorm() < 1e-6) {
      heading.desativar();
    } else {
      double yawRate = drive.getYawVelocityRadPerSec();
      if (!heading.estaAtivo() && Math.abs(yawRate) <= heading.getVelocityToleranceRadS())
        heading.segurarHeadingAtual(drive.getHeading(), yawRate);
      if (heading.estaAtivo()) omega = heading.calcular(drive.getHeading(), yawRate);
    }
    drive.runVelocity(
        ChassisSpeeds.fromFieldRelativeSpeeds(
            velocity.getX(), velocity.getY(), omega, drive.getRotation()));
  }

  private static Pose pose(Pose2d p) {
    return new Pose(new Point(p.getX(), p.getY()), p.getRotation().getRadians());
  }

  private static Pose2d marker(Point p) {
    return new Pose2d(p.x(), p.y(), new Rotation2d());
  }

  // The 3D field needs the height of the center of each gamepiece.
  private static Pose3d[] bolas3d(List<Pose2d> poses) {
    return poses.stream()
        .map(p -> new Pose3d(p.getX(), p.getY(), 0.075, new Rotation3d()))
        .toArray(Pose3d[]::new);
  }

  public void observe() {
    double now = Timer.getFPGATimestamp();
    if (now < nextFrame) return;
    nextFrame = now + .099;
    map.frame(now, pose(drive.getPose()), scene.camera(pose(drive.getSimulatedGroundTruthPose())));
    // Publish raw inputs even while an autonomous command owns the drivetrain.
    boolean teleopConnected = connected();
    SmartDashboard.putNumber("SGL/Controller/Forward", teleopConnected ? -pad.getRawAxis(AXIS_FORWARD) : 0);
    SmartDashboard.putNumber("SGL/Controller/Strafe", teleopConnected ? -pad.getRawAxis(AXIS_STRAFE) : 0);
    SmartDashboard.putNumber("SGL/Controller/Rotation", teleopConnected ? -pad.getRawAxis(AXIS_ROTATION) : 0);
    var all = map.tracks();
    var seen = all.stream().filter(map::visible).map(t -> marker(t.p())).toList();
    var memory = all.stream().filter(t -> !map.visible(t)).map(t -> marker(t.p())).toList();
    Pose2d robotPose = drive.getPose();
    field.setRobotPose(robotPose);
    field.getObject("Visiveis").setPoses(seen);
    field.getObject("Memoria").setPoses(memory);
    List<Pose2d> truth =
        SmartDashboard.getBoolean("SGL/MostrarGabarito", true)
            ? scene.truth().stream().map(RobotContainer::marker).toList()
            : List.of();
    Track t = map.get(target);
    List<Pose2d> selected = t == null ? List.of() : List.of(marker(t.p()));
    field.getObject("Gabarito").setPoses(truth);
    field.getObject("Alvo").setPoses(selected);
    // Only the active command gets a bearing line. Keep the legacy target marker for replay.
    Track activeTarget = searching ? t : null;
    publish2d("CameraFOV", FieldOverlay.cameraOutline(robotPose));
    publish2d("RobotTrail", overlay.updateTrail(robotPose));
    publish2d("MemoryHigh", all.stream()
        .filter(item -> !map.visible(item) && item.confidence(now) >= 0.5)
        .map(item -> marker(item.p())).toList());
    publish2d("MemoryLow", all.stream()
        .filter(item -> !map.visible(item) && item.confidence(now) < 0.5)
        .map(item -> marker(item.p())).toList());
    publish2d("TargetBearing", FieldOverlay.targetBearing(robotPose, activeTarget));
    publish2d("ActiveTarget", activeTarget == null ? List.of() : List.of(marker(activeTarget.p())));
    Logger.recordOutput("SGL/2D/Robot", robotPose);
    Logger.recordOutput("SGL/2D/TargetLocked", activeTarget != null);
    Logger.recordOutput("SGL/2D/TargetConfidence", activeTarget == null ? 0 : activeTarget.confidence(now));
    Logger.recordOutput("SGL/2D/TargetDistance_m", activeTarget == null ? -1 : pose(robotPose).p().distance(activeTarget.p()));
    Logger.recordOutput("SGL/2D/TargetAge_s", activeTarget == null ? -1 : now - activeTarget.seen());
    Logger.recordOutput("SGL/Visiveis3D", bolas3d(seen));
    Logger.recordOutput("SGL/Memoria3D", bolas3d(memory));
    Logger.recordOutput("SGL/Alvo3D", bolas3d(selected));
    Logger.recordOutput("SGL/Gabarito3D", bolas3d(truth));
    SmartDashboard.putBoolean("SGL/ModoLento", drive.isModoLentoAtivo());
    SmartDashboard.putString("SGL/Estado", status);
    SmartDashboard.putNumber("SGL/AlvoID", target);
    SmartDashboard.putNumber("SGL/Visiveis", seen.size());
    SmartDashboard.putNumber("SGL/Memoria", memory.size());
    SmartDashboard.putNumber("SGL/TempoBusca_s", elapsed);
    SmartDashboard.putBoolean("SGL/ControleTeleop", connected());
    double[] tracks =
        all.stream()
            .flatMapToDouble(
                item ->
                    java.util.stream.DoubleStream.of(
                        item.id(),
                        item.p().x(),
                        item.p().y(),
                        item.confidence(now),
                        now - item.seen(),
                        map.visible(item) ? 1 : 0))
            .toArray();
    SmartDashboard.putNumberArray("SGL/Mapa", tracks);
    Logger.recordOutput("SGL/Mapa", tracks);
    Logger.recordOutput("SGL/Estado", status);
    Logger.recordOutput("SGL/TempoBusca_s", elapsed);
    Logger.recordOutput("SGL/Alvo", selected.toArray(Pose2d[]::new));
    Logger.recordOutput("SGL/Gabarito", truth.toArray(Pose2d[]::new));
    Logger.recordOutput("SGL/Visiveis", seen.toArray(Pose2d[]::new));
    Logger.recordOutput("SGL/Memoria", memory.toArray(Pose2d[]::new));
  }

  private void publish2d(String name, List<Pose2d> poses) {
    field.getObject(name).setPoses(poses);
    Logger.recordOutput("SGL/2D/" + name, poses.toArray(Pose2d[]::new));
  }

  private Command seek(boolean memory) {
    return new Command() {
      private final Search search = new Search();
      private double start;
      private boolean done;

      {
        addRequirements(drive);
      }

      @Override
      public void initialize() {
        start = Timer.getFPGATimestamp();
        search.begin(start, memory);
        done = false;
        searching = true;
        target = 0;
        elapsed = 0;
      }

      @Override
      public void execute() {
        double now = Timer.getFPGATimestamp();
        Search.Output out = search.update(map, pose(drive.getPose()), now);
        target = search.id();
        elapsed = now - start;
        status = out.phase();
        done = out.done();
        drive.runVelocity(new ChassisSpeeds(out.forward(), 0, out.omega()));
      }

      @Override
      public boolean isFinished() {
        return done;
      }

      @Override
      public void end(boolean interrupted) {
        drive.stopImmediately();
        searching = false;
        if (interrupted) status = "Cancelado";
      }
    };
  }

  private double trialAngle;

  private Command trial(boolean memory, boolean remove) {
    return Commands.sequence(
        Commands.waitSeconds(.6),
        Commands.runEnd(
                () -> drive.runVelocity(new ChassisSpeeds(0, 0, Math.copySign(1.7, trialAngle))),
                drive::stopImmediately,
                drive)
            .until(
                () -> Math.abs(drive.getPose().getRotation().getDegrees()) >= Math.abs(trialAngle))
            .withTimeout(2.5),
        Commands.waitSeconds(.35),
        Commands.runOnce(
            () -> {
              if (remove) scene.removeFirst();
            }),
        seek(memory));
  }
}
