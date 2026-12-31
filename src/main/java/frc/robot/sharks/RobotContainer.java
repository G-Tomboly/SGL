package frc.robot.sharks;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.TunablePID;
import frc.robot.TunablePIDConstants;
import frc.robot.sharks.autonomous.AutonomousManager;
import frc.robot.sharks.commands.swerve.SwerveCommands;
import frc.robot.sharks.commands.swerve.TrackGamepiece;
import frc.robot.sharks.controls.DriverControls;
import frc.robot.sharks.sgl.GamepieceLocalization;
import frc.robot.sharks.simulation.RobotComponents;
import frc.robot.sharks.subsystems.swerve.Drive;
import frc.robot.sharks.subsystems.swerve.control.HeadingController;
import frc.robot.sharks.subsystems.vision.Vision;
import frc.robot.sharks.subsystems.vision.VisionIO;
import frc.robot.sharks.subsystems.vision.VisionIOReal;
import frc.robot.sharks.subsystems.vision.VisionIOSim;

/**
 * Wiring for the robot. Controllers and subsystems are constructed once; movement belongs to
 * commands, sensor acquisition belongs to IO, and autonomous registration belongs to its manager.
 */
public final class RobotContainer {
  private final Drive drive = Drive.criarSwerve();
  private final Vision vision = new Vision(drive, switch (Constants.MODO_ATUAL) {
    case REAL -> new VisionIOReal();
    case SIM -> new VisionIOSim(drive.getSimulationWorld());
    case REPLAY -> new VisionIO() {};
  });
  private final GamepieceLocalization localization = new GamepieceLocalization(drive, vision);
  private final DriverControls controls = new DriverControls();
  private final HeadingController heading = new HeadingController();
  private final AutonomousManager autonomous;
  private final PIDController tagPid = TunablePIDConstants.APRILTAG_ALIGN.novoPIDController();
  private final TunablePID.Tracker tagGains = TunablePIDConstants.APRILTAG_ALIGN.tracker();
  private boolean headingHold;

  public RobotContainer() {
    configureDrive();
    configureDriverBindings();
    configureSimulationBindings();
    configureDiagnostics();
    autonomous = new AutonomousManager(drive, vision, localization);
  }

  private void configureDrive() {
    drive.setHeadingCorrectionListener(correction -> {
      if (DriverStation.isTeleopEnabled()) {
        heading.aplicarCorrecaoReferencia(correction, drive.getHeading(),
            drive.getYawVelocityRadPerSec());
      }
    });
    vision.setRelocalizationPermission(this::safeNeutral);
    Command manual = SwerveCommands.movimentacaoDrive(drive, heading, controls::forward,
        controls::strafe, controls::rotation, () -> headingHold);
    manual.setName("SwerveTeleop");
    drive.setDefaultCommand(manual);
  }

  private void configureDriverBindings() {
    var pad = controls.pad();
    Trigger teleop = new Trigger(() -> DriverStation.isTeleopEnabled() && controls.connected());
    teleop.and(pad.options()).and(controls::neutral).onTrue(Commands.runOnce(this::zeroDriverHeading));
    teleop.and(pad.cross()).onTrue(Commands.runOnce(drive::alternarModoLento));
    teleop.and(pad.R3()).onTrue(Commands.runOnce(() -> headingHold = !headingHold));
    teleop.negate().onTrue(Commands.runOnce(this::releaseHeading).ignoringDisable(true));
    teleop.and(pad.create()).onTrue(Commands.runOnce(() -> drive.rearmSafety(safeNeutral())));

    teleop.and(pad.triangle()).and(controls::neutral)
        .whileTrue(Commands.runEnd(drive::xLock, drive::stopImmediately, drive));
    teleop.and(pad.L3()).and(pad.triangle().negate()).and(controls::neutral)
        .whileTrue(Commands.runEnd(this::alignAprilTag, this::endAprilTagAlignment, drive, vision)
            .withTimeout(3.0));

    // Let the driver override assisted motion with either stick. R1 is the same in SIM and REAL.
    teleop.and(pad.R1()).and(pad.L1().negate()).and(pad.triangle().negate())
        .and(pad.L3().negate()).and(() -> !controls.manualMovementRequested())
        .whileTrue(Commands.runOnce(this::releaseHeading)
            .andThen(new TrackGamepiece(drive, vision, localization, false, true)));

    Trigger relocalize = new Trigger(() -> Constants.MODO_ATUAL == Constants.Mode.REAL
        && controls.connected() && Vision.isRelocalizationModeAllowed() && safeNeutral());
    relocalize.and(pad.L1()).and(pad.R1().negate())
        .onTrue(Commands.runOnce(vision::requestRelocalization).ignoringDisable(true));
  }

  private void configureSimulationBindings() {
    if (Constants.MODO_ATUAL != Constants.Mode.SIM) return;
    // Dashboard controls only exist in SIM; no field manipulation code on REAL.
    SmartDashboard.putData("Simulation/Training Field",
        Commands.runOnce(localization::resetSimScene, localization).ignoringDisable(true));
    SmartDashboard.putData("Simulation/REBUILT Field",
        Commands.runOnce(localization::resetSimCompetitionScene, localization).ignoringDisable(true));
    var pad = controls.pad();
    Trigger sim = new Trigger(() -> DriverStation.isTeleopEnabled() && controls.connected());
    sim.and(pad.circle()).and(pad.R1().negate())
        .onTrue(Commands.runOnce(localization::removeSimPiece));
    sim.and(() -> controls.hasOptionalButton(14)).and(pad.touchpad()).and(controls::neutral)
        .onTrue(Commands.runOnce(localization::resetSimScene));
    sim.and(pad.povDown()).onTrue(Commands.runOnce(
        () -> RobotComponents.selecionarPresetElevador(RobotState.PresetElevador.L1)));
    sim.and(pad.povLeft()).onTrue(Commands.runOnce(
        () -> RobotComponents.selecionarPresetElevador(RobotState.PresetElevador.L2)));
    sim.and(pad.povRight()).onTrue(Commands.runOnce(
        () -> RobotComponents.selecionarPresetElevador(RobotState.PresetElevador.L3)));
    sim.and(pad.povUp()).onTrue(Commands.runOnce(
        () -> RobotComponents.selecionarPresetElevador(RobotState.PresetElevador.L4)));
  }

  private void configureDiagnostics() {
    drive.setSysIdDeadman(() -> controls.neutral() && controls.pad().getHID().getL1Button()
        && controls.pad().getHID().getR1Button());
    SmartDashboard.putData("SysId/QuasistaticForward", drive.sysId(false, SysIdRoutine.Direction.kForward));
    SmartDashboard.putData("SysId/QuasistaticReverse", drive.sysId(false, SysIdRoutine.Direction.kReverse));
    SmartDashboard.putData("SysId/DynamicForward", drive.sysId(true, SysIdRoutine.Direction.kForward));
    SmartDashboard.putData("SysId/DynamicReverse", drive.sysId(true, SysIdRoutine.Direction.kReverse));
  }

  private boolean safeNeutral() {
    var pad = controls.pad();
    return controls.neutral() && !pad.getHID().getTriangleButton()
        && !pad.getHID().getL3Button() && !pad.getHID().getR1Button();
  }

  private void alignAprilTag() {
    if (tagGains.changed()) TunablePIDConstants.APRILTAG_ALIGN.applyTo(tagPid);
    if (!vision.hasFreshAprilTag()) {
      endAprilTagAlignment();
      return;
    }
    double omega = MathUtil.clamp(tagPid.calculate(vision.getTx(), OffsetsConstants.Limelight.TX_ALVO_GRAUS),
        -Constants.Seguranca.ALINHAMENTO_MAX_RAD_S, Constants.Seguranca.ALINHAMENTO_MAX_RAD_S);
    drive.rotateInPlace(omega);
  }

  private void endAprilTagAlignment() {
    tagPid.reset();
    drive.stopImmediately();
  }

  private void releaseHeading() {
    headingHold = false;
    heading.desativar();
  }

  private void zeroDriverHeading() {
    drive.zeroHeading();
    releaseHeading();
  }

  /** Called once per robot loop after the scheduler. */
  public void atualizarRearmeSeguranca() {
    SmartDashboard.putBoolean("Vision/LBPressed", controls.connected() && controls.pad().getHID().getL1Button());
    SmartDashboard.putBoolean("Vision/RBPressed", controls.connected() && controls.pad().getHID().getR1Button());
    SmartDashboard.putBoolean("Vision/SticksNeutral", controls.neutral());
    SmartDashboard.putBoolean("Vision/LBModeAllowed", Vision.isRelocalizationModeAllowed());
    drive.autoRearmSafety(safeNeutral());
  }

  public void advanceSimulation() { drive.advanceSimulation(); }

  public boolean isDriveSafetyBlocked() { return drive.isSafetyBlocked(); }

  /** Simulation-only mechanism visualization, not physical motor output. */
  public void atualizarPosesPeloControle() {
    if (Constants.MODO_ATUAL != Constants.Mode.SIM) return;
    var pad = controls.pad();
    boolean enabled = DriverStation.isTeleopEnabled() && controls.connected();
    RobotComponents.atualizarPeloControle(enabled && pad.getHID().getR2Button(),
        enabled && pad.getHID().getL2Button(), enabled && pad.getHID().getSquareButton(), enabled && controls.hasOptionalButton(13) && pad.getHID().getPSButton());
  }

  public void aoIniciarAutonomo() {
    drive.clearCorrectionTarget();
    releaseHeading();
    localization.resetMemory();
  }

  public Command getAutonomousCommand() { return autonomous.selected(); }

  public void aoFinalizarAutonomo() {
    drive.stopImmediately();
    drive.limparAlvoAutonomo();
    releaseHeading();
  }
}
