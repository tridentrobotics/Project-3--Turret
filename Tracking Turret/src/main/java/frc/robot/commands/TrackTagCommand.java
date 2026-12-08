// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.TrackingConstants;
import frc.robot.Constants.TurretConstants;
import frc.robot.subsystems.TurretSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import java.util.OptionalDouble;

/**
 * Rotates the turret to drive the AprilTag's yaw (as seen by the turret-mounted camera) to zero.
 * Because the camera rides on the turret, the yaw reading is directly the pointing error.
 */
public class TrackTagCommand extends Command {
  private final TurretSubsystem m_turret;
  private final VisionSubsystem m_vision;
  private final PIDController m_pid =
      new PIDController(TrackingConstants.kP, TrackingConstants.kI, TrackingConstants.kD);

  /** True while centered and holding still, until the error exceeds the re-engage band. */
  private boolean m_holding = false;

  /** Time the turret last stopped on the tag, for the settle wait. */
  private double m_holdStartSeconds = 0.0;

  /** Yaw error from the last loop the turret was driving toward the tag, or NaN if none. */
  private double m_lastError = Double.NaN;

  /**
   * True while wrapping around: after hitting a limit switch, the turret spins quickly the other
   * way (up to ~360 degrees) to find the tag from the other side, since it can't go past the limit.
   */
  private boolean m_wrapping = false;

  /** Wrap direction: -1 = left (away from the forward switch), +1 = right. */
  private double m_wrapDirection = 0.0;

  /**
   * True once the tag has dropped out of view during the current wrap. The tag is still in view
   * right after leaving the switch, so it only counts as found again after being lost first.
   */
  private boolean m_tagLostDuringWrap = false;

  /**
   * True after a wrap reached the far switch without finding the tag (the whole range was swept).
   * Until a tag is seen again, switches just reverse the slow search instead of wrapping again.
   */
  private boolean m_sweptWithoutTag = false;

  /** Camera frame count last checked by checkCameraStall, so each frame is judged once. */
  private long m_lastStallFrame = -1;

  /** New camera frames in a row, while driving toward the tag, that showed it not sliding. */
  private int m_stillFrames = 0;

  public TrackTagCommand(TurretSubsystem turret, VisionSubsystem vision) {
    m_turret = turret;
    m_vision = vision;
    // Only the turret is required; the vision subsystem is read-only.
    addRequirements(turret);
  }

  @Override
  public void initialize() {
    m_pid.reset();
    m_holding = false;
    m_lastError = Double.NaN;
    m_wrapping = false;
    m_sweptWithoutTag = false;
    m_stillFrames = 0;
  }

  @Override
  public void execute() {
    OptionalDouble yaw = m_vision.getYawDegrees();
    // Which way the turret can't go because it's at an end of travel (limit switch or stall). A
    // stall (not turning even though it's being driven) is treated exactly like a switch press, in
    // every mode. The turret subsystem detects it from the motor current; while tracking, the
    // camera also detects it (see checkCameraStall).
    double blocked = m_turret.getBlockedDirection();
    if (yaw.isPresent()) {
      m_sweptWithoutTag = false;
    }

    if (m_wrapping) {
      if (yaw.isEmpty()) {
        m_tagLostDuringWrap = true;
      }
      boolean reachedFarSwitch = blocked == m_wrapDirection;
      if (reachedFarSwitch) {
        // Swept the whole range without finding the tag: fall back to a slow search.
        m_wrapping = false;
        m_sweptWithoutTag = yaw.isEmpty();
        m_vision.setSearchDirection(-m_wrapDirection);
      } else if (yaw.isPresent() && m_tagLostDuringWrap) {
        // Found the tag on the other side: resume normal tracking below.
        m_wrapping = false;
      } else {
        showState("Wrapping", 0.0);
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
    } else if (blocked != 0.0 && wantedDirection(yaw) == blocked) {
      // At an end of travel and still trying to go further that way.
      double away = -blocked;
      if (m_sweptWithoutTag) {
        // No tag anywhere: just turn the slow search around.
        m_vision.setSearchDirection(away);
      } else {
        // The tag went past the end of travel. Spin the other way to meet it from the far side,
        // so the turret never rotates more than its limit-to-limit range.
        m_wrapping = true;
        m_wrapDirection = away;
        m_tagLostDuringWrap = yaw.isEmpty();
        m_pid.reset();
        m_holding = false;
        m_lastError = Double.NaN;
        showState("Wrapping", 0.0);
        m_turret.set(m_wrapDirection * TrackingConstants.kWrapOutput);
        return;
      }
    }

    if (yaw.isEmpty()) {
      // No tag in view: sweep toward the side it was last seen leaving (left if never seen).
      m_pid.reset();
      m_holding = false;
      m_lastError = Double.NaN;
      showState("Searching", 0.0);
      m_turret.set(m_vision.getSearchDirection() * TrackingConstants.kSearchOutput);
      return;
    }

    if (m_holding) {
      // Stopped on the tag. Only trust the camera once a frame has arrived that was taken after
      // the turret stopped; earlier frames still show where the turret was while moving.
      boolean settled =
          m_vision.getLastSeenSeconds() - m_holdStartSeconds >= TrackingConstants.kSettleSeconds;
      if (!settled || Math.abs(yaw.getAsDouble()) < TrackingConstants.kReengageDegrees) {
        showState(settled ? "Centered" : "Settling", yaw.getAsDouble());
        m_turret.stop();
        return;
      }
      // The tag has really moved off center: start following it again.
      m_holding = false;
      m_lastError = Double.NaN;
    }

    // While moving, use where the tag is predicted to be right now rather than the camera's
    // slightly old view, so the turret stops on center instead of overshooting past it.
    double error = m_vision.getPredictedYawDegrees().orElse(yaw.getAsDouble());
    // If the tag switched sides since last loop, the turret just passed center: stop there too.
    boolean crossedCenter =
        !Double.isNaN(m_lastError) && Math.signum(error) != Math.signum(m_lastError);
    if (Math.abs(error) < TrackingConstants.kToleranceDegrees || crossedCenter) {
      m_holding = true;
      m_holdStartSeconds = Timer.getFPGATimestamp();
      m_lastError = Double.NaN;
      m_pid.reset();
      showState("Settling", error);
      m_turret.stop();
      return;
    }
    m_lastError = error;

    // Measurement is the tag's yaw, setpoint is 0. Negate so a tag to the right (positive yaw)
    // gives a positive output, which turns the turret right.
    double pidOutput = -m_pid.calculate(error, 0.0);
    // Start from the slowest output that still turns the turret, then let the PID add speed on
    // top as the tag gets farther from center. Near center it creeps; far away it speeds up.
    double output = Math.copySign(TurretConstants.kMinMoveOutput, error) + pidOutput;
    output = MathUtil.clamp(output, -TrackingConstants.kMaxOutput, TrackingConstants.kMaxOutput);
    showState("Tracking", error);
    SmartDashboard.putNumber("Tracking/Output", output);
    checkCameraStall(Math.signum(output));
    m_turret.set(output);
  }

  /**
   * Camera stall check while driving toward a visible tag. The camera rides on the turret, so when
   * the turret turns, the tag slides across the image. If several new frames in a row show it not
   * sliding even though the turret is being driven, the turret isn't turning (e.g. jammed against
   * the end of travel without enough force to press the switch). That's marked as a stall, which
   * does the same turn-around as a limit switch. Judged per camera frame, not by a timer.
   */
  private void checkCameraStall(double direction) {
    long frame = m_vision.getFrameCount();
    if (frame == m_lastStallFrame) {
      return; // No new frame yet: nothing new to judge.
    }
    m_lastStallFrame = frame;
    if (Math.abs(m_vision.getYawRateDegPerSec()) >= TrackingConstants.kStallYawRateDegPerSec) {
      m_stillFrames = 0; // The tag is sliding, so the turret is turning.
      return;
    }
    m_stillFrames++;
    if (m_stillFrames >= TrackingConstants.kStallFrames) {
      m_stillFrames = 0;
      m_turret.markStalled(
          direction,
          String.format(
              "camera: tag didn't move in the image for %d frames while driving toward it",
              TrackingConstants.kStallFrames));
    }
  }

  /** Shows what the turret is doing on the dashboard, to help with tuning. */
  private void showState(String state, double error) {
    SmartDashboard.putString("Tracking/State", state);
    SmartDashboard.putNumber("Tracking/Yaw Error", error);
    if (!state.equals("Tracking")) {
      SmartDashboard.putNumber("Tracking/Output", 0.0);
      // Not driving toward a tag: the camera stall check starts fresh next time.
      m_stillFrames = 0;
    }
    SmartDashboard.putNumber("Tracking/StillFrames", m_stillFrames);
  }

  /**
   * Direction the turret would drive this loop: toward the tag if it's off-center, the search
   * direction if there's no tag, or 0 if the tag is centered (holding still).
   */
  private double wantedDirection(OptionalDouble yaw) {
    if (yaw.isEmpty()) {
      return m_vision.getSearchDirection();
    }
    double error = yaw.getAsDouble();
    return Math.abs(error) < TrackingConstants.kToleranceDegrees ? 0.0 : Math.signum(error);
  }

  @Override
  public void end(boolean interrupted) {
    m_turret.stop();
  }
}
