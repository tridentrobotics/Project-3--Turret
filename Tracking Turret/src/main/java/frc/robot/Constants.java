// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  public static class TurretConstants {
    /** CAN ID of the Talon SRX driving the turret motor. */
    public static final int kMotorCanId = 12;

    /** Flip if a positive output turns the turret counter-clockwise (viewed from above). */
    public static final boolean kMotorInverted = false;

    /**
     * Smallest steady output that actually turns the turret. Any smaller nonzero request is raised
     * to this. Lower it until the turret stops turning, then go back up one step.
     */
    public static final double kMinMoveOutput = 0.08;

    /** Bag motors stall hard; keep the current limit low. */
    public static final int kCurrentLimitAmps = 20;

    /**
     * CAN ID of the separate Falcon 500 that the limit switches are wired into. The turret motor
     * itself is the Bag motor on the Talon SRX above; the Falcon is only used to read the switches.
     */
    public static final int kLimitSwitchCanId = 11;

    /**
     * Set false to ignore the limit switches entirely (code and Talon). Only for testing: with
     * them off, nothing stops the turret from winding up the camera cable.
     */
    public static final boolean kLimitSwitchesEnabled = true;

    /**
     * Set true if the switches are wired normally closed (C + NC terminals). If both
     * Turret/ForwardLimit and Turret/ReverseLimit read true when neither switch is pressed, the
     * wiring is the opposite of this setting: flip it.
     */
    public static final boolean kLimitSwitchesNormallyClosed = false;

    /**
     * Winding resistance of the Bag motor (ohms): 12 V / 53 A stall current. A motor that isn't
     * turning draws applied volts / this, so it sets what "stalled current" is at any output.
     */
    public static final double kMotorResistanceOhms = 12.0 / 53.0;

    /**
     * Stall check, the same at every speed: measured current / the current a motor that isn't
     * turning would draw at the applied voltage. About 0 = spinning freely, 1 = not turning at all.
     * At or above this, the turret counts as stalled. Watch Turret/StallRatio: set this between its
     * value while turning normally and its value while stuck against the end.
     */
    public static final double kStallCurrentRatio = 0.85;

    /**
     * Number of readings (one per 20 ms loop) averaged for the stall check, after the motor starts
     * or changes direction. Smooths out the noisy current reading and the brief surge when the
     * motor starts moving.
     */
    public static final int kStallSamples = 15;

    /**
     * Set false to turn off stall detection and rely only on the limit switches. A false stall
     * while searching makes the turret turn around and spin away from the tag; the Driver Station
     * shows "Turret stalled" when one is detected. Turn this off if that message appears while
     * the turret isn't actually stuck.
     */
    public static final boolean kStallDetectionEnabled = true;
  }

  public static class TalonConstants {
    /** CAN ID of the Talon SRX. */
    public static final int kMotorCanId = 12;

    /** Set true to spin the Talon at {@link #kEnabledOutput} whenever the robot is enabled. */
    public static final boolean kSpinWhenEnabled = false;

    /** Percent output (-1..1) applied while the robot is enabled. */
    public static final double kEnabledOutput = 0.1;
  }

  public static class VisionConstants {
    /** Camera name exactly as shown in the PhotonVision UI. */
    public static final String kCameraName = "turret-cam";

    /** AprilTag ID to follow. Set to -1 to follow whichever tag PhotonVision picks as best. */
    public static final int kTargetTagId = -1;

    /**
     * Yaw (degrees) beyond which the tag counts as being on the left/right of the frame, which
     * sets the direction to search if it's lost. Kept small so a tag that leaves the frame quickly
     * (before getting far off-center) is still followed the right way.
     */
    public static final double kDirectionMinYawDegrees = 0.5;

    /** Seconds without a fresh detection before we consider the tag lost. */
    public static final double kTargetTimeoutSeconds = 0.25;

    /** Most camera lag (seconds) the tracking will predict ahead to make up for. */
    public static final double kMaxPredictSeconds = 0.3;
  }

  public static class TrackingConstants {
    /**
     * Slowest average tracking speed, used for small corrections near center. Can be below
     * TurretConstants.kMinMoveOutput (the lowest output that turns the turret steadily): speeds
     * below that are made with short bursts at kMinMoveOutput separated by pauses, so the average
     * is lower. Lower it for gentler small corrections.
     */
    public static final double kTrackMinOutput = 0.04;

    /**
     * Length (seconds) of each burst at TurretConstants.kMinMoveOutput when tracking slower than
     * that. The pause between bursts is set so the average matches the wanted speed. Must be long
     * enough for the motor to start turning; raise it if the turret doesn't move during bursts.
     */
    public static final double kBurstOnSeconds = 0.04;

    /**
     * PID proportional gain: extra speed per degree of yaw error, added on top of kTrackMinOutput,
     * for each tracking step. Average speed: about 0.05 at 5 degrees off (bursts), 0.06 at 10
     * (bursts), steady 0.08 at 20, and the kMaxOutput cap from about 40. Raise it to catch up
     * faster; lower it if steps overshoot. Tune this first.
     */
    public static final double kP = 0.002;

    /**
     * Integral gain: builds up output while the turret stays off-center. Leave 0 unless the turret
     * stops just short of center and never gets there.
     */
    public static final double kI = 0.0;

    /** Derivative gain: brakes as the turret closes in, reducing overshoot. Leave 0 until kP is tuned. */
    public static final double kD = 0.0;

    /**
     * After a step, the turret stops (holds) if the tag is within this many degrees of center. A bit
     * inside kReengageDegrees so it doesn't start again right after stopping.
     */
    public static final double kToleranceDegrees = 3.0;

    /**
     * Once stopped on the tag, the turret stays still until the tag drifts more than this many
     * degrees off center, so the tag stays within about 5 degrees of center. Must be larger than
     * {@link #kToleranceDegrees}; the gap prevents back-and-forth corrections.
     */
    public static final double kReengageDegrees = 5.0;

    /**
     * Top speed of a tracking step, reached when the tag is far off center and the turret needs to
     * catch up. Must be well above TurretConstants.kMinMoveOutput or the PID has no room to change
     * the speed.
     */
    public static final double kMaxOutput = 0.12;

    /**
     * Interval turning: after each step the turret stops and ignores camera frames that arrive
     * sooner than this (seconds), since they were taken while it was still moving. Then it decides
     * the next step from a picture of where it really is. Set a bit above Vision/FrameAgeSeconds.
     * Raise it if it still overshoots; lower it to follow a moving tag faster.
     */
    public static final double kSettleSeconds = 0.25;

    /**
     * Interval turning: how long (seconds) each step drives per degree the tag is off center, so
     * small corrections are short nudges and far-off tags get longer steps. Aim to cover a bit less
     * than the full distance in one step, so the turret approaches the tag instead of passing it:
     * lower this if a step overshoots the tag, raise it if it takes many steps to get there.
     */
    public static final double kStepSecondsPerDegree = 0.02;

    /** Shortest step (seconds), so even a small correction gets the turret moving. */
    public static final double kMinStepSeconds = 0.06;

    /** Longest step (seconds), so the turret checks the camera often when the tag is far off. */
    public static final double kMaxStepSeconds = 0.3;

    /**
     * Output (0..1) used while searching for a tag. Slightly above TurretConstants.kMinMoveOutput so
     * it has enough force to press the limit switches at the ends; still slow enough for the camera
     * to spot the tag as it sweeps past. If it stalls short of a switch anyway, the stall detection
     * (TurretConstants.kStallCurrentRatio) turns it around.
     */
    public static final double kSearchOutput = 0.09;

    /**
     * Set true to turn on the fast spin ("wrap"): when the tag goes past a limit switch, the turret
     * spins fast at kWrapOutput to the other switch, then searches back. While false, at a limit
     * switch the turret waits there if the tag is still in view, or turns the slow search around if
     * the tag is lost.
     */
    public static final boolean kWrapEnabled = false;

    /**
     * Output (0..1) for the fast spin to the other limit switch when the tag goes past a switch.
     * The turret doesn't look for the tag during this spin, so it can be fast. Lower it if the
     * turret slams the far switch too hard or overshoots it.
     */
    public static final double kWrapOutput = 0.25;

    /**
     * Camera stall check while tracking, judged per step: if a step changes the tag's yaw by less
     * than this many degrees even though the motor was driven, the turret didn't turn. Lower it if
     * the turret stops following while it's actually moving; raise it if a real stall isn't caught.
     */
    public static final double kStallStepDegrees = 0.5;

    /** How many steps in a row must barely move the tag before the turret counts as stalled. */
    public static final int kStallSteps = 3;
  }
}
