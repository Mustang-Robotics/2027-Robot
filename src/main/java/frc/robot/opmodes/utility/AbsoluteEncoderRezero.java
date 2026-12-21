package frc.robot.opmodes.utility;

import static org.wpilib.units.Units.Seconds;

import com.revrobotics.REVLibError;
import java.util.OptionalDouble;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.util.MathUtil;

/**
 * Shared by the Rezero op modes: finds, verifies and saves the zero offset that makes a SPARK
 * absolute encoder read a target value at its current position.
 *
 * <p>REV defines the zero offset in the encoder's raw, non-inverted frame, while we read the
 * (possibly inverted) value. Rather than rely on that detail, we measure with a zero offset of 0,
 * try the candidate offsets for both conventions, and keep the one whose read-back actually
 * matches. Only the verified offset is saved to the SPARK's memory.
 */
final class AbsoluteEncoderRezero {
  /** The encoder being zeroed. */
  interface ZeroableEncoder {
    /** Current reading in rotations [0, 1), or NaN if the encoder isn't responding. */
    double reading();

    double zeroOffset();

    REVLibError setZeroOffset(double offsetRotations, boolean persist);
  }

  /** How long to wait after a config write for the next absolute-encoder status frame. */
  private static final double SETTLE_SECONDS = 0.3;

  /** How close (rotations) a verified reading must be to the target: 0.002 rot = 0.7 degrees. */
  private static final double TOLERANCE_ROT = 0.002;

  private AbsoluteEncoderRezero() {}

  /** Returns a result line starting with "OK" on success or "ERROR" on failure. */
  static String rezero(Coroutine coroutine, ZeroableEncoder encoder, double targetRot) {
    double originalOffset = encoder.zeroOffset();

    REVLibError err = encoder.setZeroOffset(0.0, false);
    if (err != REVLibError.kOk) {
      return "ERROR clearing offset: " + err;
    }
    coroutine.wait(Seconds.of(SETTLE_SECONDS));
    double reading = encoder.reading();
    if (Double.isNaN(reading)) {
      encoder.setZeroOffset(originalOffset, false);
      return "ERROR: no absolute encoder reading (check encoder cable)";
    }

    // Candidate offsets for "reading = raw - offset" and "reading = offset - raw" conventions.
    double[] candidates = {
      reading - targetRot, // non-inverted semantics
      (1.0 - reading) - targetRot, // offset in raw frame with an inverted reading
      reading + targetRot,
      (1.0 - reading) + targetRot
    };
    OptionalDouble chosen = OptionalDouble.empty();
    for (double candidate : candidates) {
      encoder.setZeroOffset(candidate, false);
      coroutine.wait(Seconds.of(SETTLE_SECONDS));
      double check = encoder.reading();
      if (Math.abs(MathUtil.inputModulus(check - targetRot, -0.5, 0.5)) < TOLERANCE_ROT) {
        chosen = OptionalDouble.of(candidate - Math.floor(candidate));
        break;
      }
    }

    if (chosen.isEmpty()) {
      encoder.setZeroOffset(originalOffset, false);
      return "ERROR: could not verify a new offset; restored the old one ("
          + String.format("%.4f", originalOffset)
          + "). Was it moving?";
    }

    err = encoder.setZeroOffset(chosen.getAsDouble(), true); // save to the SPARK's memory
    if (err != REVLibError.kOk) {
      return "ERROR saving to flash: " + err;
    }
    coroutine.wait(Seconds.of(SETTLE_SECONDS));
    return String.format(
        "OK offset %.4f -> %.4f rot (reads %.1f deg)",
        originalOffset, chosen.getAsDouble(), encoder.reading() * 360.0);
  }
}
