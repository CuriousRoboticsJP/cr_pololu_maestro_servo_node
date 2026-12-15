// Conversion from a Maestro servo command to a CR Hand actuator stroke.
//
// The CR Hand has six PQ12 linear actuators with RC-servo input. The node
// turns a command (0.0 - 1.0) into a pulse width, and the actuator turns the
// pulse width into a stroke (0 - 20 mm). These functions give the stroke for
// a command, so the hand model (CRHand_URDF_description) can show the pose.

#ifndef ACTUATOR_CALIBRATION_HPP_
#define ACTUATOR_CALIBRATION_HPP_

#include <algorithm>

namespace cr_hand
{

/// Pulse width in microseconds that the Maestro sends for a command
/// (0.0 = pulse_min_us, 1.0 = pulse_max_us; values outside are clamped).
inline double CommandToPulseUs(double command, double pulse_min_us, double pulse_max_us)
{
  command = std::clamp(command, 0.0, 1.0);
  return pulse_min_us + command * (pulse_max_us - pulse_min_us);
}

/// Actuator stroke in m for a pulse width in microseconds.
/// pulse_at_zero_us gives stroke 0 (finger open) and pulse_at_max_us gives
/// stroke_max_m; the stroke is linear in between and clamped outside.
/// Swap the two pulse widths to reverse the direction.
inline double PulseToStroke(
  double pulse_us, double pulse_at_zero_us, double pulse_at_max_us,
  double stroke_max_m)
{
  const double span = pulse_at_max_us - pulse_at_zero_us;
  if (span == 0.0) {
    return 0.0;
  }
  const double t = std::clamp((pulse_us - pulse_at_zero_us) / span, 0.0, 1.0);
  return t * stroke_max_m;
}

}  // namespace cr_hand

#endif  // ACTUATOR_CALIBRATION_HPP_
