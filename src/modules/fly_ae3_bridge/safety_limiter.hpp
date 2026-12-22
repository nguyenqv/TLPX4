#pragma once

#include "ae3_protocol.hpp"

#include <cmath>

namespace ae3nav
{

struct LimiterConfig {
	float vxy_max{0.60f};
	float vz_max{0.40f};
	float yaw_rate_max{0.30f};
	float acceleration_max{0.80f};
	float yaw_acceleration_max{0.60f};
	float front_stop{0.30f};
	float front_slow{0.75f};
	float rear_stop{0.26f};
	float rear_slow{0.70f};
	float lateral_stop{0.10f};
	float lateral_slow{0.25f};
	float vertical_stop{0.08f};
	float vertical_slow{0.20f};
};

// Velocities below this magnitude count as "not commanded" for the purpose of
// deciding whether an axis needs gating. PX4 builds with -Wfloat-equal, so an
// exact != 0.f comparison is rejected; this matches the 1e-4 threshold
// command_validator.hpp already uses to decide whether translation was asked
// for, keeping the two layers' notion of "moving" consistent.
static constexpr float kMotionEpsilonMps = 1e-4f;

inline float clamp_value(float value, float limit)
{
	return max_of(-limit, min_of(limit, value));
}

inline float distance_scale(float distance, float stop, float slow)
{
	if (distance <= stop) { return 0.f; }

	if (distance >= slow) { return 1.f; }

	return (distance - stop) / max_of(0.01f, slow - stop);
}

class SafetyLimiter
{
public:
	void set_config(const LimiterConfig &config) { _config = config; }

	ControlCommandPayload apply(const ControlCommandPayload &input, float dt_seconds)
	{
		ControlCommandPayload output = input;
		output.vx_body_m_s = clamp_value(output.vx_body_m_s, _config.vxy_max);
		output.vy_body_m_s = clamp_value(output.vy_body_m_s, _config.vxy_max);
		output.vz_body_m_s = clamp_value(output.vz_body_m_s, _config.vz_max);
		output.yaw_rate_rad_s = clamp_value(output.yaw_rate_rad_s, _config.yaw_rate_max);
		bool hard_x_stop = false;

		// Corridor egress: a corridor longer than the depth ceiling is blind
		// ahead by geometry, so requiring FrontValid would veto the entire
		// run (measured on the first Gazebo corridor flight: the vehicle
		// stop-and-goed on corridor-gate flicker and never reached the open
		// end). Under EgressActive -- which the validator has already
		// cross-checked against the reported egress nav state -- only a
		// VALID near return stops forward motion, mirroring the AE3-side
		// egress rule.
		const bool egress = output.command_flags & EgressActive;
		// Wall following, validator-checked against the SEARCH nav state.
		// It does NOT share egress's forward rule: a trail holds its
		// standoff against a wall it can see, so FrontValid is meaningful
		// there and the ordinary forward gate is the right one.
		const bool trail = output.command_flags & TrailActive;
		// The camera far cue, validator-checked against SEARCH like the
		// trail. It DOES share egress's forward rule: it is flying toward
		// a wall the ring cannot see yet, so a blind front is what it
		// looks like when it is working. Only a valid near return stops
		// it. It shares none of the lateral exemptions below.
		const bool cue = output.command_flags & CueActive;

		if (output.vx_body_m_s > 0.f) {
			const bool front_known = output.command_flags & FrontValid;

			if ((egress || cue) ? (front_known && output.front_corridor_m <= _config.front_stop)
			    : (!front_known || output.front_corridor_m <= _config.front_stop)) {
				output.vx_body_m_s = 0.f;
				hard_x_stop = true;

			} else if (front_known) {
				output.vx_body_m_s *= distance_scale(
							      output.front_corridor_m, _config.front_stop, _config.front_slow);
			}

		} else if (output.vx_body_m_s < 0.f) {
			// A retrace with nothing measured behind: the validator has
			// checked it against ABORT and AE3_RETRACE_EN. A rear reading
			// takes it back to the ordinary rule below.
			const bool retrace = (output.command_flags & RetraceActive)
					     && !(output.command_flags & RearValid);

			if (retrace) {
				// Allowed, at the commanded speed within vxy_max.

			} else if ((output.command_flags & (RearValid | ReverseAllowed)) != (RearValid | ReverseAllowed)
				   || output.rear_range_m <= _config.rear_stop) {
				output.vx_body_m_s = 0.f;
				hard_x_stop = true;

			} else {
				output.vx_body_m_s *= distance_scale(
							      output.rear_range_m, _config.rear_stop, _config.rear_slow);
			}
		}

		// Lateral/vertical clearance is an independent floor, mirroring the
		// front/rear range gates above. The wire only carries a single
		// unsigned clearance scalar per axis (not a per-side value like the
		// AE3-side gate), so this check is deliberately symmetric -- it
		// zeroes motion in either direction once clearance is low, which is
		// more conservative than the primary AE3-side gate by construction.
		bool hard_yz_stop = false;

		// In egress there is no window geometry and the clearance scalars are
		// not populated -- the lateral term IS the wall-follow centring, so
		// gating it on GeometryValid would disable the corridor centring
		// entirely. The magnitude clamps above still bound it.
		if (egress) {
			// keep vy/vz as clamped

		} else if (trail) {
			// A trail is the same case as egress and for the same
			// reason -- no window geometry, unpopulated clearance
			// scalars, and the lateral term IS the manoeuvre. Gating
			// vy on GeometryValid does not slow a trail, it deletes
			// it: measured in Gazebo, the vehicle held a squared
			// 1.87 m standoff for 130 s and translated 0.04 m.
			//
			// Narrower than egress, though: vz is still zeroed. A
			// trail commands no vertical velocity at all -- height is
			// held by the altitude anchor -- so a vz arriving here
			// during one is a bug, not a manoeuvre, and this is the
			// last place that can say so.
			output.vz_body_m_s = 0.f;

		} else if (!(output.command_flags & GeometryValid)) {
			output.vy_body_m_s = 0.f;
			output.vz_body_m_s = 0.f;
			hard_yz_stop = true;

		} else {
			if (std::fabs(output.vy_body_m_s) > kMotionEpsilonMps) {
				if (output.min_lateral_clearance_m <= _config.lateral_stop) {
					output.vy_body_m_s = 0.f;
					hard_yz_stop = true;

				} else {
					output.vy_body_m_s *= distance_scale(
								      output.min_lateral_clearance_m, _config.lateral_stop, _config.lateral_slow);
				}
			}

			if (std::fabs(output.vz_body_m_s) > kMotionEpsilonMps) {
				if (output.min_vertical_clearance_m <= _config.vertical_stop) {
					output.vz_body_m_s = 0.f;
					hard_yz_stop = true;

				} else {
					output.vz_body_m_s *= distance_scale(
								      output.min_vertical_clearance_m, _config.vertical_stop, _config.vertical_slow);
				}
			}
		}

		const float dt = max_of(0.005f, min_of(0.10f, dt_seconds));
		float *values[] = {
			&output.vx_body_m_s, &output.vy_body_m_s,
			&output.vz_body_m_s, &output.yaw_rate_rad_s,
		};
		const float limits[] = {
			_config.acceleration_max, _config.acceleration_max,
			_config.acceleration_max, _config.yaw_acceleration_max,
		};

		if (hard_x_stop) {
			// A hard range/validity gate must not coast through the previous
			// command merely to satisfy the normal acceleration limiter.
			_previous[0] = 0.f;
		}

		if (hard_yz_stop) {
			_previous[1] = 0.f;
			_previous[2] = 0.f;
		}

		for (unsigned i = 0; i < 4; ++i) {
			const float delta = limits[i] * dt;
			*values[i] = max_of(_previous[i] - delta, min_of(_previous[i] + delta, *values[i]));
			_previous[i] = *values[i];
		}

		return output;
	}

	void reset()
	{
		for (float &value : _previous) { value = 0.f; }
	}

private:
	LimiterConfig _config{};
	float _previous[4] {};
};

} // namespace ae3nav
