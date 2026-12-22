#pragma once

#include <cmath>

namespace ae3nav
{

struct Vector3f {
	float x;
	float y;
	float z;
};

inline bool normalize_quaternion(const float input[4], float output[4])
{
	const float norm_squared = input[0] * input[0] + input[1] * input[1]
				   + input[2] * input[2] + input[3] * input[3];

	if (!std::isfinite(norm_squared) || norm_squared < 0.64f || norm_squared > 1.44f) {
		return false;
	}

	const float inverse_norm = 1.0f / std::sqrt(norm_squared);

	for (unsigned i = 0; i < 4; ++i) {
		output[i] = input[i] * inverse_norm;
	}

	return true;
}

inline Vector3f body_frd_to_ned(const float quaternion_wxyz[4], const Vector3f &body)
{
	const float w = quaternion_wxyz[0];
	const float x = quaternion_wxyz[1];
	const float y = quaternion_wxyz[2];
	const float z = quaternion_wxyz[3];
	return {
		(1.f - 2.f * (y * y + z * z)) *body.x + 2.f *(x * y - w * z) *body.y
		+ 2.f *(x * z + w * y) *body.z,
		2.f *(x * y + w * z) *body.x + (1.f - 2.f * (x * x + z * z)) *body.y
		+ 2.f *(y * z - w * x) *body.z,
		2.f *(x * z - w * y) *body.x + 2.f *(y * z + w * x) *body.y
		+ (1.f - 2.f * (x * x + y * y)) *body.z,
	};
}

inline float heading_from_quaternion(const float quaternion_wxyz[4])
{
	const float w = quaternion_wxyz[0];
	const float x = quaternion_wxyz[1];
	const float y = quaternion_wxyz[2];
	const float z = quaternion_wxyz[3];
	return std::atan2(2.f * (w * z + x * y), 1.f - 2.f * (y * y + z * z));
}

inline Vector3f body_velocity_to_ned(const float quaternion_wxyz[4], const Vector3f &body)
{
	// HEADING ONLY, and the distinction is not cosmetic.
	//
	// A multirotor has no lateral or longitudinal thrust: it ROLLS AND
	// PITCHES in order to move horizontally. Roll and pitch are therefore
	// the means of executing a horizontal velocity command, not part of
	// the direction being asked for. Rotating a body-frame velocity by the
	// full attitude asks the vehicle to fly along the axis its tilted body
	// happens to point down, which is a different vector entirely.
	//
	// Doing it with the full quaternion closes a positive feedback loop.
	// Commanding body y = v, the vehicle rolls by phi to achieve it; the
	// full rotation then delivers v*cos(phi) horizontally and injects
	// v*sin(phi) VERTICALLY; the horizontal shortfall makes the controller
	// roll harder; phi grows. Measured on a room_door trail flight with a
	// steady 0.25 m/s lateral command and vz_b = 0 throughout:
	//
	//     tilt 0.2 deg -> vel[2] +0.000, |v_horiz| 0.250
	//     tilt  25 deg -> vel[2] +0.057, |v_horiz| 0.243
	//     tilt  67 deg -> vel[2] +0.221, |v_horiz| 0.116
	//
	// which is v*sin(phi) and v*cos(phi) to a couple of percent. The tilt
	// grew 2.3 -> 5.2 -> 11.5 -> 21 -> 31 -> 49 -> 67 deg in alternate
	// swings until PX4's failure detector tripped fd_roll and failsafed.
	// The injected vertical term also fights the altitude anchor, which is
	// a position setpoint on the same axis.
	//
	// Every existing transform test passed a yaw-only quaternion, so the
	// case that matters was never exercised.
	const float heading = heading_from_quaternion(quaternion_wxyz);
	const float cos_heading = std::cos(heading);
	const float sin_heading = std::sin(heading);
	return {
		cos_heading *body.x - sin_heading * body.y,
		sin_heading *body.x + cos_heading * body.y,
		// Body down IS NED down for a levelling multirotor, and a tilt
		// correction here would be the same mistake in miniature.
		body.z,
	};
}

} // namespace ae3nav
