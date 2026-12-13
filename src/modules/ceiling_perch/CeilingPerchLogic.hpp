/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file CeilingPerchLogic.hpp
 *
 * The parts of the ceiling perch that do not touch uORB: the gap between the
 * vehicle's top and a flat ceiling from an upward distance reading, and the
 * contact and detachment detectors.
 */

#pragma once

#include <cmath>

namespace ceiling_perch
{

/**
 * Vertical gap between the vehicle's top and a flat ceiling.
 *
 * @param distance perpendicular distance from the upward sensor's face to the ceiling [m]
 * @param roll vehicle roll [rad]
 * @param pitch vehicle pitch [rad]
 * @param top_above_sensor height of the vehicle's top above the sensor's face [m]
 * @return gap [m]
 */
inline float verticalGap(float distance, float roll, float pitch, float top_above_sensor)
{
	return (distance - top_above_sensor) * std::cos(roll) * std::cos(pitch);
}

/**
 * Smooth 0 to 1 ramp: half a cosine over x in [0, 1], clamped outside.
 */
inline float ease(float x)
{
	const float clamped = (x < 0.f) ? 0.f : ((x > 1.f) ? 1.f : x);
	return 0.5f - 0.5f * std::cos(static_cast<float>(M_PI) * clamped);
}

/**
 * Contact with the ceiling while creeping up.
 *
 * Contact is called when the climb has stopped (climb speed under
 * still_speed) and either the gap reads below contact_gap for
 * contact_still_time, or the reading has gone quiet after a gap below
 * near_gap for still_time (a sensor whose minimum range is above its height
 * under the top stops reading just before the top touches), or the vehicle
 * has stayed within near_gap for still_time_near whatever the sensor reads.
 */
class ContactDetector
{
public:
	struct Config {
		float contact_gap{0.003f};   ///< [m] gap read as touching (sensor noise above zero)
		float contact_still_time{0.1f}; ///< [s] time stopped with the gap below contact_gap
		float near_gap{0.03f};       ///< [m] last valid gap below which a lost reading means the top is about to touch
		float still_speed{0.02f};    ///< [m/s] climb speed below which the vehicle counts as stopped
		float quiet_time{0.1f};      ///< [s] time without a valid reading
		float still_time{0.2f};      ///< [s] time stopped, together with a quiet sensor
		float still_time_near{0.3f}; ///< [s] time stopped within near_gap, sensor still reading
	};

	ContactDetector() = default;
	explicit ContactDetector(const Config &config) : _config(config) {}

	void reset()
	{
		_last_valid_gap = NAN;
		_quiet_since = NAN;
		_still_since = NAN;
	}

	/**
	 * @param time [s] monotonic time
	 * @param gap_valid whether the sensor reading is valid
	 * @param gap [m] vertical gap (ignored when not valid)
	 * @param climb_speed [m/s] upward speed estimate
	 * @return true once contact is detected
	 */
	bool update(float time, bool gap_valid, float gap, float climb_speed)
	{
		if (gap_valid) {
			_last_valid_gap = gap;
			_quiet_since = NAN;

		} else if (!std::isfinite(_quiet_since)) {
			_quiet_since = time;
		}

		const bool near = std::isfinite(_last_valid_gap) && (_last_valid_gap < _config.near_gap);

		if (near && (std::fabs(climb_speed) < _config.still_speed)) {
			if (!std::isfinite(_still_since)) {
				_still_since = time;
			}

		} else {
			_still_since = NAN;
		}

		const float still_for = std::isfinite(_still_since) ? time - _still_since : 0.f;
		const bool quiet = near && std::isfinite(_quiet_since) && (time - _quiet_since > _config.quiet_time);

		const bool touching = gap_valid && (gap < _config.contact_gap);

		return (touching && (still_for > _config.contact_still_time))
		       || (quiet && (still_for > _config.still_time))
		       || (near && (still_for > _config.still_time_near));
	}

	float lastValidGap() const { return _last_valid_gap; }

private:
	Config _config{};
	float _last_valid_gap{NAN};
	float _quiet_since{NAN};
	float _still_since{NAN};
};

/**
 * Coming off the ceiling unexpectedly while perched.
 *
 * Detachment is called when the upward sensor reads a gap above detach_gap
 * (attached it reads about zero, or nothing if its minimum range is above
 * its height under the top), or when the vehicle moves down faster than
 * detach_speed for detach_time; either is enough.
 */
class DetachDetector
{
public:
	struct Config {
		float detach_gap{0.01f};   ///< [m] valid gap that means the top has left the ceiling
		float detach_speed{0.3f};  ///< [m/s] downward speed that means the vehicle is falling
		float detach_time{0.1f};   ///< [s] time the downward speed must last
	};

	DetachDetector() = default;
	explicit DetachDetector(const Config &config) : _config(config) {}

	void reset() { _falling_since = NAN; }

	/** Change the gap that means the top has left the ceiling (e.g. wider while a top-up pulls it back). */
	void setDetachGap(float detach_gap) { _config.detach_gap = detach_gap; }

	/**
	 * @param time [s] monotonic time
	 * @param gap_valid whether the upward sensor reading is valid
	 * @param gap [m] vertical gap (ignored when not valid)
	 * @param down_speed [m/s] downward speed estimate
	 * @return true once detachment is detected
	 */
	bool update(float time, bool gap_valid, float gap, float down_speed)
	{
		if (down_speed > _config.detach_speed) {
			if (!std::isfinite(_falling_since)) {
				_falling_since = time;
			}

		} else {
			_falling_since = NAN;
		}

		const bool falling = std::isfinite(_falling_since) && (time - _falling_since >= _config.detach_time);
		return (gap_valid && (gap > _config.detach_gap)) || falling;
	}

private:
	Config _config{};
	float _falling_since{NAN};
};

} // namespace ceiling_perch
