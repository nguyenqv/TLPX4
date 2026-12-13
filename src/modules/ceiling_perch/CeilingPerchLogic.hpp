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
 * vehicle's top and a flat ceiling from an upward distance reading, the
 * contact and detachment detectors, the seal monitor and the holding-speed
 * probe.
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

/**
 * A leak in the seal on the ceiling, from the rotor speed.
 *
 * Sealed, the ceiling unloads the rotors (in the lip-at-ceiling table their
 * torque is a third of free air), so on a given throttle they turn faster;
 * as the gap opens the torque climbs steeply (0.57 of free air at 1 mm) and,
 * on the same throttle, the rotors slow. A leak is called when the measured
 * speed falls short of the reference by more than drop for leak_time. The
 * reference is the speed loop's target, or without one (fixed thrust) a slow
 * average of the measured speed itself. Speeds are fractions of a reference
 * speed (the climb's).
 */
class SealMonitor
{
public:
	struct Config {
		float drop{0.025f};        ///< shortfall that means a leak (fraction of the reference speed); <= 0: off
		float leak_time{0.02f};    ///< [s] time the shortfall must last
		float average_time{2.f};   ///< [s] time constant of the slow average used without a target
	};

	SealMonitor() = default;
	explicit SealMonitor(const Config &config) : _config(config) {}

	void setDrop(float drop) { _config.drop = drop; }

	/** Forget a shortfall in progress, e.g. while a top-up overrides the thrust; the average is kept. */
	void pause()
	{
		_short_since = NAN;
		_last_time = NAN;
		_shortfall = NAN;
	}

	void reset()
	{
		_average = NAN;
		_short_since = NAN;
		_last_time = NAN;
		_shortfall = NAN;
	}

	/**
	 * @param time [s] monotonic time
	 * @param speed measured rotor speed (fraction of the reference speed); NaN when unknown
	 * @param target speed the loop holds (same units); NaN on fixed thrust
	 * @return true while a leak is seen
	 */
	bool update(float time, float speed, float target)
	{
		const float dt = std::isfinite(_last_time) ? (time - _last_time) : 0.f;
		_last_time = time;

		if (!std::isfinite(speed) || !(_config.drop > 0.f)) {
			_short_since = NAN;
			_shortfall = NAN;
			return false;
		}

		float reference = target;

		if (!std::isfinite(target)) {
			if (!std::isfinite(_average)) {
				_average = speed;
			}

			reference = _average;
		}

		_shortfall = reference - speed;
		const bool short_now = _shortfall > _config.drop;

		if (short_now) {
			if (!std::isfinite(_short_since)) {
				_short_since = time;
			}

		} else {
			_short_since = NAN;

			// the average follows only while there is no shortfall, so a leak cannot drag it down
			if (dt > 0.f) {
				const float alpha = dt / (_config.average_time + dt);
				_average += alpha * (speed - _average);
			}
		}

		return std::isfinite(_short_since) && (time - _short_since >= _config.leak_time);
	}

	/** Reference minus measured speed at the last update; NaN without a speed. */
	float shortfall() const { return _shortfall; }

private:
	Config _config{};
	float _average{NAN};
	float _short_since{NAN};
	float _last_time{NAN};
	float _shortfall{NAN};
};

/**
 * The lowest rotor speed that still holds the vehicle on the ceiling.
 *
 * Once settled, the held speed is lowered at rate. At the first leak the
 * probe stops and holds margin above the speed at which the leak began;
 * at min it stops and holds min. It runs once: holding is a matter of rotor
 * speed, which the speed loop keeps whatever the battery voltage.
 */
class SpeedProbe
{
public:
	struct Config {
		float settle_time{3.f};   ///< [s] after the start before probing
		float rate{0.005f};       ///< lowering rate (fraction of the reference speed per second)
		float margin{0.04f};      ///< held above the speed where the leak began
		float min{0.6f};          ///< never below
	};

	enum class State {
		Off,
		Settling,
		Probing,
		Done,
	};

	SpeedProbe() = default;
	explicit SpeedProbe(const Config &config) : _config(config) {}

	/** Start (or switch off, enabled false) at time. */
	void start(float time, bool enabled, float margin, float min)
	{
		_config.margin = margin;
		_config.min = min;
		_state = enabled ? State::Settling : State::Off;
		_start_time = time;
		_last_time = time;
		_found = NAN;
	}

	/**
	 * @param time [s] monotonic time
	 * @param target speed held now
	 * @param leak whether a leak (or a top-up) began this step
	 * @return speed to hold
	 */
	float update(float time, float target, bool leak)
	{
		const float dt = time - _last_time;
		_last_time = time;

		switch (_state) {
		case State::Settling:
			if (time - _start_time >= _config.settle_time) {
				_state = State::Probing;
			}

			return target;

		case State::Probing:
			if (leak) {
				_found = target;
				_state = State::Done;
				const float held = target + _config.margin;
				return (held < 1.f) ? held : 1.f;
			}

			target -= _config.rate * dt;

			if (target <= _config.min) {
				_state = State::Done;
				return _config.min;
			}

			return target;

		default:
			return target;
		}
	}

	State state() const { return _state; }
	bool probing() const { return _state == State::Probing; }

	/** Speed at which the probe's leak began; NaN when none was found. */
	float found() const { return _found; }

private:
	Config _config{};
	State _state{State::Off};
	float _start_time{0.f};
	float _last_time{0.f};
	float _found{NAN};
};

} // namespace ceiling_perch
