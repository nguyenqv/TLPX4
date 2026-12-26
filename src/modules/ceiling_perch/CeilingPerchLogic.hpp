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
 * vehicle's top and a flat ceiling from an upward distance reading, the checks
 * on the way up, the contact and detachment detectors, the hold on the ceiling
 * (rotor speed loop, top-ups, seal monitor, holding-speed probe), the release,
 * the brake, whether the vehicle is attached to the ceiling, and the vehicle
 * offered back to an offboard source. Thrusts are fractions of the hover
 * thrust, rotor speeds fractions of the mean measured in the climb.
 */

#pragma once

#include <cmath>
#include <cstdint>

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
 * Value limited to [low, high].
 */
inline float clamp(float value, float low, float high)
{
	return (value < low) ? low : ((value > high) ? high : value);
}

constexpr float GRAVITY = 9.80665f; // [m/s^2]

/**
 * Median of a few values, which it sorts in place.
 *
 * @param values the values, at least one
 * @param size how many
 */
inline float medianOf(float values[], int size)
{
	for (int i = 1; i < size; i++) { // insertion sort: a handful
		const float x = values[i];
		int j = i;

		for (; (j > 0) && (values[j - 1] > x); j--) {
			values[j] = values[j - 1];
		}

		values[j] = x;
	}

	return (size % 2) ? values[size / 2] : 0.5f * (values[size / 2 - 1] + values[size / 2]);
}

/**
 * Whether a condition has held, without a break, for a given time.
 */
class Persistence
{
public:
	void reset() { _since = NAN; }

	/**
	 * @param time [s] monotonic time
	 * @param condition the condition now
	 * @param duration [s] time it must have held
	 * @return true once the condition has held for duration
	 */
	bool update(float time, bool condition, float duration)
	{
		if (!condition) {
			_since = NAN;
			return false;
		}

		if (!std::isfinite(_since)) {
			_since = time;
		}

		return time - _since >= duration;
	}

private:
	float _since{NAN};
};

/**
 * A counter the estimator raises each time it resets a state: whether it has
 * moved since it was last looked at. Positions kept from before a reset are
 * off by the reset's step.
 */
class ResetCounter
{
public:
	/** @return true when the counter has changed since the last call; never on the first */
	bool changed(uint8_t counter)
	{
		const bool moved = _seen && (counter != _counter);
		_counter = counter;
		_seen = true;
		return moved;
	}

private:
	uint8_t _counter{0};
	bool _seen{false};
};

/**
 * Whether a hover thrust measured after a perch can be what the hover thrust
 * before it has become: the battery sags over a perch, so it may have risen,
 * by up to rise; it does not fall by more than fall (a measurement taken with
 * the ceiling still carrying part of the weight reads low).
 */
inline bool hoverThrustFollows(float measured, float before, float fall = 0.2f, float rise = 0.5f)
{
	return std::isfinite(measured) && std::isfinite(before) && (before > 0.f)
	       && (measured > (1.f - fall) * before) && (measured < (1.f + rise) * before);
}

/**
 * Whether the battery is at its reserve, for a perch that has to come down on
 * it: at the reserve, critical, or with no fresh data to tell. A perch that
 * holds until told has nothing else to end it, and stays up until the battery
 * browns out if the data stops.
 */
class BatteryReserve
{
public:
	static constexpr float TIMEOUT = 3.f; ///< [s] without a message from a connected battery: no data

	/**
	 * A message from a connected battery.
	 *
	 * @return false for one that does not say how much charge is left: no data
	 */
	bool reading(float remaining, bool critical)
	{
		if (!std::isfinite(remaining) || (remaining < 0.f)) {
			return false;
		}

		_remaining = remaining;
		_critical = critical;
		_seen = true;
		return true;
	}

	/** @param age [s] since that message */
	bool fresh(float age) const { return _seen && (age >= 0.f) && (age <= TIMEOUT); }

	/**
	 * @param age [s] since the last message
	 * @param reserve remaining charge at which the perch ends (0 to 1); <= 0: no reserve
	 * @return true at the reserve or critical, and without fresh data
	 */
	bool low(float age, float reserve) const
	{
		if (!fresh(age)) {
			return true;
		}

		return _critical || ((reserve > 0.f) && (_remaining >= 0.f) && (_remaining <= reserve));
	}

	/** Remaining charge at the last message, -1 without one. */
	float remaining() const { return _seen ? _remaining : -1.f; }

private:
	float _remaining{-1.f};
	bool _critical{false};
	bool _seen{false};
};

/**
 * Where to hold the vehicle under the ceiling after it has let go: placed by
 * the ceiling itself, from the upward sensor, because the height estimate may
 * have drifted while perched. From the median of a few new readings, each of
 * which shows the vehicle off the ceiling, is not the sensor's maximum (some
 * report no target as that) and fits how far the vehicle has dropped since the
 * release. One reading taken as it came could place the hold metres up, in
 * the ceiling.
 */
class CatchHeight
{
public:
	static constexpr int READINGS = 3;
	static constexpr float MIN_GAP = 0.05f;        ///< [m] under this the vehicle is still at the ceiling
	static constexpr float MAX_FRACTION = 0.95f;   ///< of the sensor's maximum
	static constexpr float DROP_TOLERANCE = 0.2f;  ///< [m] the reading against the drop since the release

	void reset()
	{
		_count = 0;
		_z = NAN;
	}

	/**
	 * @param reading_new whether an upward reading arrived since the last call
	 * @param gap_valid whether it is a valid gap
	 * @param gap [m] gap to the ceiling
	 * @param max_gap [m] the sensor's maximum, as a gap; NaN when unknown
	 * @param drop [m] how far the height estimate puts the vehicle under where it let go; NaN when unknown
	 * @param z local z (down positive) now
	 * @param catch_gap [m] gap to hold
	 * @return true once placed
	 */
	bool update(bool reading_new, bool gap_valid, float gap, float max_gap, float drop, float z, float catch_gap)
	{
		if (placed() || !reading_new || !gap_valid || !std::isfinite(gap) || !std::isfinite(z)) {
			return placed();
		}

		const bool off_ceiling = gap > MIN_GAP;
		const bool in_range = !std::isfinite(max_gap) || (gap < MAX_FRACTION * max_gap);
		const bool fits = !std::isfinite(drop) || (std::fabs(gap - drop) < DROP_TOLERANCE);

		if (off_ceiling && in_range && fits) {
			_candidates[_count++] = z + (catch_gap - gap);

			if (_count >= READINGS) {
				_z = medianOf(_candidates, _count);
			}
		}

		return placed();
	}

	bool placed() const { return std::isfinite(_z); }

	/** The height estimate was reset by delta_z: what was gathered in the old coordinates goes along. */
	void heightReset(float delta_z)
	{
		for (int i = 0; i < _count; i++) {
			_candidates[i] += delta_z;
		}

		_z += delta_z;
	}

	/** Local z to hold; NaN until placed. */
	float z() const { return _z; }

private:
	float _candidates[READINGS] {};
	int _count{0};
	float _z{NAN};
};

/**
 * Bias of a vertical speed estimate, against a distance sensor.
 *
 * The estimate's climb speed is integrated into a height and compared with the
 * height from a distance sensor (a downward one over a flat floor, or an upward
 * one under a flat ceiling, negated). Their difference drifts at the bias. Two
 * first-order filters of it, with time constants fast and slow, lag a steady
 * drift by those times, so their difference over (slow - fast) is the bias; the
 * sensor's noise averages out over the slow time constant. An invalid estimate,
 * or no reading for timeout, starts it again.
 *
 * The surface is taken as flat. Where it is not (a table's edge, somebody
 * walking under the vehicle) the sensor's height steps, by more between two
 * readings than any error of the estimate can come to: such a step is the
 * surface's, and is taken out and not filtered as drift. Filtered, a step of
 * a metre reads as a bias of a quarter of a metre a second for seconds.
 */
class SpeedBias
{
public:
	struct Config {
		float fast{0.5f};     ///< [s] time constant of the fast filter
		float slow{2.5f};     ///< [s] time constant of the slow filter, above fast
		float settle{5.f};    ///< [s] of readings before the bias is known
		float timeout{0.5f};  ///< [s] without a reading: start again
		float step{0.05f};    ///< [m] change between two readings that is the surface's
		float step_speed{2.f}; ///< [m/s] and this for each second between them: no estimate is that far off
	};

	SpeedBias() = default;
	explicit SpeedBias(const Config &config) : _config(config) {}

	void reset()
	{
		_height = 0.f;
		_since_reading = 0.f;
		_age = 0.f;
		_fast = NAN;
		_slow = NAN;
		_started = false;
		_last_difference = NAN;
		_steps = 0;
	}

	/**
	 * Integrate the estimate; every cycle, before any reading.
	 *
	 * @param dt [s] since the last call
	 * @param climb_speed [m/s] upward speed estimate
	 * @param valid whether the estimate is valid
	 */
	void integrate(float dt, float climb_speed, bool valid)
	{
		if (!valid || !std::isfinite(climb_speed) || !(dt >= 0.f)) {
			reset();
			return;
		}

		_height += climb_speed * dt;
		_since_reading += dt;

		if (_started) {
			_age += dt;

			if (_since_reading > _config.timeout) {
				reset();
			}
		}
	}

	/**
	 * A new reading of the distance sensor.
	 *
	 * @param height [m] height from the reading, up positive (any fixed offset)
	 */
	void reading(float height)
	{
		if (!std::isfinite(height)) {
			return;
		}

		float difference = _height - height;
		const float dt = _since_reading;
		_since_reading = 0.f;

		if (!_started) {
			_fast = difference;
			_slow = difference;
			_age = 0.f;
			_started = true;
			_last_difference = difference;
			return;
		}

		// the surface stepping: the integrated height goes along, so that the difference does not
		const float change = difference - _last_difference;

		if (std::fabs(change) > _config.step + _config.step_speed * dt) {
			_height -= change;
			difference = _last_difference;
			_steps++;
		}

		_last_difference = difference;

		if (dt > 0.f) {
			_fast += dt / (_config.fast + dt) * (difference - _fast);
			_slow += dt / (_config.slow + dt) * (difference - _slow);
		}
	}

	/** Whether readings have come long enough for the bias to be known. */
	bool valid() const { return _started && (_age >= _config.settle); }

	/** [m/s] the estimate's climb speed less the sensor's (positive: the estimate climbs faster); NaN until valid */
	float bias() const { return valid() ? (_fast - _slow) / (_config.slow - _config.fast) : NAN; }

	/** Steps of the surface taken out since it started. */
	int steps() const { return _steps; }

private:
	Config _config{};
	float _height{0.f};
	float _since_reading{0.f};
	float _age{0.f};
	float _fast{NAN};
	float _slow{NAN};
	bool _started{false};
	float _last_difference{NAN};
	int _steps{0};
};

/**
 * How fast a vehicle held on a ceiling is coming off it.
 *
 * Held, the vehicle is still: what its vertical speed estimate reads then is
 * the estimate's reading at rest, a few centimetres a second and slowly
 * changing. The speed of a fall is the estimate less its own average over
 * average_time. No distance sensor is in it: the floor's distance steps when
 * somebody walks under the vehicle, and the vehicle has not moved.
 *
 * The average starts at zero and not at the first reading, which is the last
 * of the climb. It follows a steady speed, so a slow steady sink fades from
 * the fall's speed; it is limited to what an estimate reads at rest, so one
 * faster than that stays in it.
 */
class FallSpeed
{
public:
	struct Config {
		float average_time{0.5f}; ///< [s]
		float average_max{0.15f}; ///< [m/s] the most an estimate reads at rest
	};

	FallSpeed() = default;
	explicit FallSpeed(const Config &config) : _config(config) {}

	/** On the ceiling, still: at contact, and when the vehicle is found sealed on again. */
	void reset()
	{
		_average = 0.f;
		_speed = 0.f;
		_last_time = NAN;
		_since = NAN;
	}

	/**
	 * Every cycle on the ceiling.
	 *
	 * @param time [s] monotonic time
	 * @param valid whether the vertical speed estimate is valid
	 * @param down_speed [m/s] the estimate's downward speed
	 * @return [m/s] downward speed of the vehicle; zero without a valid estimate
	 */
	float update(float time, bool valid, float down_speed)
	{
		const float dt = std::isfinite(_last_time) ? clamp(time - _last_time, 0.f, 0.1f) : 0.f;
		_last_time = time;

		if (!std::isfinite(_since)) {
			_since = time;
		}

		if (!valid || !std::isfinite(down_speed)) {
			_speed = 0.f;
			return _speed;
		}

		_average = clamp(_average + dt / (_config.average_time + dt) * (down_speed - _average), -_config.average_max,
				 _config.average_max);
		_speed = down_speed - _average;
		return _speed;
	}

	/** The estimate's speed was reset by delta: its reading at rest goes along. */
	void speedReset(float delta)
	{
		if (std::isfinite(delta)) {
			_average = clamp(_average + delta, -_config.average_max, _config.average_max);
		}
	}

	/** [m/s] downward speed of the vehicle at the last update. */
	float speed() const { return _speed; }

	/** [m/s] what the estimate reads at rest, downward. */
	float atRest() const { return _average; }

	/** Whether it has run for a few of its time constants at this time: what it reads at rest is known. */
	bool settled(float time) const { return std::isfinite(_since) && (time - _since >= 3.f * _config.average_time); }

private:
	Config _config{};
	float _average{0.f};
	float _speed{0.f};
	float _last_time{NAN};
	float _since{NAN};
};

/**
 * The ceiling's height, from the upward sensor, to place the catch under when
 * a climb is stopped.
 *
 * Only what this perch has read, and not long ago: a reading from before (a
 * hand over the vehicle, a doorway, another room's ceiling) under a ceiling
 * the sensor does not reach placed the catch under the floor.
 */
class CeilingHeight
{
public:
	static constexpr float MAX_AGE = 3.f; ///< [s]

	/** A perch starts: what was read before says nothing about this ceiling. */
	void reset()
	{
		_z = NAN;
		_time = NAN;
	}

	/**
	 * A valid upward reading.
	 *
	 * @param time [s] monotonic time
	 * @param z local z (down positive) of the vehicle
	 * @param gap [m] gap to the ceiling
	 */
	void reading(float time, float z, float gap)
	{
		if (std::isfinite(z) && std::isfinite(gap)) {
			_z = z - gap;
			_time = time;
		}
	}

	/** The height estimate was reset by delta_z. */
	void heightReset(float delta_z)
	{
		if (std::isfinite(delta_z)) {
			_z += delta_z;
		}
	}

	/** @return local z of the ceiling at this time; NaN when not read in this perch, or too long ago */
	float z(float time) const
	{
		return (std::isfinite(_z) && (time >= _time) && (time - _time <= MAX_AGE)) ? _z : NAN;
	}

private:
	float _z{NAN};
	float _time{NAN};
};

static constexpr float CATCH_FLOOR_MARGIN = 0.3f; ///< [m] the catch is never placed nearer the floor

/**
 * Where a climb that is stopped is caught.
 *
 * At the vehicle's height, or lower: the catch gap under the ceiling where
 * that is known, and the catch gap under the vehicle where it pressed on
 * something. Never under the floor: no lower than floor_margin over it, by
 * the downward sensor, else by where the perch started.
 *
 * @param z local z (down positive) of the vehicle
 * @param z_ceiling local z of the ceiling; NaN when not known
 * @param catch_gap [m] gap under the ceiling to hold
 * @param away whether to come the catch gap down from here whatever the ceiling's height
 * @param floor_height [m] height over the floor from the downward sensor; NaN without a reading
 * @param z_start local z where the perch started
 * @param from_ground whether it started on the ground
 * @return local z to hold
 */
inline float approachCatchHeight(float z, float z_ceiling, float catch_gap, bool away, float floor_height, float z_start,
				 bool from_ground)
{
	float z_catch = z;

	if (std::isfinite(z_ceiling) && (z_ceiling + catch_gap > z_catch)) {
		z_catch = z_ceiling + catch_gap;
	}

	if (away && (z + catch_gap > z_catch)) {
		z_catch = z + catch_gap;
	}

	// the lowest it may be placed, and never above the vehicle for that
	float z_lowest = std::isfinite(floor_height) ? z + floor_height - CATCH_FLOOR_MARGIN
			 : (from_ground ? z_start - CATCH_FLOOR_MARGIN : z_start);

	if (!std::isfinite(z_lowest) || (z_lowest < z)) {
		z_lowest = z;
	}

	return (z_catch > z_lowest) ? z_lowest : z_catch;
}

/**
 * One ESC's speed telemetry.
 */
struct EscReading {
	float speed{NAN};   ///< rotor speed (ESC telemetry units), without its sign
	float age{NAN};     ///< [s] since the ESC reported it, by its own time stamp
	bool online{false};
};

/**
 * The rotors' speed from the ESCs' telemetry, at one moment.
 *
 * The median of the ESCs that are online, fresh by their own time stamps and,
 * with the rotors driven, not at zero (a failed decode repeats the last value,
 * which starts at zero), and that lie within band of that median. One ESC may
 * be missing or off the others: with more, there is no speed. A mean would
 * follow one stuck or wild ESC.
 *
 * @param escs the ESCs' readings
 * @param count how many
 * @param driven whether the rotors are driven (thrust above idle)
 * @param timeout [s] a reading older than this is stale
 * @param band fraction of the median within which the ESCs agree
 * @param used set to the ESCs the speed is taken from, one bit each (0 without a speed)
 * @return rotor speed (the readings' units); NaN without one
 */
inline float rotorSpeed(const EscReading *escs, int count, bool driven, float timeout = 0.1f, float band = 0.25f,
			uint8_t *used = nullptr)
{
	static constexpr int MAX = 8;
	float values[MAX];
	float sorted[MAX];
	int index[MAX];
	int n = 0;

	if (used != nullptr) {
		*used = 0;
	}

	if (count > MAX) {
		count = MAX;
	}

	for (int i = 0; i < count; i++) {
		const EscReading &esc = escs[i];

		if (esc.online && std::isfinite(esc.speed) && (esc.speed >= 0.f) && (esc.age <= timeout)
		    && (!driven || (esc.speed > 0.f))) {
			values[n] = esc.speed;
			sorted[n] = esc.speed;
			index[n] = i;
			n++;
		}
	}

	// all but one, and with two or three all of two
	const int most = (count < 2) ? count : 2;
	const int required = (count - 1 > most) ? count - 1 : most;

	if ((n == 0) || (n < required)) {
		return NAN;
	}

	const float middle = medianOf(sorted, n);
	uint8_t mask = 0;
	int agreeing = 0;

	for (int i = 0; i < n; i++) {
		if (std::fabs(values[i] - middle) <= band * middle) {
			sorted[agreeing++] = values[i];
			mask |= static_cast<uint8_t>(1u << index[i]);
		}
	}

	if (agreeing < required) {
		return NAN;
	}

	if (used != nullptr) {
		*used = mask;
	}

	return medianOf(sorted, agreeing);
}

/**
 * The rotors' speed from the ESCs' telemetry, over time.
 *
 * The rotors do not all turn at one speed (the centre of mass is off the
 * centre of thrust), so the median steps when an ESC drops out of it or comes
 * back: a few percent, which a loop holding that speed turns into thrust, and
 * a seal monitor into a leak. The speed is rescaled by that step instead, by
 * SCALE_LIMIT at most. A gap of a few cycles (the ESCs apart while the thrust
 * steps) is bridged with the last speed.
 *
 * Only the change of ESCs is made up for, not what the rotors did meanwhile:
 * across the change the speed moves as the ESCs that are in both sets moved.
 * (An ESC leaves the others just when the rotors do something: going on from
 * the last speed took the rotors' speeding up at the seal for such a step.)
 *
 * The rescaling is a stopgap, not a calibration: the rotors' spread is not
 * the same when the ESC comes back. With every ESC back it eases out
 * (RELAX_RATE, slow against the loop and the seal monitor), and after a gap
 * too long to bridge it is dropped: there is nothing left to go on from.
 */
class RotorSpeed
{
public:
	static constexpr float SCALE_LIMIT = 0.15f; ///< the most a change of ESCs is made up for
	static constexpr float BAND = 0.25f;        ///< the ESCs agree within this of their median
	static constexpr float BRIDGE_TIME = 0.05f; ///< [s] without a speed before there is none
	static constexpr float RELAX_RATE = 0.02f;  ///< [1/s] the rescaling eases out at, with every ESC in the median
	static constexpr int MAX_ESCS = 8;          ///< as many ESCs as the speed is taken from

	void reset()
	{
		_scale = 1.f;
		_used = 0;
		_last = NAN;
		_quiet = 0.f;
	}

	/**
	 * @param escs the ESCs' readings
	 * @param count how many
	 * @param driven whether the rotors are driven (thrust above idle)
	 * @param dt [s] since the last call
	 * @param timeout [s] a reading older than this is stale
	 * @return rotor speed (the readings' units); NaN without one
	 */
	float update(const EscReading *escs, int count, bool driven, float dt, float timeout = 0.1f)
	{
		uint8_t used = 0;
		const float raw = rotorSpeed(escs, count, driven, timeout, BAND, &used);

		if (!std::isfinite(raw)) {
			_quiet += (dt > 0.f) ? dt : 0.f;

			if (_quiet > BRIDGE_TIME) {
				_last = NAN;
				_scale = 1.f;
				_used = 0;
			}

			return _last;
		}

		_quiet = 0.f;

		if (count > MAX_ESCS) {
			count = MAX_ESCS;
		}

		if (std::isfinite(_last) && (used != _used) && (raw > 0.f) && (_last > 0.f)) {
			// Going on from the last speed makes up for the change of ESCs, and takes in what the rotors did
			// since. The ESCs in both sets show what that was.
			const uint8_t both = used & _used;
			const float before = medianOver(_before, count, both);
			float now[MAX_ESCS];

			for (int i = 0; i < count; i++) {
				now[i] = escs[i].speed;
			}

			const float after = medianOver(now, count, both);
			const float moved = ((before > 0.f) && (after > 0.f)) ? after / before : 1.f;
			_scale = clamp(moved * _last / raw, 1.f - SCALE_LIMIT, 1.f + SCALE_LIMIT);

		} else if ((count > 0) && (used == static_cast<uint8_t>((1u << count) - 1u)) && (dt > 0.f)) {
			_scale += clamp(1.f - _scale, -RELAX_RATE * dt, RELAX_RATE * dt);
		}

		for (int i = 0; i < count; i++) {
			_before[i] = escs[i].speed;
		}

		_used = used;
		_last = raw * _scale;
		return _last;
	}

	/** The ESCs the speed is taken from, one bit each. */
	uint8_t used() const { return _used; }

	/** What the ESCs' median is multiplied by. */
	float scale() const { return _scale; }

private:
	/** The median of the ESCs in a set; NaN with none in it. */
	static float medianOver(const float speeds[], int count, uint8_t set)
	{
		float values[MAX_ESCS];
		int n = 0;

		for (int i = 0; i < count; i++) {
			if (set & (1u << i)) {
				values[n++] = speeds[i];
			}
		}

		return (n > 0) ? medianOf(values, n) : NAN;
	}

	float _scale{1.f};
	uint8_t _used{0};
	float _last{NAN};
	float _quiet{0.f};
	float _before[MAX_ESCS] {};  ///< the ESCs' speeds when the speed was last taken
};

/**
 * A rotor speed to hold the ceiling by, and the thrust it was measured on.
 *
 * The mean of the rotors' speed over steady flight (a climb at constant
 * speed, a hover): of enough samples, that stayed close to their mean. One
 * sample, or a speed that wandered, is no reference.
 */
class SpeedReference
{
public:
	struct Config {
		int min_samples{50};     ///< 0.5 s at the module's rate
		float variation{0.08f};  ///< standard deviation over mean above which the speed was not steady
	};

	SpeedReference() = default;
	explicit SpeedReference(const Config &config) : _config(config) {}

	void reset()
	{
		_count = 0;
		_speed_sum = 0.;
		_speed_square_sum = 0.;
		_thrust_sum = 0.;
	}

	/**
	 * @param speed rotor speed; NaN without telemetry (not counted)
	 * @param thrust collective thrust it turns on
	 */
	void add(float speed, float thrust)
	{
		if (std::isfinite(speed) && (speed > 0.f) && std::isfinite(thrust) && (thrust > 0.f)) {
			_count++;
			_speed_sum += static_cast<double>(speed);
			_speed_square_sum += static_cast<double>(speed) * static_cast<double>(speed);
			_thrust_sum += static_cast<double>(thrust);
		}
	}

	int count() const { return _count; }
	bool enough() const { return _count >= _config.min_samples; }

	bool steady() const
	{
		if (_count < 2) {
			return false;
		}

		const double mean = _speed_sum / _count;
		const double variance = _speed_square_sum / _count - mean * mean;
		return (mean > 0.) && (variance <= static_cast<double>(_config.variation * _config.variation) * mean * mean);
	}

	bool valid() const { return enough() && steady(); }

	/** Mean rotor speed; NaN when not valid. */
	float speed() const { return valid() ? static_cast<float>(_speed_sum / _count) : NAN; }

	/** Mean thrust the rotors turned at that speed on; NaN when not valid. */
	float thrust() const { return valid() ? static_cast<float>(_thrust_sum / _count) : NAN; }

private:
	Config _config{};
	int _count{0};
	double _speed_sum{0.};
	double _speed_square_sum{0.};
	double _thrust_sum{0.};
};

/** Where the hold's rotor speed reference came from, or why there is none. */
enum class SpeedReferenceSource : uint8_t {
	Climb,        ///< the steady climb
	Hover,        ///< the take-off hover: the climb was too short
	NoTelemetry,  ///< no rotor speed came, in either
	TooShort,     ///< too few samples: a short climb and no take-off hover
	Unsteady,     ///< the rotors' speed wandered
	Disagree,     ///< the climb's and the hover's do not fit each other
};

struct SpeedReferenceChoice {
	float speed{NAN};   ///< NaN: none
	float thrust{NAN};  ///< collective thrust the rotors turned at that speed on
	SpeedReferenceSource source{SpeedReferenceSource::NoTelemetry};
};

/**
 * The rotor speed reference for a perch: the climb's, else the take-off hover's.
 *
 * In free air thrust goes with the square of rotor speed. With both measured,
 * the two must fit that within band: a reference that does not is not what the
 * thrust implies, and neither is used.
 */
inline SpeedReferenceChoice chooseSpeedReference(const SpeedReference &climb, const SpeedReference &hover,
		float band = 0.1f)
{
	SpeedReferenceChoice choice{};

	if (climb.valid() && hover.valid()) {
		const float fit = (climb.speed() / hover.speed()) / std::sqrt(climb.thrust() / hover.thrust());

		if (!(std::fabs(fit - 1.f) <= band)) {
			choice.source = SpeedReferenceSource::Disagree;
			return choice;
		}
	}

	if (climb.valid()) {
		choice.speed = climb.speed();
		choice.thrust = climb.thrust();
		choice.source = SpeedReferenceSource::Climb;

	} else if (hover.valid()) {
		choice.speed = hover.speed();
		choice.thrust = hover.thrust();
		choice.source = SpeedReferenceSource::Hover;

	} else if ((climb.count() == 0) && (hover.count() == 0)) {
		choice.source = SpeedReferenceSource::NoTelemetry;

	} else if (climb.enough() || hover.enough()) {
		choice.source = SpeedReferenceSource::Unsteady;

	} else {
		choice.source = SpeedReferenceSource::TooShort;
	}

	return choice;
}

/**
 * Something above stopping the climb: a climb commanded, the vehicle not
 * climbing and the thrust well above hover, for a while.
 */
class StallDetector
{
public:
	struct Config {
		float still_speed{0.05f}; ///< [m/s] climb speed under which the vehicle is not climbing (and a command above it is a climb)
		float thrust{1.2f};       ///< [hover fractions] thrust above which it is pushing
		float time{0.5f};         ///< [s]
		float pending_time{0.1f}; ///< [s] before the stall counts as pending (a sample or two could be a gust)
	};

	StallDetector() = default;
	explicit StallDetector(const Config &config) : _config(config) {}

	void reset()
	{
		_stalled.reset();
		_pending_since.reset();
		_pending = false;
	}

	/**
	 * @param time [s] monotonic time
	 * @param commanded_climb [m/s] upward speed commanded
	 * @param climb_speed [m/s] upward speed estimate; NaN when invalid
	 * @param thrust [hover fractions] collective thrust; NaN when unknown
	 * @return true once stalled
	 */
	bool update(float time, float commanded_climb, float climb_speed, float thrust)
	{
		const bool stalled = (commanded_climb > _config.still_speed) && std::isfinite(climb_speed)
				     && (std::fabs(climb_speed) < _config.still_speed) && std::isfinite(thrust) && (thrust > _config.thrust);
		_pending = _pending_since.update(time, stalled, _config.pending_time);
		return _stalled.update(time, stalled, _config.time);
	}

	/** Not climbing on a high thrust for pending_time, the stall's time not yet run: perhaps against the ceiling. */
	bool pending() const { return _pending; }

private:
	Config _config{};
	Persistence _stalled{};
	Persistence _pending_since{};
	bool _pending{false};
};

/**
 * A pilot taking over with the sticks: roll, pitch or yaw deflected past a
 * threshold from the centre, or the throttle moved that far from where it was
 * at the first valid sample, for a while.
 */
class StickTakeover
{
public:
	struct Config {
		float deflection{0.5f}; ///< stick travel, of a full deflection of 1
		float time{0.1f};       ///< [s]
	};

	StickTakeover() = default;
	explicit StickTakeover(const Config &config) : _config(config) {}

	void reset()
	{
		_throttle_start = NAN;
		_moved.reset();
	}

	/**
	 * @param time [s] monotonic time
	 * @param valid whether the sticks are valid
	 * @param roll, pitch, yaw, throttle [-1, 1]
	 * @return true while the pilot takes over
	 */
	bool update(float time, bool valid, float roll, float pitch, float yaw, float throttle)
	{
		if (!valid) {
			_moved.reset();
			return false;
		}

		if (!std::isfinite(_throttle_start)) {
			_throttle_start = throttle;
		}

		const float limit = _config.deflection;
		const bool moved = (std::fabs(roll) > limit) || (std::fabs(pitch) > limit) || (std::fabs(yaw) > limit)
				   || (std::isfinite(_throttle_start) && (std::fabs(throttle - _throttle_start) > limit));
		return _moved.update(time, moved, _config.time);
	}

private:
	Config _config{};
	float _throttle_start{NAN};
	Persistence _moved{};
};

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
	 * A sensor that cannot read the last of the approach (its minimum range above its height under the top) loses
	 * the ceiling that far out: near_gap follows.
	 *
	 * @param blind_gap [m] gap under which the sensor reads nothing; 0 when it reads to contact
	 */
	void setBlindGap(float blind_gap)
	{
		_config.near_gap = ((blind_gap > 0.f) ? blind_gap : 0.f) + NEAR_MARGIN;
	}

	/** [m] travel between two readings as the suction pulls the vehicle on, and the reading's noise */
	static constexpr float NEAR_MARGIN = 0.03f;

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

		const bool near = this->near();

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

	/**
	 * Within near_gap of the ceiling at the last valid reading: the suction can pull the vehicle on, and seal it,
	 * before contact is called.
	 */
	bool near() const { return std::isfinite(_last_valid_gap) && (_last_valid_gap < _config.near_gap); }

private:
	Config _config{};
	float _last_valid_gap{NAN};
	float _quiet_since{NAN};
	float _still_since{NAN};
};

/**
 * Coming off the ceiling unexpectedly while perched.
 *
 * Detachment is called when the vehicle moves down faster than detach_speed
 * for detach_time, or when the upward sensor reads a gap above detach_gap
 * (attached it reads about zero, or nothing if its minimum range is above
 * its height under the top). One reading can be wrong, and a sensor that is
 * blind when sealed can only ever read "open": the gap alone takes
 * gap_readings new readings in a row over gap_time. One is enough where the
 * vehicle moving down or the rotors slowing bear it out.
 */
class DetachDetector
{
public:
	struct Config {
		float detach_gap{0.01f};   ///< [m] valid gap that means the top has left the ceiling
		float detach_speed{0.3f};  ///< [m/s] downward speed that means the vehicle is falling
		float detach_time{0.1f};   ///< [s] time the downward speed must last
		int gap_readings{3};       ///< new readings over detach_gap, in a row, that mean it by themselves
		float gap_time{0.1f};      ///< [s] they must span
		float agree_speed{0.1f};   ///< [m/s] downward speed that bears out one reading
	};

	DetachDetector() = default;
	explicit DetachDetector(const Config &config) : _config(config) {}

	void reset()
	{
		_falling_since = NAN;
		_gap_readings = 0;
		_gap_since = NAN;
		_by_gap = false;
	}

	/** Change the gap that means the top has left the ceiling (e.g. wider while a top-up pulls it back). */
	void setDetachGap(float detach_gap) { _config.detach_gap = detach_gap; }

	/**
	 * @param time [s] monotonic time
	 * @param gap_new whether an upward reading arrived since the last call
	 * @param gap_valid whether the latest upward reading is valid
	 * @param gap [m] vertical gap (ignored when not valid)
	 * @param down_speed [m/s] downward speed
	 * @param rotors_slow whether the rotors turn slower than a seal has them turn
	 * @return true once detachment is detected
	 */
	bool update(float time, bool gap_new, bool gap_valid, float gap, float down_speed, bool rotors_slow)
	{
		if (down_speed > _config.detach_speed) {
			if (!std::isfinite(_falling_since)) {
				_falling_since = time;
			}

		} else {
			_falling_since = NAN;
		}

		const bool falling = std::isfinite(_falling_since) && (time - _falling_since >= _config.detach_time);
		const bool gap_open = gap_valid && (gap > _config.detach_gap);

		if (!gap_open) {
			// a reading under the gap, or none: the evidence starts again
			_gap_readings = 0;
			_gap_since = NAN;

		} else if (gap_new) {
			if (_gap_readings == 0) {
				_gap_since = time;
			}

			_gap_readings++;
		}

		const bool gap_lasted = (_gap_readings >= _config.gap_readings) && (time - _gap_since >= _config.gap_time);
		const bool gap_borne_out = (_gap_readings > 0) && ((down_speed > _config.agree_speed) || rotors_slow);
		const bool open = gap_open && (gap_lasted || gap_borne_out);
		_by_gap = open && !falling;
		return open || falling;
	}

	/** Whether the detachment at the last update was called on the gap, not on the fall. */
	bool byGap() const { return _by_gap; }

private:
	Config _config{};
	float _falling_since{NAN};
	int _gap_readings{0};
	float _gap_since{NAN};
	bool _by_gap{false};
};

/**
 * A leak in the seal on the ceiling, from the rotor speed.
 *
 * Sealed, the ceiling unloads the rotors (in the lip-at-ceiling table their
 * torque is a third of free air), so on a given throttle they turn faster;
 * as the gap opens the torque climbs steeply (0.57 of free air at 1 mm) and,
 * on the same throttle, the rotors slow. A leak is called when the measured
 * speed falls short of the reference by more than drop for leak_time. The
 * reference is the speed loop's target. Without one (fixed thrust, or the
 * thrust on its floor) it is what these rotors have turned at for the thrust
 * given, on a slow average: for the thrust, because the module changes the
 * thrust itself, easing down from contact and back from a top-up. Against an
 * average of the speed alone each of those read as a leak, and as the average
 * does not follow a shortfall, for good. Speeds are fractions of a reference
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

	/** The seal made again (a top-up ended sealed): what the rotors turn at now is the reference without a target. */
	void rebase()
	{
		_average = NAN;
		_short_since = NAN;
		_shortfall = NAN;
	}

	/**
	 * @param time [s] monotonic time
	 * @param speed measured rotor speed (fraction of the reference speed); NaN when unknown
	 * @param target speed the loop holds (same units); NaN without one
	 * @param load what the thrust given turns the rotors at, up to a factor: the square root of the thrust, lagged
	 *             as the motors lag. Used without a target; NaN when not known (the speed alone is averaged then)
	 * @return true while a leak is seen
	 */
	bool update(float time, float speed, float target, float load = NAN)
	{
		const float dt = std::isfinite(_last_time) ? (time - _last_time) : 0.f;
		_last_time = time;

		if (!std::isfinite(speed) || !(_config.drop > 0.f)) {
			_short_since = NAN;
			_shortfall = NAN;
			return false;
		}

		const float per_load = (std::isfinite(load) && (load > 0.f)) ? load : 1.f;
		const float speed_for_load = speed / per_load;
		float reference = target;

		if (!std::isfinite(target)) {
			if (!std::isfinite(_average)) {
				_average = speed_for_load;
			}

			reference = _average * per_load;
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
			if ((dt > 0.f) && std::isfinite(_average)) {
				const float alpha = dt / (_config.average_time + dt);
				_average += alpha * (speed_for_load - _average);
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

	/** Hold the speed where it is: lowering resumes from here at the next update. */
	void hold(float time) { _last_time = time; }

	/** End the probe without a leak found: lowering the speed further changes nothing. */
	void stop()
	{
		if (_state != State::Off) {
			_state = State::Done;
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

/**
 * The hold on the ceiling: the thrust while perched.
 *
 * On the ceiling there is no height to hold, only a pull to keep above the
 * weight. From the thrust at contact the hold eases over RAMP_TIME to its
 * target: with ESC speed telemetry a mean rotor speed, held by a PI loop with
 * the hold thrust as feed-forward so that the hold does not sag with the
 * battery; without, the hold thrust itself. Losing the telemetry later holds
 * the last thrust, and the loop takes over again from that thrust when it is
 * back. The gap opening, the vehicle moving down or the seal leaking (the
 * rotors slowing below the held speed, see SealMonitor) tops the thrust up to
 * the thrust at contact, and raises the hold, to which the thrust then eases
 * back as after contact. A top-up ends when the gap reads closed again, when
 * the rotors turn as fast as they do sealed on its thrust (where their speed
 * shows the seal), or after TOPUP_MAX_TIME; a gap still read then is taken as
 * the sensor's offset (up to GAP_BASELINE_MAX), over which the next top-up
 * and the detachment are judged. Optionally the held speed is probed down to
 * the lowest that holds (see SpeedProbe), paused while a top-up is on or the
 * telemetry is missing, and ended where the thrust has reached its floor. It
 * also measures how much faster the rotors turn sealed than on the same
 * thrust in free air (the unloading), and calls a detachment (see
 * DetachDetector). The thrust is never under floor, and never not a number:
 * a hold that drops the vehicle is no hold.
 */
class PerchHold
{
public:
	struct Config {
		float hold{0.7f};          ///< thrust held, the speed loop's feed-forward [hover fractions]
		float speed_target{NAN};   ///< rotor speed held [fraction of the climb's]; NaN: the thrust is held open-loop
		float topup_gap{0.005f};   ///< [m] gap that tops the thrust up; 0 disables
		float seal_drop{0.025f};   ///< rotor slow-down that means a leak (see SealMonitor); 0 disables
		bool probe{false};         ///< probe for the lowest holding rotor speed
		float probe_margin{0.04f}; ///< see SpeedProbe
		float probe_min{0.6f};     ///< see SpeedProbe
		float climb_thrust{1.f};   ///< thrust the speed reference was measured on [hover fractions], for the unloading; NaN when unknown
		float floor{0.3f};         ///< thrust never held under [hover fractions]: above the thrust that lets go
	};

	struct Input {
		float time{0.f};              ///< [s] since contact
		float speed{NAN};             ///< mean rotor speed [fraction of the climb's]; NaN without ESC telemetry
		float thrust{NAN};            ///< collective thrust applied [hover fractions]
		bool gap_new{false};          ///< whether an upward reading arrived since the last update, valid or not
		bool gap_valid{false};        ///< whether the upward sensor reads a valid gap
		float gap{NAN};               ///< [m] vertical gap between the top and the ceiling
		bool down_speed_valid{false}; ///< whether the vertical speed estimate is valid
		float down_speed{0.f};        ///< [m/s] downward speed of the vehicle: the estimate's less its reading at rest
	};

	enum Event : uint16_t {
		EVENT_TOPUP_GAP = 1 << 0,   ///< a top-up began: the gap opening
		EVENT_TOPUP_LEAK = 1 << 1,  ///< a top-up began: the rotors slowing
		EVENT_RESEALED = 1 << 2,    ///< the top-up ended, sealed again
		EVENT_PROBE_START = 1 << 3, ///< the probe began lowering the held speed
		EVENT_PROBE_FOUND = 1 << 4, ///< the probe found the lowest holding speed
		EVENT_PROBE_FLOOR = 1 << 5, ///< the probe reached its floor without a leak
		EVENT_UNLOAD = 1 << 6,      ///< the unloading was measured
		EVENT_DETACHED = 1 << 7,    ///< came off the ceiling
		EVENT_SPEED_LOST = 1 << 8,  ///< ESC telemetry lost: holding the last thrust
		EVENT_PROBE_REFUSED = 1 << 9, ///< no probe: the rotors' speed does not show the seal
		EVENT_TOPUP_TIMEOUT = 1 << 10, ///< the top-up ended by time, not seen sealed
		EVENT_THRUST_INVALID = 1 << 11, ///< the hold came out not a number: the last thrust that held is kept
		EVENT_SPEED_BACK = 1 << 12, ///< ESC telemetry back: the loop takes over from the thrust held
		EVENT_TOPUP_DOWN = 1 << 13, ///< a top-up began: the vehicle moving down
		EVENT_FLOOR_HOLD = 1 << 14, ///< the thrust is on its floor: the speed it gives is the target from here
	};

	// Speed loop. Thrust goes with the square of rotor speed, so in hover fractions it rises twice as fast as the
	// speed fraction: these give a loop gain of 0.375 and a time constant of about 0.55 s
	static constexpr float SPEED_KP = 0.75f;          ///< [hover fractions per speed fraction]
	static constexpr float SPEED_KI = 5.f;            ///< [hover fractions per speed fraction and second]
	static constexpr float INTEGRATOR_LIMIT = 0.5f;   ///< [hover fractions] the most the integrator may add or take away
	static constexpr float RAMP_TIME = 1.f;           ///< [s] from the thrust at contact to the hold
	static constexpr float START_DELAY = 0.3f;        ///< [s] after contact (the snap) before top-ups and detachments
	static constexpr float THRUST_MIN = 0.3f;         ///< [hover fractions] never below: the lowest release thrust
	static constexpr float THRUST_MAX = 2.f;          ///< [hover fractions]
	static constexpr float TOPUP_STEP = 0.02f;        ///< hold raised per top-up [speed fraction]
	static constexpr float TOPUP_STEP_THRUST = 0.03f; ///< hold raised per top-up open-loop [hover fractions]
	static constexpr float TOPUP_DOWN_SPEED = 0.1f;   ///< [m/s] downward speed that also tops up
	// A late top-up loses the seal (the pull is gone a few millimetres out) and a needless one only raises the hold a
	// step: one sample is enough. The caller gives the vehicle's speed, not the estimate's with its reading at rest.
	static constexpr float TOPUP_DOWN_TIME = 0.f;     ///< [s] it must last
	static constexpr float RESEAL_GAP = 0.002f;       ///< [m] gap read as sealed again
	static constexpr float RESEAL_TIME = 0.3f;        ///< [s] sealed before the top-up ends
	// A top-up that has not shown the seal back by now will not: it ends, and what is left is the detach check. A
	// permanent one keeps the thrust at contact's, the seal monitor and the probe waiting and the detach gap wide.
	static constexpr float TOPUP_MAX_TIME = 2.f;      ///< [s]
	static constexpr float HOLD_STEP_MAX = 0.1f;      ///< [hover fractions] the most the open-loop top-ups add in all
	// They fade, so that a noisy gap does not ratchet the hold up for good: the first step lasts a minute. Each
	// further top-up halves the fade: a hold that needed its step keeps it longer every time it is asked for again.
	static constexpr float HOLD_STEP_DECAY = 0.0005f; ///< [hover fractions per second]
	static constexpr float GAP_FILTER_TIME = 0.3f;    ///< [s] the gap low-passed, for what the sensor reads sealed
	// PERCH_TOP_OFF a few millimetres off. More is not an offset: under DETACH_GAP, so that a vehicle hanging
	// off the ceiling is never taken for one that reads sealed
	static constexpr float GAP_BASELINE_MAX = 0.008f; ///< [m]
	static constexpr float FLOOR_TIME = 0.5f;         ///< [s] the loop asking for less than the floor: its speed is the target
	// The target taken on the floor is this over the speed the floor gives, so that the loop holds a little over the
	// floor and not on it: on it, it cannot tell its own target from one it is kept from
	static constexpr float FLOOR_TARGET_MARGIN = 0.01f; ///< [speed fraction]
	static constexpr float MOTOR_LAG = 0.05f;         ///< [s] the rotors' speed following the thrust, for the seal monitor
	static constexpr float DETACH_GAP = 0.01f;        ///< [m] gap that means the top has left the ceiling
	// While a top-up pulls the vehicle back the gap (read late, at the sensor's rate) can pass DETACH_GAP on a slip
	// it recovers; beyond this the ceiling's pull is spent
	static constexpr float TOPUP_DETACH_GAP = 0.025f; ///< [m]
	// The seal monitor compares the rotor speed with the speed held after the ramps, which the speed comes down to
	// from above: it runs from START_DELAY, through the ramps
	// Sealed, the ceiling unloads the rotors, so they turn faster on the same thrust than in free air: measured once
	// settled, before the probe starts
	static constexpr float UNLOAD_START = RAMP_TIME + 0.5f;  ///< [s] after contact
	static constexpr float UNLOAD_END = UNLOAD_START + 1.f;  ///< [s]
	static constexpr float UNLOAD_MIN_THRUST = 0.1f;  ///< [hover fractions]
	static constexpr float PROBE_UNLOAD_MIN = 1.05f;  ///< unloading under which the probe does not run
	// While the seal monitor runs, a gap above topup_gap that the rotors do not feel is taken as sensor noise unless
	// it lasts this long (an open seal slows them at once)
	static constexpr float GAP_CONFIRM_TIME = 0.1f;   ///< [s]

	/**
	 * Start at contact.
	 *
	 * @param thrust_contact thrust at contact [hover fractions]; NaN when unknown
	 * @param speed_contact rotor speed at contact [fraction of the climb's]; NaN when unknown
	 */
	void start(const Config &config, float thrust_contact, float speed_contact)
	{
		_config = config;
		_speed_target = (std::isfinite(config.speed_target) && (config.speed_target > 0.f)) ? config.speed_target : NAN;
		_ramp_start = 0.f;
		_ramp_speed = std::isfinite(speed_contact) ? speed_contact : 1.f;
		_thrust_contact = std::isfinite(thrust_contact) ? thrust_contact : config.hold;
		// the speed loop runs from contact: start it at the thrust at contact
		_integrator = clamp(_thrust_contact - config.hold, -INTEGRATOR_LIMIT, INTEGRATOR_LIMIT);
		_loop_ran = false;
		_speed_lost = false;
		_hold_step = 0.f;
		_last_thrust = NAN;
		_last_time = NAN;
		_target = NAN;
		_resume_time = NAN;
		_resume_thrust = NAN;
		_topup_active = false;
		_topups = 0;
		_reseal_since = NAN;
		_target_before_topup = NAN;
		_thrust_before_topup = NAN;
		_leak_active = false;
		_seal_leaks = 0;
		_gap_high_since = NAN;
		_gap_baseline = 0.f;
		_gap_filtered = NAN;
		_hold_step_decay = HOLD_STEP_DECAY;
		_open_loop_topups = 0;
		_floor_bound = false;
		_floor_since = NAN;
		_loop_active = false;
		_thrust_lagged = NAN;
		_unload_sum = 0.f;
		_unload_count = 0;
		_unload = NAN;
		_events = 0;
		_seal_monitor.reset();
		_seal_monitor.setDrop(config.seal_drop);
		// the probe needs the speed loop: holding is a matter of rotor speed
		_speed_probe.start(0.f, config.probe && std::isfinite(_speed_target), config.probe_margin, config.probe_min);
		_detach_detector.reset();
		_moving_down.reset();
	}

	/**
	 * Hold again after a release that did not let go: the thrust eases back from the release thrust.
	 *
	 * @param time [s] since contact
	 * @param thrust release thrust [hover fractions]
	 */
	void resume(float time, float thrust)
	{
		_resume_time = time;
		_resume_thrust = thrust;
		// A top-up the release began in is over: left on, it would end by time on the first update, on the
		// contact thrust for a cycle and with the gap the release opened taken for the sensor's offset.
		_topup_active = false;
		// The loop takes over as after a dropout: its integrator was left where the hold stood, and the rotors
		// now turn at the release's speed.
		_loop_active = false;
		_floor_bound = false;
		_floor_since = NAN;
		_reseal_since = NAN;
		_gap_high_since = NAN;
		_leak_active = false;
		_seal_monitor.pause();
		_speed_probe.hold(time);
		_detach_detector.reset();
		_moving_down.reset();
		_last_time = time;
	}

	/** @return thrust [hover fractions] */
	float update(const Input &in)
	{
		_events = 0;
		const float t = in.time;
		const float dt = std::isfinite(_last_time) ? clamp(t - _last_time, 0.f, 0.1f) : 0.f;
		_last_time = t;

		const bool closed_loop = std::isfinite(_speed_target);
		const bool speed_valid = std::isfinite(in.speed);
		const bool gap_read = in.gap_valid && std::isfinite(in.gap);
		const float floor = (_config.floor > THRUST_MIN) ? ((_config.floor < THRUST_MAX) ? _config.floor : THRUST_MAX)
				    : THRUST_MIN;

		// the thrust as the rotors have followed it by now
		if (std::isfinite(in.thrust)) {
			_thrust_lagged = std::isfinite(_thrust_lagged) ? _thrust_lagged + (in.thrust - _thrust_lagged) * dt / (MOTOR_LAG + dt)
					 : in.thrust;
		}

		if (gap_read) {
			_gap_filtered = std::isfinite(_gap_filtered) ? _gap_filtered + (in.gap - _gap_filtered) * dt / (GAP_FILTER_TIME + dt)
					: in.gap;
		}

		// the target eases from the speed at contact (or at the end of a top-up) to the one held
		_target = closed_loop ? _ramp_speed + (_speed_target - _ramp_speed) * ease((t - _ramp_start) / RAMP_TIME) : NAN;
		float hold;
		float loop_hold = NAN; // what the speed loop asks for, before anything overrides it

		if (closed_loop && speed_valid) {
			// The loop taking over from a thrust it did not set (telemetry back after a dropout): from that thrust
			// and the rotors' speed now, as after a top-up. Its integrator stood still meanwhile and what it
			// carries has moved; the target may have, too.
			if (!_loop_active && std::isfinite(_last_thrust)) {
				_ramp_start = t;
				_ramp_speed = in.speed;
				_target = in.speed;
				_integrator = clamp(_last_thrust - _config.hold, -INTEGRATOR_LIMIT, INTEGRATOR_LIMIT);

				if (_speed_lost) {
					_events |= EVENT_SPEED_BACK;
				}
			}

			const float error = _target - in.speed;

			if (!std::isfinite(_integrator)) {
				_integrator = 0.f;
			}

			// the top-up overrides the thrust, and the floor holds it up: do not wind up meanwhile
			if (!_topup_active && !(_floor_bound && (error < 0.f))) {
				_integrator = clamp(_integrator + SPEED_KI * error * dt, -INTEGRATOR_LIMIT, INTEGRATOR_LIMIT);
			}

			hold = _config.hold + SPEED_KP * error + _integrator;
			loop_hold = hold;
			_loop_ran = true;
			_speed_lost = false;

		} else if (closed_loop && _loop_ran && std::isfinite(_last_thrust)) {
			// telemetry lost: hold the thrust the loop found last, which carries the battery's sag, the top-ups and
			// the probe
			if (!_speed_lost) {
				_speed_lost = true;
				_events |= EVENT_SPEED_LOST;
			}

			hold = _last_thrust;

		} else if (t < RAMP_TIME) {
			hold = _thrust_contact + (_config.hold - _thrust_contact) * ease(t / RAMP_TIME);

		} else {
			// open loop: the steps the top-ups added fade, so that a noisy gap does not ratchet the hold up for good
			if (!_topup_active && (_hold_step > 0.f)) {
				_hold_step = (_hold_step > _hold_step_decay * dt) ? _hold_step - _hold_step_decay * dt : 0.f;
			}

			hold = _config.hold + _hold_step;
		}

		_loop_active = closed_loop && speed_valid;
		// what the hold comes to once it has eased back: telemetry lost in the ease holds this, not the ease's thrust
		const float hold_settled = hold;

		// back from a release that did not let go, or from a top-up with no speed loop to bring it back: ease from
		// that thrust
		if (std::isfinite(_resume_time)) {
			if (t - _resume_time < RAMP_TIME) {
				hold = _resume_thrust + (hold - _resume_thrust) * ease((t - _resume_time) / RAMP_TIME);

			} else {
				_resume_time = NAN;
			}
		}

		// a leak in the seal, from the rotors slowing on the same thrust: seen before the gap is large enough for the
		// upward sensor. Not while a top-up overrides the thrust.
		bool leak_start = false;

		if ((t > START_DELAY) && !_topup_active && !std::isfinite(_resume_time)) {
			// On the floor the thrust is fixed and the rotors turn faster than the target: a leak shows against
			// what they turn at for their thrust then, as on a fixed thrust, not against a target they are well above.
			const float load = (std::isfinite(_thrust_lagged) && (_thrust_lagged > UNLOAD_MIN_THRUST))
					   ? std::sqrt(_thrust_lagged) : NAN;
			const bool leak = _seal_monitor.update(t, in.speed, _floor_bound ? NAN : _speed_target, load);
			leak_start = leak && !_leak_active;
			_leak_active = leak;

			if (leak_start) {
				_seal_leaks++;
			}

		} else {
			_seal_monitor.pause();
			_leak_active = false;
		}

		// how much faster the rotors turn sealed than they would on the same thrust in free air, where thrust goes
		// with the square of their speed (in the climb: speed 1 on the climb's thrust)
		if ((t > UNLOAD_START) && (t < UNLOAD_END) && !_topup_active && speed_valid && std::isfinite(in.thrust)
		    && (in.thrust > UNLOAD_MIN_THRUST) && std::isfinite(_config.climb_thrust) && (_config.climb_thrust > 0.f)) {
			_unload_sum += in.speed / std::sqrt(in.thrust / _config.climb_thrust);
			_unload_count++;

		} else if ((t >= UNLOAD_END) && !std::isfinite(_unload) && (_unload_count > 0)) {
			_unload = clamp(_unload_sum / static_cast<float>(_unload_count), 0.8f, 2.f);
			_events |= EVENT_UNLOAD;
		}

		// The probe lowers the hold until the rotors' speed shows a leak. Where they turn no faster sealed than in
		// free air (or it was not measured) there is nothing to show it, and the first sign would be the fall.
		if ((t >= UNLOAD_END) && (_speed_probe.state() == SpeedProbe::State::Settling) && !(_unload >= PROBE_UNLOAD_MIN)) {
			_speed_probe.start(t, false, _config.probe_margin, _config.probe_min);
			_events |= EVENT_PROBE_REFUSED;
		}

		// the gap beginning to open, the vehicle moving down, or the seal leaking: top up to the thrust at contact
		// until it seals again, and hold faster
		const float topup_gap = _config.topup_gap;
		// over what the sensor reads sealed, where a top-up has shown that (its offset)
		const bool gap_high = (topup_gap > 0.f) && gap_read && (in.gap - _gap_baseline > topup_gap);

		if (!gap_high) {
			_gap_high_since = NAN;

		} else if (!std::isfinite(_gap_high_since)) {
			_gap_high_since = t;
		}

		const bool monitor_running = speed_valid && closed_loop && (_config.seal_drop > 0.f) && (t > START_DELAY);
		const float shortfall = _seal_monitor.shortfall();
		const bool rotors_slow = std::isfinite(shortfall) && (shortfall > 0.5f * _config.seal_drop);
		const bool gap_confirmed = gap_high && (!monitor_running || rotors_slow || (t - _gap_high_since >= GAP_CONFIRM_TIME));
		const bool moving_down = _moving_down.update(t, in.down_speed_valid && std::isfinite(in.down_speed)
					 && (in.down_speed > TOPUP_DOWN_SPEED), TOPUP_DOWN_TIME);
		const bool gap_opening = (topup_gap > 0.f) && (gap_confirmed || moving_down);
		const bool topup_start = (t > START_DELAY) && !_topup_active && (gap_opening || leak_start);

		if (topup_start) {
			_topup_active = true;
			_topups++;
			_reseal_since = NAN;
			_topup_since = t;
			_target_before_topup = _speed_target;
			_thrust_before_topup = _last_thrust;

			if (_speed_probe.probing()) {
				// the probe found the lowest holding speed: hold a margin above it
				_speed_target = _speed_probe.update(t, _speed_target, true);
				_events |= EVENT_PROBE_FOUND;

			} else if (closed_loop && (_loop_ran || speed_valid)) {
				// never down: on the floor the target can stand over the climb's speed
				const float most = (targetMax() > _speed_target) ? targetMax() : _speed_target;
				_speed_target = (_speed_target + TOPUP_STEP < most) ? _speed_target + TOPUP_STEP : most;

			} else {
				// no speed loop, or one that has had no speed since contact: a target nothing is held to raises
				// nothing, the thrust does
				_hold_step = (_hold_step + TOPUP_STEP_THRUST < HOLD_STEP_MAX) ? _hold_step + TOPUP_STEP_THRUST : HOLD_STEP_MAX;
				_hold_step_decay = (_open_loop_topups == 0) ? HOLD_STEP_DECAY : 0.5f * _hold_step_decay;
				_open_loop_topups++;
			}

			_events |= gap_opening ? (gap_confirmed ? EVENT_TOPUP_GAP : EVENT_TOPUP_DOWN) : EVENT_TOPUP_LEAK;

		} else if (closed_loop && !_topup_active && speed_valid) {
			const bool was_probing = _speed_probe.probing();

			if (std::isfinite(_floor_since) && (t - _floor_since >= FLOOR_TIME)) {
				// The thrust is on its floor, the rotors turning faster than the target on the least the hold may
				// give (a ceiling that unloads them more than the target allows for). A target they are over holds
				// nothing: no leak shows against it, a top-up that raises it raises no thrust, and a probe lowering
				// it changes nothing. So the speed the floor gives is the target from here, a little over it, and
				// the loop runs from the floor's thrust. The probe, if it ran, ends there.
				_speed_probe.stop();
				const float on_floor = in.speed + FLOOR_TARGET_MARGIN;

				// (not held to targetMax(): it is the speed the rotors do turn at, on the least thrust there is)
				if (on_floor > _speed_target) {
					_speed_target = on_floor;
				}

				_ramp_start = t;
				_ramp_speed = in.speed;
				_integrator = clamp(floor - _config.hold, -INTEGRATOR_LIMIT, INTEGRATOR_LIMIT);
				_floor_since = NAN;

				if (!was_probing) {
					_events |= EVENT_FLOOR_HOLD;
				}

			} else {
				_speed_target = _speed_probe.update(t, _speed_target, false);
			}

			if (!was_probing && _speed_probe.probing()) {
				_events |= EVENT_PROBE_START;

			} else if (was_probing && !_speed_probe.probing()) {
				_events |= EVENT_PROBE_FLOOR;
			}

		} else {
			// the probe waits while a top-up overrides the thrust, and without the rotors' speed: it would lower a
			// target nothing is held to, with no seal monitor to stop it
			_speed_probe.hold(t);
		}

		bool resealed = false;

		if (_topup_active) {
			// under the gap that starts a top-up, by half of it where that is the less: a reading between the two
			// ended the top-up as sealed and began the next
			const float reseal_gap = ((topup_gap > 0.f) && (0.5f * topup_gap < RESEAL_GAP)) ? 0.5f * topup_gap : RESEAL_GAP;
			const bool closed = gap_read && (in.gap - _gap_baseline < reseal_gap);
			// Sealed, the rotors turn faster than in free air on the same thrust, by the unloading measured; open,
			// as in free air. Nearer the first than the second on the thrust they are given now, they show the
			// seal back when the sensor cannot: no reading this close, or a gap read that is not there
			// (PERCH_TOP_OFF a few millimetres off). Only where they showed it at all.
			const bool free_air_known = (_unload >= PROBE_UNLOAD_MIN) && std::isfinite(_config.climb_thrust)
						    && (_config.climb_thrust > 0.f) && std::isfinite(in.thrust) && (in.thrust > UNLOAD_MIN_THRUST);
			const bool rotors_sealed = speed_valid && free_air_known
						   && (in.speed > (1.f + 0.5f * (_unload - 1.f)) * std::sqrt(in.thrust / _config.climb_thrust));
			bool ended = false;

			if (closed || rotors_sealed) {
				if (!std::isfinite(_reseal_since)) {
					_reseal_since = t;
				}

				if (t - _reseal_since > RESEAL_TIME) {
					ended = true;
					_events |= EVENT_RESEALED;
				}

			} else {
				_reseal_since = NAN;
			}

			if (!ended && (t - _topup_since > TOPUP_MAX_TIME)) {
				ended = true;
				_events |= EVENT_TOPUP_TIMEOUT;
			}

			if (ended) {
				_topup_active = false;
				resealed = true;

				// A gap still read with the top-up over is the sensor's offset, not an opening: the next top-up and
				// the detachment are judged over it. From the reading low-passed, and no more than an offset can be.
				if (gap_read && !closed && std::isfinite(_gap_filtered) && (_gap_filtered > _gap_baseline)) {
					_gap_baseline = (_gap_filtered < GAP_BASELINE_MAX) ? _gap_filtered : GAP_BASELINE_MAX;
				}

				// seen sealed: what the rotors turn at from here is what a seal has them turn at
				if (_events & EVENT_RESEALED) {
					_seal_monitor.rebase();
				}
			}

			hold = (hold > _thrust_contact) ? hold : _thrust_contact;

			// With the speed loop the thrust comes back down on the rotors' speed. Without it (no telemetry) it
			// stepped from the top-up's thrust to the hold in one cycle, a third of hover: eased, as after contact.
			if (ended && !(closed_loop && speed_valid)) {
				_resume_time = t;
				_resume_thrust = hold;
			}

		} else if (gap_read && std::isfinite(_gap_filtered) && (_gap_filtered < _gap_baseline)) {
			// the sensor reads less than the offset taken: it was not all offset
			_gap_baseline = (_gap_filtered > 0.f) ? _gap_filtered : 0.f;
		}

		float thrust = clamp(hold, floor, THRUST_MAX);
		// the speed loop asking for less than the floor (not the thrust easing back from a release)
		_floor_bound = !_topup_active && !std::isfinite(_resume_time) && std::isfinite(loop_hold) && (loop_hold < floor);

		if (!_floor_bound) {
			_floor_since = NAN;

		} else if (!std::isfinite(_floor_since)) {
			_floor_since = t;
		}

		if (!std::isfinite(thrust)) {
			// never zero and never not a number on the ceiling: the thrust that held last, else contact's
			thrust = std::isfinite(_last_thrust) ? _last_thrust : _thrust_contact;
			_integrator = 0.f;
			_events |= EVENT_THRUST_INVALID;
		}

		if (!_topup_active) {
			// easing back, the thrust it eases to
			_last_thrust = (std::isfinite(_resume_time) && std::isfinite(hold_settled)) ? clamp(hold_settled, floor, THRUST_MAX)
				       : thrust;
		}

		if (resealed && closed_loop) {
			if (speed_valid) {
				// back down to the raised hold as after contact: the target eases from the speed now, the loop starts
				// from the thrust now. Resuming the loop where it was kicked the thrust down on the rotors' speed from
				// the top-up, and the seal leaked again (the top-ups then followed each other).
				_ramp_start = t;
				_ramp_speed = in.speed;
				_integrator = clamp(thrust - _config.hold, -INTEGRATOR_LIMIT, INTEGRATOR_LIMIT);

			} else if (std::isfinite(_target_before_topup) && (_target_before_topup > 0.f) && std::isfinite(_thrust_before_topup)) {
				// telemetry lost: the thrust that held before, scaled to the raised target (thrust going with the
				// square of rotor speed)
				const float ratio = _speed_target / _target_before_topup;
				_last_thrust = clamp(_thrust_before_topup * ratio * ratio, THRUST_MIN, THRUST_MAX);
			}
		}

		// came off the ceiling (a bump, too little thrust)
		_detach_detector.setDetachGap(_topup_active ? TOPUP_DETACH_GAP : DETACH_GAP);

		if ((t > START_DELAY) && _detach_detector.update(t, in.gap_new, gap_read, in.gap - _gap_baseline,
				(in.down_speed_valid && std::isfinite(in.down_speed)) ? in.down_speed : 0.f, rotors_slow)) {
			_events |= EVENT_DETACHED;
		}

		return thrust;
	}

	/** Events of the last update (Event bits). */
	uint16_t events() const { return _events; }

	/** Whether the detachment of the last update was called on the gap, not on the fall. */
	bool detachedByGap() const { return _detach_detector.byGap(); }

	/**
	 * The most the speed target may be: the climb's speed, or what the thrust at contact turns sealed rotors at
	 * where that is more (a ceiling that unloads them much: on the thrust floor they already turn faster than the
	 * climb's).
	 */
	float targetMax() const
	{
		if (std::isfinite(_unload) && std::isfinite(_config.climb_thrust) && (_config.climb_thrust > 0.f)
		    && std::isfinite(_thrust_contact) && (_thrust_contact > 0.f)) {
			const float sealed = _unload * std::sqrt(_thrust_contact / _config.climb_thrust);
			return (sealed > 1.f) ? sealed : 1.f;
		}

		return 1.f;
	}

	bool topupActive() const { return _topup_active; }
	uint16_t topups() const { return _topups; }
	uint16_t sealLeaks() const { return _seal_leaks; }
	bool closedLoop() const { return std::isfinite(_speed_target); }
	bool speedLost() const { return _speed_lost; }

	/** Rotor speed held [fraction of the climb's]; NaN on open-loop thrust. */
	float speedTarget() const { return _speed_target; }

	/** Rotor speed target now, eased from contact; NaN on open-loop thrust. */
	float target() const { return _target; }

	/** Target less measured rotor speed at the last update (see SealMonitor). */
	float shortfall() const { return _seal_monitor.shortfall(); }

	/** Rotor speed sealed over that on the same thrust in free air; NaN until measured. */
	float unload() const { return _unload; }

	/** Thrust that held last outside a top-up [hover fractions]. */
	float lastThrust() const { return _last_thrust; }

	/** [m] gap the upward sensor reads sealed, where a top-up has shown that; 0 otherwise. */
	float gapBaseline() const { return _gap_baseline; }

	/** Keep what an earlier contact found (the same sensor, the same ceiling): after start(). */
	void keepGapBaseline(float baseline)
	{
		_gap_baseline = std::isfinite(baseline) ? clamp(baseline, 0.f, GAP_BASELINE_MAX) : 0.f;
	}

	/** [hover fractions] what the open-loop top-ups add now. */
	float holdStep() const { return _hold_step; }

	SpeedProbe::State probeState() const { return _speed_probe.state(); }
	float probeFound() const { return _speed_probe.found(); }

private:
	Config _config{};
	float _speed_target{NAN};
	float _ramp_start{0.f};   ///< [s] the target eases from _ramp_speed from here
	float _ramp_speed{1.f};
	float _thrust_contact{NAN};
	float _integrator{0.f};
	bool _loop_ran{false};
	bool _speed_lost{false};
	float _hold_step{0.f};
	float _last_thrust{NAN};
	float _last_time{NAN};
	float _target{NAN};
	float _resume_time{NAN};
	float _resume_thrust{NAN};
	bool _topup_active{false};
	uint16_t _topups{0};
	float _reseal_since{NAN};
	float _topup_since{NAN};
	float _target_before_topup{NAN};
	float _thrust_before_topup{NAN};
	bool _leak_active{false};
	uint16_t _seal_leaks{0};
	float _gap_high_since{NAN};
	float _gap_baseline{0.f}; ///< [m] gap the sensor reads sealed
	float _gap_filtered{NAN}; ///< [m] the gap read, low-passed
	float _hold_step_decay{HOLD_STEP_DECAY}; ///< [hover fractions per second] how fast the open-loop steps fade now
	int _open_loop_topups{0};
	bool _floor_bound{false}; ///< the speed loop asked for less than the floor at the last update
	float _floor_since{NAN};  ///< [s] since when
	float _thrust_lagged{NAN}; ///< [hover fractions] the thrust as the rotors have followed it
	bool _loop_active{false}; ///< the speed loop set the thrust at the last update
	float _unload_sum{0.f};
	int _unload_count{0};
	float _unload{NAN};
	uint16_t _events{0};
	SealMonitor _seal_monitor{};
	SpeedProbe _speed_probe{};
	DetachDetector _detach_detector{};
	Persistence _moving_down{};
};

/**
 * Letting go of the ceiling, confirmed.
 *
 * The thrust drops to the release thrust. The vehicle has let go once the gap
 * reads above detach_gap, or once it has gained down_speed since the start (so
 * a biased estimate does not count) for down_time; the brake may follow once
 * it has let go and min_time has passed. Not let go by confirm_time, the
 * thrust steps down by step every step_time to floor; still held step_time
 * after reaching it, the release has failed. With neither the upward sensor
 * nor a vertical speed to tell, it goes by time alone.
 */
class Release
{
public:
	struct Config {
		float thrust{0.45f};      ///< [hover fractions]
		float min_time{0.2f};     ///< [s] at the release thrust at least
		float confirm_time{0.3f}; ///< [s] to let go before the thrust steps down
		float step{0.1f};         ///< [hover fractions]
		float step_time{0.2f};    ///< [s]
		float floor{0.3f};        ///< [hover fractions]
		float detach_gap{0.01f};  ///< [m]
		float down_speed{0.1f};   ///< [m/s]
		float down_time{0.05f};   ///< [s]
	};

	enum class State {
		Releasing,
		LetGo,
		Held,
	};

	/**
	 * @param down_speed [m/s] downward speed estimate at the start (attached: the estimate's bias); NaN when invalid
	 */
	void start(const Config &config, float down_speed)
	{
		_config = config;
		_state = State::Releasing;
		_thrust = config.thrust;
		_down_speed_start = std::isfinite(down_speed) ? down_speed : 0.f;
		_let_go_seen = false;
		_gap_open = false;
		_timed = false;
		_floor_since = NAN;
		_falling.reset();
	}

	/** The vertical speed estimate was reset by delta (down positive): the speed it began on goes along. */
	void speedReset(float delta) { _down_speed_start += std::isfinite(delta) ? delta : 0.f; }

	/**
	 * @param time [s] since the release began
	 * @param sensor_alive whether the upward sensor is reporting (a gap, or out of range)
	 * @param gap_valid whether it reads a valid gap
	 * @param gap [m]
	 * @param down_speed_valid whether the vertical speed estimate is valid
	 * @param down_speed [m/s] downward speed estimate
	 */
	State update(float time, bool sensor_alive, bool gap_valid, float gap, bool down_speed_valid, float down_speed)
	{
		if (_state != State::Releasing) {
			return _state;
		}

		const bool speed_known = down_speed_valid && std::isfinite(down_speed);
		const bool falling = speed_known && (down_speed - _down_speed_start > _config.down_speed);

		// The gap as it reads now, not as it once read: a release begun a moment before the top reached the
		// ceiling sees a gap, and the suction has the vehicle on a moment later. Taken as let go then, it was
		// braked on the ceiling. Kept between readings; a fall seen stays seen.
		if (gap_valid && std::isfinite(gap)) {
			_gap_open = gap > _config.detach_gap;
		}

		if (_falling.update(time, falling, _config.down_time)) {
			_let_go_seen = true;
		}

		if (_let_go_seen || _gap_open) {
			if (time >= _config.min_time) {
				_state = State::LetGo;
			}

			return _state;
		}

		if (!sensor_alive && !speed_known) {
			// nothing tells whether it has let go: by time
			if (time >= _config.min_time) {
				_timed = true;
				_state = State::LetGo;
			}

			return _state;
		}

		if ((time > _config.confirm_time) && (_config.step_time > 0.f)) {
			const int steps = 1 + static_cast<int>((time - _config.confirm_time) / _config.step_time);
			const float stepped = _config.thrust - static_cast<float>(steps) * _config.step;
			_thrust = (stepped > _config.floor) ? stepped : _config.floor;

			if (_thrust <= _config.floor) {
				if (!std::isfinite(_floor_since)) {
					_floor_since = time;
				}

				if (time - _floor_since >= _config.step_time) {
					_state = State::Held;
				}
			}
		}

		return _state;
	}

	State state() const { return _state; }

	/** Release thrust now [hover fractions]. */
	float thrust() const { return _thrust; }

	/** Let go by time alone, without a sensor to confirm it. */
	bool timed() const { return _timed; }

private:
	Config _config{};
	State _state{State::Releasing};
	float _thrust{NAN};
	float _down_speed_start{0.f};
	bool _let_go_seen{false}; ///< it fell
	bool _gap_open{false};    ///< the gap reads open now
	bool _timed{false};
	float _floor_since{NAN};
	Persistence _falling{};
};

/**
 * Arresting the fall after the release, and measuring the hover thrust.
 *
 * The thrust is the feed-forward plus speed_gain times the downward speed gained
 * since the release began (so a biased estimate does not count), within [min,
 * max]; without a vertical speed, the feed-forward alone. It ends once the fall
 * has stopped, after min_time, or at max_time. Clear of the ceiling, with the
 * rotors settled and the vehicle nearly still, the hover thrust is measured:
 * in free air the thrust over the specific force it gives is the hover thrust
 * over gravity, whatever the battery's voltage.
 */
class Brake
{
public:
	struct Config {
		float thrust{1.04f};       ///< feed-forward [hover fractions]
		float speed_gain{0.4f};    ///< [hover fractions per m/s]
		float min{0.6f};           ///< [hover fractions]
		float max{1.8f};           ///< [hover fractions]
		float stop_speed{0.1f};    ///< [m/s] the fall has stopped below this
		float min_time{0.3f};      ///< [s]
		float max_time{0.6f};      ///< [s]
		float settle_time{0.15f};  ///< [s] for the rotors to spin up before the hover thrust is measured
		float clearance{0.05f};    ///< [m] below the ceiling before it is measured
		float measure_speed{0.3f}; ///< [m/s] vertical speed under which it is measured
		int min_samples{5};
	};

	/**
	 * @param down_speed_reference [m/s] downward speed estimate when the release began; NaN when invalid
	 */
	void start(const Config &config, float down_speed_reference)
	{
		_config = config;
		_down_speed_reference = std::isfinite(down_speed_reference) ? down_speed_reference : 0.f;
		_done = false;
		_thrust_sum = 0.f;
		_force_sum = 0.f;
		_samples = 0;
	}

	/** The vertical speed estimate was reset by delta (down positive): the speed it is judged from goes along. */
	void speedReset(float delta) { _down_speed_reference += std::isfinite(delta) ? delta : 0.f; }

	/**
	 * @param time [s] since the brake began
	 * @param down_speed_valid whether the vertical speed estimate is valid
	 * @param down_speed [m/s] downward speed estimate
	 * @param clearance [m] below the ceiling (the gap, or the drop since the release); NaN when unknown
	 * @param thrust_applied collective thrust applied [hover fractions]; NaN when unknown
	 * @param specific_force [m/s^2] upward specific force along the body's vertical axis; NaN when unknown
	 * @return thrust [hover fractions]
	 */
	float update(float time, bool down_speed_valid, float down_speed, float clearance, float thrust_applied,
		     float specific_force)
	{
		const bool speed_known = down_speed_valid && std::isfinite(down_speed);
		const float gained = speed_known ? down_speed - _down_speed_reference : NAN;
		const float thrust = speed_known ? clamp(_config.thrust + _config.speed_gain * gained, _config.min, _config.max)
				     : _config.thrust;

		if ((time >= _config.settle_time) && std::isfinite(clearance) && (clearance > _config.clearance)
		    && speed_known && (std::fabs(gained) < _config.measure_speed)
		    && std::isfinite(thrust_applied) && (thrust_applied > 0.f)
		    && std::isfinite(specific_force) && (specific_force > 0.f)) {
			_thrust_sum += thrust_applied;
			_force_sum += specific_force;
			_samples++;
		}

		// done at the longest, once the fall has stopped, and at once when the vehicle is on its way back up: this
		// close under a ceiling a brake that overshoots (a hover thrust taken too high) seals it on again
		if ((time >= _config.max_time)
		    || ((time >= _config.min_time) && speed_known && (std::fabs(gained) < _config.stop_speed))
		    || (speed_known && (gained < -_config.stop_speed))) {
			_done = true;
		}

		return thrust;
	}

	bool done() const { return _done; }

	/** Hover thrust measured [hover fractions]; NaN when not measured. */
	float hover() const
	{
		return ((_samples >= _config.min_samples) && (_force_sum > 0.f)) ? _thrust_sum / _force_sum * GRAVITY : NAN;
	}

private:
	Config _config{};
	float _down_speed_reference{0.f};
	bool _done{false};
	float _thrust_sum{0.f};
	float _force_sum{0.f};
	int _samples{0};
};

/**
 * Whether the vehicle is on the ceiling, or not yet seen clear of it.
 *
 * Attached from contact. Neither the release nor the brake shows the vehicle
 * clear: a brake that overshoots seals it on again. The catch after them does,
 * when the upward sensor reads the ceiling a clear gap above the vehicle again:
 * in new readings spanning a time, with the gap still clear a look-ahead later
 * at the speed the vehicle rises. A reading at or under the gap, or none,
 * starts the evidence again, and it is a new reading that ends it. The height estimate is no evidence: called clear
 * wrongly, a sealed vehicle is given to flight modes that cannot let go, while
 * called clear late it is only this module that flies it a little longer.
 */
class Attachment
{
public:
	struct Config {
		float clear_gap{0.08f};  ///< [m] off the ceiling and out of its pull
		float clear_time{0.2f};  ///< [s] the readings must span
		int clear_readings{3};   ///< new readings it takes
		float look_ahead{0.5f};  ///< [s] the gap must still be clear after, at the vehicle's upward speed
	};

	Attachment() = default;
	explicit Attachment(const Config &config) : _config(config) {}

	/** Not attached: a perch starts, or the vehicle is given to another mode. */
	void reset()
	{
		_attached = false;
		restart();
	}

	/** Contact: attached until the catch has seen the vehicle clear. */
	void contact()
	{
		_attached = true;
		restart();
	}

	/**
	 * The catch, after the release and the brake.
	 *
	 * @param time [s] monotonic time
	 * @param reading_new whether an upward reading arrived since the last call, valid or not
	 * @param gap_valid whether the latest reading is a valid gap
	 * @param gap [m]
	 * @param down_speed_valid whether the vertical speed estimate is valid
	 * @param down_speed [m/s] vertical speed estimate, positive down
	 */
	void update(float time, bool reading_new, bool gap_valid, float gap, bool down_speed_valid, float down_speed)
	{
		if (!_attached) {
			return;
		}

		const float rise = (down_speed_valid && (down_speed < 0.f)) ? -down_speed : 0.f;

		if (!gap_valid || !(gap - rise * _config.look_ahead > _config.clear_gap)) {
			restart();
			return;
		}

		// only on a new reading: the last one stays valid for a while after a sensor has gone quiet
		if (!reading_new) {
			return;
		}

		if (_readings == 0) {
			_since = time;
		}

		_readings++;

		if ((_readings >= _config.clear_readings) && (time - _since >= _config.clear_time)) {
			_attached = false;
		}
	}

	bool attached() const { return _attached; }

private:
	void restart()
	{
		_readings = 0;
		_since = NAN;
	}

	Config _config{};
	bool _attached{false};
	int _readings{0};
	float _since{NAN};
};

/**
 * The vehicle offered back to the offboard source that asked for the perch.
 *
 * After the catch the vehicle is held and offered. The source takes it by
 * sending its own setpoints again, and the holding stops at once, so that no
 * cycle goes without setpoints. A source that sends none for a time has gone:
 * the vehicle is to land instead.
 */
class HandBack
{
public:
	enum class State : uint8_t {
		Idle,    ///< not offered
		Offered, ///< held for the source
		Taken,   ///< the source sends its setpoints: stop
		Expired, ///< no source: land
	};

	struct Config {
		float wait{3.f}; ///< [s] for the source to take the vehicle
	};

	HandBack() = default;
	explicit HandBack(const Config &config) : _config(config) {}

	void reset()
	{
		_state = State::Idle;
		_since = NAN;
	}

	/**
	 * Offers the vehicle (once: later calls change nothing) and follows the offer.
	 *
	 * @param time [s] monotonic time
	 * @param source_sending whether another source's offboard setpoints arrive
	 */
	State update(float time, bool source_sending)
	{
		if (_state == State::Idle) {
			_state = State::Offered;
			_since = time;

		} else if (_state == State::Offered) {
			if (source_sending) {
				_state = State::Taken;

			} else if (time - _since > _config.wait) {
				_state = State::Expired;
			}
		}

		return _state;
	}

	bool offered() const { return _state == State::Offered; }

private:
	Config _config{};
	State _state{State::Idle};
	float _since{NAN};
};

} // namespace ceiling_perch
