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


#include "CeilingPerch.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

using namespace ceiling_perch;
using matrix::Eulerf;
using matrix::Quatf;

ModuleBase::Descriptor CeilingPerch::desc{task_spawn, custom_command, print_usage};

namespace
{
constexpr hrt_abstime LOOP_INTERVAL = 10_ms;    // setpoint stream, as fast as a companion's
constexpr hrt_abstime SENSOR_TIMEOUT = 300_ms;  // no upward message for this long: the sensor is silent
constexpr hrt_abstime FLOOR_SENSOR_TIMEOUT = 1_s; // no downward message for this long: no downward sensor
constexpr hrt_abstime ESC_TIMEOUT = 100_ms;     // an ESC's speed older than this, by its own time stamp, is stale
constexpr float DRIVEN_THRUST = 0.02f;          // collective thrust above which a rotor at zero is not believed
constexpr float HOLD_FLOOR_MARGIN = 0.03f;      // [hover fractions] the hold never comes this close to the release thrust
constexpr float SEALED_GAP = 0.003f;            // [m] gap read as closed
constexpr float SEALED_THRUST = 0.9f;           // [hover fractions] staying up on less than this, something holds the vehicle
constexpr float SEALED_SPEED = 0.05f;           // [m/s]
constexpr float SEALED_TIME = 0.5f;             // [s]
// PX4 forces a module out 5 s after its stop: one it asks for has this for the release, the brake and the
// hand-over. 'ceiling_perch stop' with a perch flying does not go that way (stopWhenClear): it has this from the
// vehicle being off the ceiling.
constexpr hrt_abstime EXIT_TIMEOUT = 3_s;
constexpr float TAKEOFF_LIMIT_STEP = 0.05f;     // [m] a ceiling read on the way up lowers the take-off by this or more
constexpr float STOP_CATCH_TIME = 2.f;          // [s] of the catch at the most before 'stop' hands the vehicle over
constexpr float STOP_CATCH_HEIGHT = 0.1f;       // [m] or the catch reached to within this,
constexpr float STOP_CATCH_SPEED = 0.2f;        // [m/s] slower than this
constexpr hrt_abstime HANDOVER_RETRY = 500_ms;  // stopped: before asking for the next mode while one is refused

constexpr float ENGAGE_STREAM_TIME = 0.5f;      // [s] offboard heartbeat before asking for offboard
constexpr hrt_abstime OFFBOARD_SOURCE_TIMEOUT = 500_ms; // an offboard_control_mode this fresh: its source is live
// A ceiling_perch_command older than this is not acted on. Well under the time its sender waits for the perch to
// report itself, so that a perch it has given up on does not start after all.
constexpr hrt_abstime COMMAND_TIMEOUT = 200_ms;
constexpr float HAND_OVER_SPEED = 0.3f;         // [m/s] horizontal speed above which an offboard source's vehicle is not taken
constexpr float OFFBOARD_RETRY_TIME = 1.f;      // [s] between the requests for offboard
constexpr int OFFBOARD_REQUESTS = 2;
constexpr float OFFBOARD_WAIT = 2.f;            // [s] for offboard after the first request
constexpr float ARM_WAIT = 2.f;                 // [s] for arming after the one request
constexpr float TAKEOFF_RAMP_TIME = 4.f;        // [s] eased climb to the take-off height
constexpr float TAKEOFF_TIME = 7.f;             // [s] ramp, then settle in hover
constexpr float TAKEOFF_MARGIN = 0.1f;          // [m] the take-off ends this far below the creep gap
constexpr float TAKEOFF_MIN_HEIGHT = 0.3f;      // [m]
constexpr float TAKEOFF_SETTLE_TIME = 1.f;      // [s] after the take-off ramp before the hover thrust is measured
constexpr float SPEED_CHECK_WAIT = 20.f;        // [s] after the take-off for the vertical speed to agree
constexpr float CLIMB_RAMP_TIME = 1.f;          // [s] eased start of the climb
constexpr float CLIMB_TIMEOUT = 30.f;           // [s] no ceiling found
constexpr int CLIMB_SAMPLES_MIN = 50;           // samples (0.5 s) of the steady climb for the hover thrust and rotor speed
constexpr float CREEP_TIMEOUT_MARGIN = 5.f;     // [s] the creep may take twice its time, and this
constexpr float SLOW_DOWN_TIME = 0.5f;          // [s] for the climb to slow to the creep
constexpr float SLOW_DOWN_MARGIN = 0.05f;       // [m]
// Pinned to the ceiling the vehicle cannot rotate, so an attitude error only winds up the rate integrators (the
// motors drift apart and kick it at release). After this time the attitude setpoint follows the measured attitude:
// attitude control idles while perched.
constexpr float FOLLOW_ATTITUDE_AFTER = 0.3f;   // [s]
constexpr float RELEASE_CONFIRM_MARGIN = 0.1f;  // [s] after PERCH_REL_T for the release to let go
constexpr float RELEASE_RETRY_TIME = 5.f;       // [s] after a release that did not let go
constexpr float CATCH_TIME = 4.f;               // [s] held below the ceiling before landing
constexpr float HANDOVER_CATCH_TIME = 1.f;      // [s] before handing over to the pilot
constexpr float CATCH_PLACE_TIME = 1.f;         // [s] into the catch by which the upward sensor has placed it, or will not
constexpr float HANDOVER_WAIT = 1.f;            // [s] for Position mode
constexpr float CATCH_MIN_GAP = 0.05f;          // [m] gap the first reading after the release must show
constexpr float CATCH_GAP_MAX = 1.f;            // [m] PERCH_CATCH_GAP above this is a mistake
constexpr float RESEAL_BRAKE_TIME = 0.1f;       // [s] the gap read closed in the brake after a detach: sealed on again
constexpr int RESEALS_MAX = 3;                  // times it may perch on from there
// held up in the catch: this far above it, this still, on this little thrust (of hover), for this long
constexpr float CATCH_HELD_HEIGHT = 0.1f;       // [m]
constexpr float CATCH_HELD_SPEED = 0.05f;       // [m/s]
constexpr float CATCH_HELD_THRUST = 0.8f;
constexpr float CATCH_HELD_TIME = 1.f;          // [s]
constexpr float CATCH_HELD_REFERENCE = 0.9f;    // hover thrust taken this much lower each time it seals on again
constexpr float CATCH_TOUCH_GAP = 0.003f;       // [m] the upward sensor reading the top touching, in the catch
constexpr float LAND_MODE_WAIT = 1.f;           // [s] for the land mode, then a descent on velocity setpoints
constexpr float LAND_SPEED = 0.3f;              // [m/s] that descent
constexpr float LANDED_DISARM_TIME = 1.f;       // [s] landed on that descent before disarming
constexpr float LAND_TIMEOUT = 60.f;            // [s]
constexpr float SPEED_AGREEMENT = 0.1f;         // [m/s] vertical speed estimate against the downward sensor
constexpr float SPEED_AGREEMENT_TIME = 5.f;     // [s] it must have agreed for
constexpr float SPEED_MISMATCH = 0.2f;          // [m/s] against the upward sensor in the climb: stop
constexpr float SPEED_UNUSABLE = 0.3f;          // [m/s] against the downward sensor in the take-off: land
constexpr float SPEED_MISMATCH_TIME = 1.f;      // [s]
constexpr float HOVER_THRUST_MIN = 0.05f;       // plausible hover thrusts
constexpr float HOVER_THRUST_MAX = 0.9f;

const char *phaseName(uint8_t phase)
{
	switch (phase) {
	case ceiling_perch_status_s::PHASE_IDLE: return "idle";

	case ceiling_perch_status_s::PHASE_ENGAGE: return "engage";

	case ceiling_perch_status_s::PHASE_TAKEOFF: return "takeoff";

	case ceiling_perch_status_s::PHASE_CLIMB: return "climb";

	case ceiling_perch_status_s::PHASE_CREEP: return "creep";

	case ceiling_perch_status_s::PHASE_PERCHED: return "perched";

	case ceiling_perch_status_s::PHASE_RELEASE: return "release";

	case ceiling_perch_status_s::PHASE_BRAKE: return "brake";

	case ceiling_perch_status_s::PHASE_CATCH: return "catch";

	case ceiling_perch_status_s::PHASE_LAND: return "land";

	case ceiling_perch_status_s::PHASE_DONE: return "done";

	default: return "unknown";
	}
}
// After which ends of a perch the vehicle goes back to the offboard source that asked for it: the ones a sound
// vehicle with sound sensors comes out of. After the others it lands, as it does without a source.
bool handBackAfter(uint8_t reason)
{
	return (reason == ceiling_perch_status_s::RELEASE_TIME) || (reason == ceiling_perch_status_s::RELEASE_COMMAND)
	       || (reason == ceiling_perch_status_s::RELEASE_DETACHED) || (reason == ceiling_perch_status_s::RELEASE_NO_CEILING);
}
} // namespace

CeilingPerch::CeilingPerch() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

CeilingPerch::~CeilingPerch()
{
	if (_mavlink_log_pub != nullptr) {
		orb_unadvertise(_mavlink_log_pub);
	}

	perf_free(_loop_perf);
}

bool CeilingPerch::init()
{
	ScheduleOnInterval(LOOP_INTERVAL);
	return true;
}

bool CeilingPerch::active() const
{
	return (_phase != ceiling_perch_status_s::PHASE_IDLE) && (_phase != ceiling_perch_status_s::PHASE_DONE);
}

bool CeilingPerch::nearCeiling() const
{
	// The last of the way up: the suction pulls the vehicle on from here, and it can be sealed before contact is
	// called (0.1 to 0.3 s stopped, 0.5 s not climbing against something the sensor did not show). Reported as
	// attached from here on, so that the commander stands back as on the ceiling, and whatever ends the approach
	// from here lets go as from a perch.
	const bool creep = (_phase == ceiling_perch_status_s::PHASE_CREEP);
	const bool climb = (_phase == ceiling_perch_status_s::PHASE_CLIMB);
	return (creep && _contact_detector.near()) || ((climb || creep) && _stall_detector.pending());
}

bool CeilingPerch::modeAskedFor() const
{
	// The commander keeps the vehicle in offboard mode while it is reported attached, and the mode the pilot or a
	// ground station asked for waits there until this module has let go.
	return inOffboard() && (_vehicle_status.nav_state_user_intention != vehicle_status_s::NAVIGATION_STATE_OFFBOARD);
}

bool CeilingPerch::failsafeWaiting() const
{
	// While the vehicle is reported attached the commander holds back the failsafes that can wait, since none of
	// their modes could let go, and says here when one would act: it does once this module has let go.
	return inOffboard()
	       && (_vehicle_status.failsafe_defer_state == vehicle_status_s::FAILSAFE_DEFER_STATE_WOULD_FAILSAFE);
}

bool CeilingPerch::hoverThrustPlausible(float thrust)
{
	return (thrust > HOVER_THRUST_MIN) && (thrust < HOVER_THRUST_MAX);
}

bool CeilingPerch::sensorAlive(const hrt_abstime now) const
{
	return (_sensor_timestamp != 0) && (now <= _sensor_timestamp + SENSOR_TIMEOUT);
}

bool CeilingPerch::floorSensorAlive(const hrt_abstime now) const
{
	return (_floor_timestamp != 0) && (now <= _floor_timestamp + FLOOR_SENSOR_TIMEOUT);
}

bool CeilingPerch::speedAgreed(const hrt_abstime now) const
{
	return !_floor_check || (floorSensorAlive(now) && (_floor_agreed_for >= SPEED_AGREEMENT_TIME));
}

void CeilingPerch::Run()
{
	if (should_exit() && !_exit_pending) {
		handleStop(hrt_absolute_time(), true);

		if (!_exit_pending) {
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}

	const hrt_abstime now = hrt_absolute_time();
	updateSubscriptions(now);
	updateSpeedChecks(now);
	handleRequest(now);

	if (active()) {
		step(now);
		publishStatus(now);
	}

	_last_run = now;
	perf_end(_loop_perf);

	// stopped: once off the ceiling, hand the vehicle over while still flying the catch, trying the next mode while
	// one is refused, and leave when one has taken (or at the deadline)
	if (_exit_pending) {
		bool off_the_ceiling = ((_phase == ceiling_perch_status_s::PHASE_CATCH) && !_attachment.attached())
				       || (_phase == ceiling_perch_status_s::PHASE_LAND);

		if (_stop_requested) {
			// With no forced stop to beat, the catch first: it stops the fall, or brings a climb that was stopped
			// the catch gap down. Then the time for the hand-over.
			if (_phase == ceiling_perch_status_s::PHASE_CATCH) {
				const bool caught = _vehicle_local_position.z_valid && _vehicle_local_position.v_z_valid
						    && (fabsf(_vehicle_local_position.z - _z_catch) < STOP_CATCH_HEIGHT)
						    && (fabsf(_vehicle_local_position.vz) < STOP_CATCH_SPEED);
				off_the_ceiling = off_the_ceiling && (caught || (phaseTime(now) > STOP_CATCH_TIME));
			}

			if (off_the_ceiling && (_exit_deadline == 0)) {
				_exit_deadline = now + EXIT_TIMEOUT;
			}
		}

		if (!active() || ((_exit_deadline != 0) && (now > _exit_deadline))) {
			if (active()) {
				stop(off_the_ceiling ? "module stopped" : "module stopped before the vehicle was clear of the ceiling", now);
			}

			ScheduleClear();
			exit_and_cleanup(desc);

		} else if (off_the_ceiling && (now >= _handover_next)) {
			leaveOffboard(now);
			_handover_next = now + HANDOVER_RETRY;
		}

	} else if (!active() && (now < _handover_deadline)) {
		// perch stopped in the air: while still in offboard, ask for the next mode (no setpoints flow now, the offboard
		// loss failsafe is the last resort); once out of offboard or disarmed, never again
		if (!inOffboard() || !armed()) {
			_handover_deadline = 0;

		} else if (now >= _handover_next) {
			leaveOffboard(now);
			_handover_next = now + HANDOVER_RETRY;
		}
	}
}

void CeilingPerch::handleStop(const hrt_abstime now, bool forced)
{
	// stopped: the vehicle goes to a mode of the commander's, not back to an offboard source
	_hand_back = false;
	_hand_back_offer.reset();
	// asked for on the shell with a perch flying, the stop waits for the vehicle to be off the ceiling: its time
	// runs from there
	_stop_requested = !forced;
	const hrt_abstime deadline = forced ? now + EXIT_TIMEOUT : 0;

	switch (_phase) {
	case ceiling_perch_status_s::PHASE_PERCHED:
	case ceiling_perch_status_s::PHASE_RELEASE:
	case ceiling_perch_status_s::PHASE_BRAKE:
		// on the ceiling no other mode can let go: release and brake first (the perched step starts the release)
		say(Notice::Warning, "stopping: letting go of the ceiling first");
		_exit_pending = true;
		_exit_deadline = deadline;
		break;

	case ceiling_perch_status_s::PHASE_TAKEOFF:
	case ceiling_perch_status_s::PHASE_CLIMB:
	case ceiling_perch_status_s::PHASE_CREEP:
	case ceiling_perch_status_s::PHASE_CATCH:

		// below the ceiling, then hand over
		if (_phase != ceiling_perch_status_s::PHASE_CATCH) {
			endApproach(ceiling_perch_status_s::RELEASE_STOP, now);
		}

		_exit_pending = true;
		_exit_deadline = deadline;
		break;

	default:
		if (active()) {
			stop("module stopped", now);
		}

		break;
	}
}

void CeilingPerch::updateSubscriptions(const hrt_abstime now)
{
	_vehicle_status_sub.update(&_vehicle_status);
	_vehicle_land_detected_sub.update(&_vehicle_land_detected);

	if (_vehicle_local_position_sub.update(&_vehicle_local_position)) {
		// The estimator resetting a state steps it: what was kept in the old coordinates goes along, or the vehicle
		// would be flown by the step (to a height a step off the ceiling's).
		const vehicle_local_position_s &lp = _vehicle_local_position;

		if (_xy_resets.changed(lp.xy_reset_counter)) {
			_x_hold += lp.delta_xy[0];
			_y_hold += lp.delta_xy[1];
		}

		if (_z_resets.changed(lp.z_reset_counter)) {
			_z_start += lp.delta_z;
			_z_contact += lp.delta_z;
			_z_release += lp.delta_z;
			_z_catch += lp.delta_z;
			_ceiling_height.heightReset(lp.delta_z);
			_catch_height.heightReset(lp.delta_z);
		}

		if (_vz_resets.changed(lp.vz_reset_counter)) {
			// also where a release or a brake under way keeps it: they judge the fall from the speed they began on
			_down_speed_release += lp.delta_vz;
			_fall_speed.speedReset(lp.delta_vz);
			_release.speedReset(lp.delta_vz);
			_brake.speedReset(lp.delta_vz);
		}

		if (_heading_resets.changed(lp.heading_reset_counter)) {
			_yaw_hold = matrix::wrap_pi(_yaw_hold + lp.delta_heading);
		}
	}

	_vehicle_attitude_sub.update(&_vehicle_attitude);
	_manual_control_setpoint_sub.update(&_manual_control_setpoint);

	battery_status_s battery_status;

	if (_battery_status_sub.update(&battery_status) && battery_status.connected
	    && _battery.reading(battery_status.remaining, battery_status.warning >= battery_status_s::WARNING_CRITICAL)) {
		// the message's own time: the first one read after this module starts can be as old as the battery is silent
		_battery_timestamp = battery_status.timestamp;
		_battery_remaining = battery_status.remaining;
	}

	// Every cycle, not on a message: a battery that has stopped reporting says nothing, and a perch that is to
	// come down on the battery (a reserve set, or held until told) takes that for the reserve reached.
	const float battery_age = (_battery_timestamp == 0) ? INFINITY
				  : 1e-6f * static_cast<float>(now - math::min(_battery_timestamp, now));
	const float reserve = _param_perch_bat_res.get();
	const bool battery_watched = (reserve > 0.f) || (_param_perch_hold_t.get() < 0.f);
	_battery_fresh = _battery.fresh(battery_age);
	_battery_low = _battery.low(battery_age, reserve) && (_battery_fresh || battery_watched);

	// The rotors' speed: every cycle from the latest message, each ESC's speed aged by its own time stamp (a message
	// can be new and carry one ESC's old speed). That catches an ESC that has stopped reporting. It does not catch
	// a bidirectional DShot decode that failed: the driver repeats the last speed under a new time stamp, and only
	// the checks on zero and on the ESCs agreeing stand against that.
	_esc_status_sub.update(&_esc_status);
	EscReading escs[esc_status_s::CONNECTED_ESC_MAX] {};
	const int esc_count = math::min(static_cast<int>(_esc_status.esc_count), static_cast<int>(esc_status_s::CONNECTED_ESC_MAX));

	for (int i = 0; i < esc_count; i++) {
		const hrt_abstime reported = _esc_status.esc[i].timestamp;
		escs[i].speed = fabsf(static_cast<float>(_esc_status.esc[i].esc_rpm));
		escs[i].age = (reported == 0) ? INFINITY : ((now > reported) ? 1e-6f * static_cast<float>(now - reported) : 0.f);
		escs[i].online = _esc_status.esc_online_flags & (1 << i);
	}

	const bool driven = armed() && PX4_ISFINITE(_collective_thrust) && (_collective_thrust > DRIVEN_THRUST);
	const float dt = (_last_run > 0) ? math::constrain(1e-6f * static_cast<float>(now - _last_run), 0.f, 0.1f) : 0.f;
	_rotor_speed = _rotor_speed_tracker.update(escs, esc_count, driven, dt, 1e-6f * static_cast<float>(ESC_TIMEOUT));

	failsafe_flags_s failsafe_flags;

	if (_failsafe_flags_sub.update(&failsafe_flags)) {
		_local_position_invalid = failsafe_flags.local_position_invalid;
		_manual_control_lost = failsafe_flags.manual_control_signal_lost;
	}

	hover_thrust_estimate_s hover_thrust_estimate;

	if (_hover_thrust_estimate_sub.update(&hover_thrust_estimate)) {
		_hover_thrust_estimate = hover_thrust_estimate.hover_thrust;
		_hover_thrust_estimate_valid = hover_thrust_estimate.valid;
	}

	vehicle_thrust_setpoint_s thrust_setpoint;

	if (_vehicle_thrust_setpoint_sub.update(&thrust_setpoint)) {
		_collective_thrust = -thrust_setpoint.xyz[2];
	}

	vehicle_acceleration_s vehicle_acceleration;

	if (_vehicle_acceleration_sub.update(&vehicle_acceleration)) {
		_specific_force = -vehicle_acceleration.xyz[2];
	}

	// the first upward- and downward-facing distance sensors with fresh messages
	const Eulerf euler(Quatf(_vehicle_attitude.q));
	const float tilt = cosf(euler.phi()) * cosf(euler.theta());
	bool upward_found = false;
	bool downward_found = false;
	_gap = NAN;
	_sensor_quality = 0;
	_sensor_new = false;
	_floor_height = NAN;
	_floor_new = false;

	for (int i = 0; i < _distance_sensor_subs.size(); i++) {
		distance_sensor_s distance_sensor;

		if (!_distance_sensor_subs[i].copy(&distance_sensor)
		    || (distance_sensor.timestamp > now) || (now - distance_sensor.timestamp > SENSOR_TIMEOUT)) {
			continue;
		}

		const bool upward = !upward_found && (distance_sensor.orientation == distance_sensor_s::ROTATION_UPWARD_FACING);
		const bool downward = !downward_found
				      && (distance_sensor.orientation == distance_sensor_s::ROTATION_DOWNWARD_FACING);

		if (!upward && !downward) {
			continue;
		}

		const float distance = distance_sensor.current_distance;
		const bool valid = (distance_sensor.signal_quality != 0) && PX4_ISFINITE(distance)
				   && (distance >= distance_sensor.min_distance) && (distance <= distance_sensor.max_distance);

		if (upward) {
			upward_found = true;
			_sensor_new = (distance_sensor.timestamp != _sensor_timestamp);
			_sensor_timestamp = distance_sensor.timestamp;
			_sensor_min_distance = PX4_ISFINITE(distance_sensor.min_distance) ? distance_sensor.min_distance : 0.f;
			_sensor_max_distance = distance_sensor.max_distance;

			if (valid) {
				_gap = verticalGap(distance, euler.phi(), euler.theta(), _param_perch_top_off.get());
				_sensor_quality = (distance_sensor.signal_quality < 0) ? 100 : distance_sensor.signal_quality;

				// the ceiling's height, for a climb that is stopped: only what a perch reads on its own way up
				if (_vehicle_local_position.z_valid && active()) {
					_ceiling_height.reading(perchTime(now), _vehicle_local_position.z, _gap);
				}
			}

		} else {
			downward_found = true;
			_floor_new = (distance_sensor.timestamp != _floor_timestamp);
			_floor_timestamp = distance_sensor.timestamp;

			if (valid) {
				_floor_height = distance * tilt;
			}
		}
	}
}

void CeilingPerch::updateSpeedChecks(const hrt_abstime now)
{
	const float dt = (_last_run > 0) ? math::constrain(1e-6f * static_cast<float>(now - _last_run), 0.f, 0.1f) : 0.f;
	const bool speed_valid = _vehicle_local_position.v_z_valid;

	// over the floor, all the time: no perch starts until the estimate has agreed for a while
	_floor_speed_bias.integrate(dt, climbSpeed(), speed_valid);

	if (_floor_new && PX4_ISFINITE(_floor_height)) {
		_floor_speed_bias.reading(_floor_height);
	}

	const float floor_bias = _floor_speed_bias.bias();
	_floor_agreed_for = (PX4_ISFINITE(floor_bias) && (fabsf(floor_bias) < SPEED_AGREEMENT)) ? _floor_agreed_for + dt : 0.f;

	// under the ceiling, for the climb and the creep
	_ceiling_speed_bias.integrate(dt, climbSpeed(), speed_valid);

	if (_sensor_new && gapValid()) {
		_ceiling_speed_bias.reading(-_gap);
	}
}

void CeilingPerch::handleRequest(const hrt_abstime now)
{
	// take the pending request, leaving one that arrives meanwhile for the next cycle
	int pending = _request.load();

	while ((pending != static_cast<int>(Request::None))
	       && !_request.compare_exchange(&pending, static_cast<int>(Request::None))) {}

	Request request = static_cast<Request>(pending);
	bool hand_back = false;

	// else an offboard source's (the AE3 bridge): the same requests, and it may ask for the vehicle back
	ceiling_perch_command_s command;

	if ((request == Request::None) && _ceiling_perch_command_sub.update(&command)
	    && (now < command.timestamp + COMMAND_TIMEOUT)) {
		if (command.command == ceiling_perch_command_s::COMMAND_PERCH) {
			request = Request::Perch;
			hand_back = command.hand_back;

		} else if (command.command == ceiling_perch_command_s::COMMAND_RELEASE) {
			request = Request::Release;
		}
	}

	switch (request) {
	case Request::None:
		break;

	case Request::Stop:
		if (_exit_pending) {
			say(Notice::Info, "stopping already");
			break;
		}

		handleStop(now, false);

		// nothing to bring down first: stop as PX4 would have
		if (!_exit_pending) {
			request_stop();
		}

		break;

	case Request::Perch:
		if (active()) {
			say(Notice::Warning, "already perching (%s)", phaseName(_phase));
			break;
		}

		if (!startChecks(now, hand_back)) {
			break;
		}

		_hand_back = hand_back;
		_hand_back_offer.reset();
		_from_ground = !armed();
		_perch_start = now;
		_nav_state_at_start = _vehicle_status.nav_state;
		_x_hold = _vehicle_local_position.x;
		_y_hold = _vehicle_local_position.y;
		_z_start = _vehicle_local_position.z;
		_yaw_hold = yaw();
		_z_contact = NAN;
		_z_release = NAN;
		_z_catch = NAN;
		_catch_from_sensor = false;
		_catch_height.reset();
		_ceiling_height.reset();
		_fall_speed.reset();
		_reseals = 0;
		_hold_start = NAN;
		_catch_on_velocity = false;
		_sealed = false;
		_hover_thrust_climb = NAN;
		_thrust = NAN;
		_release_requested = false;
		_release_reason = ceiling_perch_status_s::RELEASE_NONE;
		_hover_thrust_ref = _hover_thrust_estimate;
		_takeoff_thrust_sum = 0.f;
		_takeoff_thrust_count = 0;
		_climb_thrust_sum = 0.f;
		_climb_thrust_count = 0;
		_climb_reference.reset();
		_hover_reference.reset();
		_rotor_speed_tracker.reset();
		_speed_reference = NAN;
		_thrust_invalid_reported = false;
		_contact_time = NAN;
		_contact_thrust = NAN;
		_down_speed_release = NAN;
		_hover_thrust = NAN;
		_release_attempts = 0;
		_catch_held_count = 0;
		_release_retry_at = NAN;
		_approach_end_reason = ceiling_perch_status_s::RELEASE_NONE;
		_manual_control_seen = false;
		_handover = false;
		_handover_requested = false;
		_handover_time = NAN;
		_offboard_requests = 0;
		_arm_requested = false;
		_arm_request_time = NAN;
		_speed_wait_reported = false;
		_land_requested = false;
		_land_mode_seen = false;
		_handover_attempt = 0;
		_handover_deadline = 0;
		_own_descent = false;
		_disarm_requested = false;
		_landed_since = NAN;
		_creep_timeout = 2.f * _param_perch_creep_gap.get() / _param_perch_creep_vel.get() + CREEP_TIMEOUT_MARGIN;
		_contact_detector.reset();
		_stall_detector.reset();
		_stick_takeover.reset();
		_ceiling_speed_mismatch.reset();
		enter(ceiling_perch_status_s::PHASE_ENGAGE, now);
		break;

	case Request::Release:
	case Request::Abort:
		switch (_phase) {
		case ceiling_perch_status_s::PHASE_ENGAGE:
			stop("aborted", now);
			break;

		case ceiling_perch_status_s::PHASE_TAKEOFF:
		case ceiling_perch_status_s::PHASE_CLIMB:
		case ceiling_perch_status_s::PHASE_CREEP:
			// not perched yet: a release is an abort, below the ceiling and land (or back to the offboard source)
			say(Notice::Warning, "not perched yet: stopping the climb%s", _hand_back ? "" : " and landing");
			endApproach(ceiling_perch_status_s::RELEASE_COMMAND, now);
			break;

		case ceiling_perch_status_s::PHASE_PERCHED:
			_release_requested = true;
			break;

		case ceiling_perch_status_s::PHASE_RELEASE:
		case ceiling_perch_status_s::PHASE_BRAKE:
		case ceiling_perch_status_s::PHASE_CATCH:
			// coming off already. Kept: a release that does not let go, or a vehicle that seals on again, goes
			// back to the perch, and would stay there with the request gone
			say(Notice::Info, "coming off the ceiling already (%s)", phaseName(_phase));
			_release_requested = true;
			break;

		default:
			say(Notice::Info, "not perching (%s)", phaseName(_phase));
			break;
		}

		break;
	}
}

bool CeilingPerch::otherOffboardSource(const hrt_abstime now)
{
	// the latest offboard_control_mode is not this module's own, and fresh
	offboard_control_mode_s offboard_control_mode;
	return _offboard_control_mode_sub.copy(&offboard_control_mode)
	       && (offboard_control_mode.timestamp != _offboard_mode_published)
	       && (now < offboard_control_mode.timestamp + OFFBOARD_SOURCE_TIMEOUT);
}

bool CeilingPerch::startChecks(const hrt_abstime now, bool hand_back)
{
	if (!_vehicle_local_position.xy_valid || !_vehicle_local_position.z_valid || !_vehicle_local_position.v_z_valid) {
		say(Notice::Error, "no local position, not perching");
		return false;
	}

	// Never without the battery reporting, whatever ends the perch: its critical warning ends every perch, and
	// cannot come from a battery that says nothing.
	if (!_battery_fresh) {
		say(Notice::Error, "no battery data, not perching");
		return false;
	}

	if (_battery_low) {
		say(Notice::Error, "battery at its reserve (%.0f %%), not perching", (double)(100.f * _battery_remaining));
		return false;
	}

	if (!sensorAlive(now)) {
		say(Notice::Error, "no upward distance sensor, not perching");
		return false;
	}

	// On the ceiling the commander holds failsafes back until this module has let go. One that already stands
	// (the pilot took over from it, and what caused it is still there) would be waiting from the first moment:
	// the perch would let go as soon as it got there.
	if (_vehicle_status.failsafe || _vehicle_status.failsafe_and_user_took_over) {
		say(Notice::Error, "a failsafe is active, or one the pilot took over from: not perching");
		return false;
	}

	if (hand_back) {
		// From the hover of the offboard source that asks: it stops its setpoints once this perch reports itself
		// flying, so no cycle goes without. It must be flying the vehicle, and holding it still.
		if (!armed() || !inOffboard() || _vehicle_land_detected.landed) {
			say(Notice::Error, "not flying in offboard mode, not perching");
			return false;
		}

		const float speed = sqrtf(_vehicle_local_position.vx * _vehicle_local_position.vx
					  + _vehicle_local_position.vy * _vehicle_local_position.vy);

		if (!_vehicle_local_position.v_xy_valid || (speed > HAND_OVER_SPEED)) {
			say(Notice::Error, "moving at %.1f m/s, not perching", (double)speed);
			return false;
		}

		// The climb flies position setpoints. With the horizontal position too uncertain for the commander (a
		// source on velocity setpoints flies on), it would take them for a lost offboard signal and leave
		// offboard mode in mid-air.
		if (_local_position_invalid) {
			say(Notice::Error, "horizontal position too uncertain for position control, not perching");
			return false;
		}

	} else if (otherOffboardSource(now)) {
		// two sources of offboard setpoints would switch the controllers under each other
		say(Notice::Error, "another source is sending offboard setpoints, not perching");
		return false;
	}

	if (_param_perch_rel_frac.get() >= _param_perch_hold_frac.get()) {
		say(Notice::Error, "PERCH_REL_FRAC must be below PERCH_HOLD_FRAC, not perching");
		return false;
	}

	if ((_param_perch_spd_hold.get() > 0.f) && (_param_perch_spd_hold.get() < _param_perch_spd_min.get())) {
		say(Notice::Error, "PERCH_SPD_HOLD must be 0 or at least PERCH_SPD_MIN, not perching");
		return false;
	}

	if (_param_perch_catch_gap.get() > CATCH_GAP_MAX) {
		say(Notice::Error, "PERCH_CATCH_GAP above %.1f m, not perching", (double)CATCH_GAP_MAX);
		return false;
	}

	const float room = _param_perch_climb_vel.get() * SLOW_DOWN_TIME + SLOW_DOWN_MARGIN;

	if (_param_perch_creep_gap.get() < room) {
		say(Notice::Error, "PERCH_CREEP_GAP leaves no room to slow down from PERCH_CLIMB_VEL (%.2f m needed), not perching",
		    (double)room);
		return false;
	}

	const bool from_ground = !armed();

	if (!from_ground && _vehicle_land_detected.landed) {
		say(Notice::Error, "armed on the ground: take off first, or disarm to perch from the ground");
		return false;
	}

	// in the air the hover thrust estimator has one; from the ground the take-off hover measures it
	if (!from_ground && !hoverThrustPlausible(_hover_thrust_estimate)) {
		say(Notice::Error, "no hover thrust estimate, not perching");
		return false;
	}

	_floor_check = floorSensorAlive(now);

	if (!_floor_check) {
		say(Notice::Warning, "no downward distance sensor: the vertical speed estimate is not checked");

	} else if (!from_ground && !speedAgreed(now)) {
		say(Notice::Error, "vertical speed estimate off the downward distance sensor (%.2f m/s, %.1f s in agreement), not perching",
		    (double)_floor_speed_bias.bias(), (double)_floor_agreed_for);
		return false;
	}

	// take off no closer to a ceiling the upward sensor reads than the creep gap
	_takeoff_height = _param_perch_hover_alt.get();

	if (from_ground && gapValid()) {
		const float limit = _gap - _param_perch_creep_gap.get() - TAKEOFF_MARGIN;

		if (limit < TAKEOFF_MIN_HEIGHT) {
			say(Notice::Error, "ceiling %.2f m above: too low to take off under, not perching", (double)_gap);
			return false;
		}

		if (limit < _takeoff_height) {
			say(Notice::Info, "take-off height %.2f m, under the ceiling", (double)limit);
			_takeoff_height = limit;
		}
	}

	_takeoff_limit = _takeoff_height;
	return true;
}

void CeilingPerch::step(const hrt_abstime now)
{
	const float t = phaseTime(now);
	const float time = perchTime(now);

	// out of offboard: handed over to the pilot as asked, or the pilot or a failsafe took over
	if ((_phase != ceiling_perch_status_s::PHASE_ENGAGE) && (_phase != ceiling_perch_status_s::PHASE_LAND) && !inOffboard()) {
		const uint8_t nav_state = _vehicle_status.nav_state;

		if (_handover_requested && (nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL)) {
			say(Notice::Info, "handed over to the pilot in Position mode");
			enter(ceiling_perch_status_s::PHASE_DONE, now);

		} else if (_exit_pending) {
			say(Notice::Info, "module stopped: handed over (navigation state %d)", nav_state);
			enter(ceiling_perch_status_s::PHASE_DONE, now);

		} else if ((_phase == ceiling_perch_status_s::PHASE_CATCH) && !_attachment.attached()) {
			// Clear of the ceiling PX4 acts as in any flight (on the ceiling the commander leaves a manual control
			// loss and the sticks to this module): its failsafe lands, or the pilot has the vehicle.
			if (nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND) {
				say(Notice::Info, "clear of the ceiling: PX4 is landing%s", _vehicle_status.failsafe ? " (failsafe)" : "");
				_land_requested = true;
				_land_mode_seen = true;
				enter(ceiling_perch_status_s::PHASE_LAND, now);

			} else if (nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL) {
				say(Notice::Info, "clear of the ceiling: the pilot took over in Position mode");
				enter(ceiling_perch_status_s::PHASE_DONE, now);

			} else {
				say(Notice::Info, "clear of the ceiling: PX4 took over (navigation state %d)", nav_state);
				enter(ceiling_perch_status_s::PHASE_DONE, now);
			}

		} else {
			stop(_attachment.attached() ? "left offboard mode on the ceiling, where no other mode can let go" :
			     "left offboard mode", now);
		}

		return;
	}

	// disarmed (a kill, or the pilot): stop, so arming again does not fly old setpoints
	if ((_phase != ceiling_perch_status_s::PHASE_ENGAGE) && (_phase != ceiling_perch_status_s::PHASE_LAND) && !armed()) {
		stop("disarmed", now);
		return;
	}

	// The pilot: manual control lost, or the sticks moved. A loss counts once manual control has been there on this
	// perch, as for the commander's failsafe, which is left to this module while the vehicle is attached.
	if (!_manual_control_lost && _manual_control_setpoint.valid) {
		_manual_control_seen = true;
	}

	const bool manual_control_lost = _manual_control_seen && _manual_control_lost;
	const bool takeover = !manual_control_lost
			      && _stick_takeover.update(time, _manual_control_setpoint.valid && !_manual_control_lost,
					      _manual_control_setpoint.roll, _manual_control_setpoint.pitch,
					      _manual_control_setpoint.yaw, _manual_control_setpoint.throttle);

	if (manual_control_lost && _handover) {
		say(Notice::Warning, "manual control lost: landing instead of handing over");
		_handover = false;
	}

	const bool approach = (_phase == ceiling_perch_status_s::PHASE_TAKEOFF) || (_phase == ceiling_perch_status_s::PHASE_CLIMB)
			      || (_phase == ceiling_perch_status_s::PHASE_CREEP);

	if (approach) {
		// The hover thrust until the climb measures it: the estimator's once valid, else the take-off hover's.
		// Taken in the take-off only, and in the climb while there is none: pressed on a ceiling the sensor did
		// not show, the thrust creeps up and the estimator follows it, and a reference that followed too would
		// hide the stall (flown: 0.188 to 0.209 in 8 s, the stall never called).
		const bool take = (_phase == ceiling_perch_status_s::PHASE_TAKEOFF) || !hoverThrustPlausible(_hover_thrust_ref);

		if (take && _hover_thrust_estimate_valid) {
			_hover_thrust_ref = _hover_thrust_estimate;
			_hover_thrust_source = "the estimator's";

		} else if (take && (_takeoff_thrust_count >= CLIMB_SAMPLES_MIN)) {
			_hover_thrust_ref = _takeoff_thrust_sum / _takeoff_thrust_count;
			_hover_thrust_source = "the take-off's";

		} else if (!hoverThrustPlausible(_hover_thrust_ref) && hoverThrustPlausible(_hover_thrust_estimate)) {
			_hover_thrust_ref = _hover_thrust_estimate; // the estimator's start, not converged yet
			_hover_thrust_source = "the estimator's";
		}

		const bool near = nearCeiling();

		if (manual_control_lost) {
			if (!near) {
				say(Notice::Warning, "manual control lost, landing");
			}

			endApproach(ceiling_perch_status_s::RELEASE_MANUAL_CONTROL_LOST, now);
			return;
		}

		if (takeover) {
			if (!near) {
				say(Notice::Warning, "pilot taking over: below the ceiling, then Position mode");
			}

			_handover = true;
			endApproach(ceiling_perch_status_s::RELEASE_TAKEOVER, now);
			return;
		}

		if (failsafeWaiting()) {
			// held back by the commander on a status that said attached
			endApproach(ceiling_perch_status_s::RELEASE_FAILSAFE, now);
			return;
		}

		if (modeAskedFor()) {
			// held in offboard mode by the commander on a status that said attached
			endApproach(ceiling_perch_status_s::RELEASE_MODE_CHANGE, now);
			return;
		}

		if (_battery_low) {
			if (!near && _battery_fresh) {
				say(Notice::Warning, "battery at its reserve (%.0f %%), landing", (double)(100.f * _battery_remaining));

			} else if (!near) {
				say(Notice::Warning, "no battery data: taken as at its reserve, landing");
			}

			endApproach(ceiling_perch_status_s::RELEASE_BATTERY, now);
			return;
		}

	} else if (takeover && !_handover && ((_phase == ceiling_perch_status_s::PHASE_RELEASE)
					      || (_phase == ceiling_perch_status_s::PHASE_BRAKE) || (_phase == ceiling_perch_status_s::PHASE_CATCH))) {
		say(Notice::Info, "pilot taking over: Position mode after the catch");
		_handover = true;
		// the pilot's now, not the offboard source's: also should manual control be lost before Position mode
		_hand_back = false;
		_hand_back_offer.reset();
	}

	switch (_phase) {
	case ceiling_perch_status_s::PHASE_ENGAGE:

		// no trajectory setpoints before offboard: they would alternate with the current mode's
		if (inOffboard()) {
			publishPosition(_x_hold, _y_hold, _z_start, now);

		} else {
			publishOffboardMode(true, false, false, now);
		}

		if (!inOffboard()) {
			if ((_offboard_requests < OFFBOARD_REQUESTS) && (t > ENGAGE_STREAM_TIME + OFFBOARD_RETRY_TIME * _offboard_requests)) {
				requestNavState(vehicle_status_s::NAVIGATION_STATE_OFFBOARD, now);
				_offboard_requests++;

			} else if (t > ENGAGE_STREAM_TIME + OFFBOARD_WAIT) {
				stop("offboard refused", now);
				break;
			}

		} else if (_from_ground && !armed()) {
			// one request: a vehicle refused for a failing check must not arm once the check clears
			if (!_arm_requested) {
				sendCommand(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM, vehicle_command_s::ARMING_ACTION_ARM, now);
				_arm_requested = true;
				_arm_request_time = t;

			} else if (t - _arm_request_time > ARM_WAIT) {
				stop("arming refused", now);
				break;
			}

		} else if (!_from_ground && !armed()) {
			// asked for in the air and disarmed since (a kill, a landing): arming later must not start a climb
			stop("disarmed before the perch had the vehicle", now);
			break;
		}

		if (inOffboard() && armed()) {
			enter(_from_ground ? ceiling_perch_status_s::PHASE_TAKEOFF : ceiling_perch_status_s::PHASE_CLIMB, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_TAKEOFF:

		// A ceiling the sensor did not read on the ground (out of its range, or nearer than it reads) shows on the
		// way up: the take-off ends as far under it as one read from the ground. Never down from where it is.
		if (gapValid() && _vehicle_local_position.z_valid) {
			const float height = _z_start - _vehicle_local_position.z;
			const float limit = math::max(height + _gap - _param_perch_creep_gap.get() - TAKEOFF_MARGIN, height);

			if (limit < _takeoff_limit - TAKEOFF_LIMIT_STEP) {
				if (_takeoff_limit >= _takeoff_height) {
					say(Notice::Info, "take-off height %.2f m, under the ceiling read on the way up", (double)limit);
				}

				_takeoff_limit = limit;
			}
		}

		publishPosition(_x_hold, _y_hold,
				_z_start - math::min(_takeoff_height * ease(t / TAKEOFF_RAMP_TIME), _takeoff_limit), now);

		// settled in hover: the thrust is the hover thrust
		if ((t > TAKEOFF_RAMP_TIME + TAKEOFF_SETTLE_TIME) && PX4_ISFINITE(_collective_thrust)) {
			_takeoff_thrust_sum += _collective_thrust;
			_takeoff_thrust_count++;
			// and the rotors' speed on it: a climb too short to measure it leaves this one
			_hover_reference.add(_rotor_speed, _collective_thrust);
		}

		if (!hoverThrustPlausible(_hover_thrust_ref) && (t > TAKEOFF_TIME)) {
			stop("no hover thrust", now);

		} else if (speedMismatch(time)) {
			endApproach(ceiling_perch_status_s::RELEASE_SPEED_CHECK, now);

		} else if (gapValid() && (_gap < _param_perch_creep_gap.get())) {
			// closer than the take-off should have gone: creep from here only on a vertical speed found right
			if (speedAgreed(now)) {
				say(Notice::Warning, "ceiling within the creep gap in the take-off: creeping from here");
				enter(ceiling_perch_status_s::PHASE_CLIMB, now);

			} else {
				say(Notice::Warning, "ceiling within the creep gap in the take-off on an unchecked vertical speed, landing");
				endApproach(ceiling_perch_status_s::RELEASE_SPEED_CHECK, now);
			}

		} else if (_speed_unusable.update(time, fabsf(_floor_speed_bias.bias()) > SPEED_UNUSABLE, SPEED_MISMATCH_TIME)) {
			// so far off that holding the take-off height on it drifts the vehicle: land now
			say(Notice::Warning, "vertical speed estimate off the downward distance sensor by %.2f m/s, landing",
			    (double)_floor_speed_bias.bias());
			endApproach(ceiling_perch_status_s::RELEASE_SPEED_CHECK, now);

		} else if (t > TAKEOFF_TIME) {
			if (speedAgreed(now)) {
				enter(ceiling_perch_status_s::PHASE_CLIMB, now);

			} else if (t > TAKEOFF_TIME + SPEED_CHECK_WAIT) {
				say(Notice::Warning, "vertical speed estimate off the downward distance sensor (%.2f m/s), landing",
				    (double)_floor_speed_bias.bias());
				endApproach(ceiling_perch_status_s::RELEASE_SPEED_CHECK, now);

			} else if (!_speed_wait_reported) {
				say(Notice::Info, "waiting for the vertical speed estimate to agree with the downward distance sensor");
				_speed_wait_reported = true;
			}
		}

		break;

	case ceiling_perch_status_s::PHASE_CLIMB: {
			const float climb = limitClimb(_param_perch_climb_vel.get() * ease(t / CLIMB_RAMP_TIME));
			publishClimb(climb, now);

			// the steady climb: the hover thrust and the rotor speed the hold is a fraction of
			if ((t > CLIMB_RAMP_TIME) && PX4_ISFINITE(_collective_thrust)) {
				_climb_thrust_sum += _collective_thrust;
				_climb_thrust_count++;
				_climb_reference.add(_rotor_speed, _collective_thrust);
			}

			if (approachChecks(time, climb, now)) {
				break;
			}

			if (gapValid() && (_gap < _param_perch_creep_gap.get())) {
				enter(ceiling_perch_status_s::PHASE_CREEP, now);

			} else if (t > CLIMB_TIMEOUT) {
				say(Notice::Warning, "no ceiling found");
				endApproach(ceiling_perch_status_s::RELEASE_NO_CEILING, now);
			}
		}
		break;

	case ceiling_perch_status_s::PHASE_CREEP: {
			const float creep = limitClimb(_param_perch_creep_vel.get());
			publishClimb(creep, now);

			if (approachChecks(time, creep, now)) {
				break;
			}

			// a sensor blind this side of its minimum range loses the ceiling that far out
			_contact_detector.setBlindGap(_sensor_min_distance - _param_perch_top_off.get());

			if (_contact_detector.update(t, gapValid(), _gap, measuredClimbSpeed())) {
				contact(now, true);

			} else if (t > _creep_timeout) {
				say(Notice::Warning, "no contact");
				endApproach(ceiling_perch_status_s::RELEASE_NO_CEILING, now);
			}
		}
		break;

	case ceiling_perch_status_s::PHASE_PERCHED:
		stepPerched(time, manual_control_lost, takeover, now);
		break;

	case ceiling_perch_status_s::PHASE_RELEASE:
		stepRelease(t, time, now);
		break;

	case ceiling_perch_status_s::PHASE_BRAKE:
		stepBrake(t, now);
		break;

	case ceiling_perch_status_s::PHASE_CATCH:
		stepCatch(t, now);
		break;

	case ceiling_perch_status_s::PHASE_LAND:
		stepLand(t, now);
		break;

	default:
		break;
	}
}

bool CeilingPerch::approachChecks(float time, float commanded_climb, const hrt_abstime now)
{
	// a silent sensor (no messages: not merely out of range) cannot find the ceiling
	if (!sensorAlive(now)) {
		say(Notice::Warning, "upward distance sensor silent, stopping the climb");
		endApproach(ceiling_perch_status_s::RELEASE_SENSOR, now);
		return true;
	}

	// something above the sensor did not see: perhaps the ceiling, sealed on, which position control could not pull
	// the vehicle off. Let go as from a perch, so the release is confirmed and braked.
	if (_stall_detector.update(time, commanded_climb, measuredClimbSpeed(), _collective_thrust / _hover_thrust_ref)) {
		say(Notice::Warning, "not climbing on %.2f of hover thrust: against something above, letting go",
		    (double)(_collective_thrust / _hover_thrust_ref));
		_approach_end_reason = ceiling_perch_status_s::RELEASE_STALL;
		contact(now, false);
		startRelease(ceiling_perch_status_s::RELEASE_STALL, now);
		return true;
	}

	if (speedMismatch(time)) {
		endApproach(ceiling_perch_status_s::RELEASE_SPEED_CHECK, now);
		return true;
	}

	return false;
}

bool CeilingPerch::speedMismatch(float time)
{
	// the estimate and the upward sensor disagree on the climb: one of them is wrong
	const float bias = _ceiling_speed_bias.bias();

	if (_ceiling_speed_mismatch.update(time, PX4_ISFINITE(bias) && (fabsf(bias) > SPEED_MISMATCH), SPEED_MISMATCH_TIME)) {
		say(Notice::Warning, "vertical speed estimate off the upward distance sensor by %.2f m/s, stopping", (double)bias);
		return true;
	}

	return false;
}

float CeilingPerch::measuredClimbSpeed() const
{
	// the estimate less its bias against the upward sensor: pressed on the ceiling the estimate has read a few
	// centimetres a second, enough to miss a contact; the estimate alone where the sensor cannot read
	const float climb = climbSpeed();
	const float bias = _ceiling_speed_bias.bias();
	return PX4_ISFINITE(bias) ? climb - bias : climb;
}

float CeilingPerch::limitClimb(float climb_speed) const
{
	// the gap closing faster than the estimate climbs (an estimate running slow): command less by as much, down to a
	// descent, so the vehicle does not climb faster than asked; an estimate running fast is safe as it is
	const float bias = _ceiling_speed_bias.bias();
	return (PX4_ISFINITE(bias) && (bias < 0.f)) ? math::max(climb_speed + bias, -_param_perch_climb_vel.get()) : climb_speed;
}

void CeilingPerch::contact(const hrt_abstime now, bool climb_steady)
{
	_z_contact = _vehicle_local_position.z;
	_contact_time = perchTime(now);
	_attachment.contact();
	// a hand-over asked for before this contact is void, and so is an offer to an offboard source: the catch after
	// the next release asks and offers again
	_handover_requested = false;
	_handover_time = NAN;
	_hand_back_offer.reset();

	// the hover thrust the perch's thrusts are fractions of: the steady climb's (not one that ended pushing against
	// something), else the estimator's
	const float climb_thrust = (climb_steady && (_climb_thrust_count >= CLIMB_SAMPLES_MIN)) ?
				   _climb_thrust_sum / _climb_thrust_count : NAN;

	if (hoverThrustPlausible(climb_thrust)) {
		_hover_thrust_ref = climb_thrust;
		_hover_thrust_source = "the climb's";

	} else if (!hoverThrustPlausible(_hover_thrust_ref)) {
		// neither a measurement nor an estimate yet: the thrust that flew the creep. Every thrust from here on is a
		// fraction of this: it has to be a number, and a plausible one.
		_hover_thrust_ref = hoverThrustPlausible(_hover_thrust_estimate) ? _hover_thrust_estimate :
				    math::constrain(PX4_ISFINITE(_collective_thrust) ? _collective_thrust : 0.5f * HOVER_THRUST_MAX,
						    HOVER_THRUST_MIN, HOVER_THRUST_MAX);
		_hover_thrust_source = "the estimator's";
	}

	// the rotor speed the hold is a fraction of: the steady climb's, else the take-off hover's, checked against each
	// other where both were measured
	const SpeedReferenceChoice reference = chooseSpeedReference(_climb_reference, _hover_reference);
	_speed_reference = reference.speed;

	PerchHold::Config config{};
	config.hold = _param_perch_hold_frac.get();
	// never held as low as the thrust that is to let go
	config.floor = math::min(_param_perch_rel_frac.get() + HOLD_FLOOR_MARGIN, config.hold);
	config.speed_target = ((_param_perch_spd_hold.get() > 0.f) && PX4_ISFINITE(_speed_reference)) ?
			      _param_perch_spd_hold.get() : NAN;
	config.topup_gap = _param_perch_topup_gap.get();
	config.seal_drop = _param_perch_seal_drop.get();
	config.probe = _param_perch_spd_probe.get();
	config.probe_margin = _param_perch_spd_margin.get();
	config.probe_min = _param_perch_spd_min.get();
	config.climb_thrust = PX4_ISFINITE(reference.thrust) ? reference.thrust / _hover_thrust_ref : NAN;

	// The thrust at contact is what a top-up goes back to, and what the hold eases down from. Perching on again
	// from the catch, the thrust of the moment is what the vehicle hung on, under 0.8 of hover: a top-up to that
	// pulled nothing back. So never less than the thrust that pressed it on the first time.
	if (!PX4_ISFINITE(_contact_thrust)) {
		_contact_thrust = _collective_thrust;
	}

	const float thrust_pressed = (PX4_ISFINITE(_contact_thrust) && PX4_ISFINITE(_collective_thrust))
				     ? math::max(_collective_thrust, _contact_thrust) : _collective_thrust;
	const float thrust_contact = PX4_ISFINITE(thrust_pressed) ? thrust_pressed / _hover_thrust_ref : NAN;
	const float speed_contact = PX4_ISFINITE(_speed_reference) ? _rotor_speed / _speed_reference : NAN;
	_perch_hold.start(config, thrust_contact, speed_contact);

	say(Notice::Info, "contact: hover thrust %.3f (%s)", (double)_hover_thrust_ref, _hover_thrust_source);

	// the first contact's: what the brake's measurement is checked against (later ones lower the reference)
	if (!PX4_ISFINITE(_hover_thrust_climb)) {
		_hover_thrust_climb = _hover_thrust_ref;
	}

	_held_up.reset();
	_fall_speed.reset();
	_sealed = false;

	if (!PX4_ISFINITE(_hold_start)) {
		_hold_start = _contact_time;
	}

	if (_param_perch_spd_hold.get() > 0.f) {
		// why the rotor speed is not held, when it is not
		switch (reference.source) {
		case SpeedReferenceSource::Climb:
			break;

		case SpeedReferenceSource::Hover:
			say(Notice::Info, "rotor speed reference from the take-off hover: the climb was too short (%d samples)",
			    _climb_reference.count());
			break;

		case SpeedReferenceSource::NoTelemetry:
			say(Notice::Warning, "no ESC speed telemetry in the take-off or the climb: holding PERCH_HOLD_FRAC open-loop");
			break;

		case SpeedReferenceSource::TooShort:
			say(Notice::Warning, "climb too short for a rotor speed reference (%d samples) and no take-off hover: holding PERCH_HOLD_FRAC open-loop",
			    _climb_reference.count());
			break;

		case SpeedReferenceSource::Unsteady:
			say(Notice::Warning, "the rotors' speed was not steady in the climb: holding PERCH_HOLD_FRAC open-loop");
			break;

		case SpeedReferenceSource::Disagree:
			say(Notice::Warning, "the rotors' speeds in the climb and the take-off hover do not fit their thrusts: holding PERCH_HOLD_FRAC open-loop");
			break;
		}
	}

	enter(ceiling_perch_status_s::PHASE_PERCHED, now);
}

void CeilingPerch::stepPerched(float time, bool manual_control_lost, bool takeover, const hrt_abstime now)
{
	const float t = phaseTime(now);
	const bool down_speed_valid = _vehicle_local_position.v_z_valid;

	PerchHold::Input in{};
	in.time = time - _contact_time;
	in.speed = PX4_ISFINITE(_speed_reference) ? _rotor_speed / _speed_reference : NAN;
	in.thrust = _collective_thrust / _hover_thrust_ref;
	in.gap_new = _sensor_new;
	in.gap_valid = gapValid();
	in.gap = _gap;
	in.down_speed_valid = down_speed_valid;
	// How fast the vehicle moves down: the estimate less what it reads at rest, by itself. Not by the downward
	// sensor: somebody walking under the vehicle steps the floor's distance, which read as a fall and ended the perch.
	in.down_speed = _fall_speed.update(time, down_speed_valid, _vehicle_local_position.vz);
	const float hold = _perch_hold.update(in) * _hover_thrust_ref;

	// never not a number: the thrust before stays
	if (PX4_ISFINITE(hold)) {
		_thrust = math::constrain(hold, 0.f, 1.f);

	} else if (!PX4_ISFINITE(_thrust)) {
		_thrust = math::constrain(PX4_ISFINITE(_collective_thrust) ? _collective_thrust :
					  _param_perch_hold_frac.get() * _hover_thrust_ref, 0.f, 1.f);
	}

	publishAttitude(_thrust, (t > FOLLOW_ATTITUDE_AFTER) ? Quatf(_vehicle_attitude.q) : levelAttitude(), now);

	const uint16_t events = _perch_hold.events();

	if (events & PerchHold::EVENT_TOPUP_TIMEOUT) {
		say(Notice::Warning, "top-up ended by time, not seen sealed (gap %.1f mm read as %.1f mm of offset from here on)",
		    (double)(1000.f * _gap), (double)(1000.f * _perch_hold.gapBaseline()));
	}

	if (events & PerchHold::EVENT_SPEED_BACK) {
		say(Notice::Info, "ESC speed telemetry back: holding the rotors' speed again");
	}

	if ((events & PerchHold::EVENT_THRUST_INVALID) && !_thrust_invalid_reported) {
		_thrust_invalid_reported = true;
		say(Notice::Error, "hold thrust not a number: keeping the last thrust");
	}

	// Evidence of the seal, for EKF2 to hold the horizontal velocity at zero on: the gap read closed, the rotors
	// unloaded as only a seal unloads them, or the vehicle staying up on less thrust than it hovers on. Contact
	// alone is not: it is also called stopped a few centimetres under the ceiling. Not while a top-up has the
	// seal in question.
	const bool gap_closed = gapValid() && (sealGap() < SEALED_GAP);
	const bool unloaded = _perch_hold.unload() >= PerchHold::PROBE_UNLOAD_MIN;
	const bool held_up = _held_up.update(in.time, PX4_ISFINITE(in.thrust) && (in.thrust < SEALED_THRUST)
					     && in.down_speed_valid && (fabsf(in.down_speed) < SEALED_SPEED), SEALED_TIME);
	_sealed = !_perch_hold.topupActive() && (gap_closed || unloaded || held_up);

	if (events & PerchHold::EVENT_TOPUP_GAP) {
		say(Notice::Warning, "gap opening (%.1f mm): thrust top-up %d", (double)(1000.f * _gap), _perch_hold.topups());
	}

	if (events & PerchHold::EVENT_TOPUP_DOWN) {
		say(Notice::Warning, "moving down (%.2f m/s): thrust top-up %d", (double)in.down_speed, _perch_hold.topups());
	}

	if (events & PerchHold::EVENT_TOPUP_LEAK) {
		say(Notice::Warning, "seal leaking (rotors %.1f %% slow): thrust top-up %d", (double)(100.f * _perch_hold.shortfall()),
		    _perch_hold.topups());
	}

	if (events & PerchHold::EVENT_PROBE_FOUND) {
		say(Notice::Info, "lowest holding speed %.3f of the climb's: holding %.3f", (double)_perch_hold.probeFound(),
		    (double)_perch_hold.speedTarget());
	}

	if (events & PerchHold::EVENT_RESEALED) {
		say(Notice::Info, "sealed again");
	}

	if (events & PerchHold::EVENT_PROBE_START) {
		say(Notice::Info, "probing for the lowest holding speed from %.3f", (double)_perch_hold.speedTarget());
	}

	if (events & PerchHold::EVENT_FLOOR_HOLD) {
		say(Notice::Info, "holding on the lowest thrust (%.2f of hover): rotors at %.3f of the climb's", (double)in.thrust,
		    (double)_perch_hold.speedTarget());
	}

	if (events & PerchHold::EVENT_PROBE_FLOOR) {
		say(Notice::Info, "probe ended without a leak (at PERCH_SPD_MIN, or the thrust at its floor): holding %.3f",
		    (double)_perch_hold.speedTarget());
	}

	if (events & PerchHold::EVENT_UNLOAD) {
		say(Notice::Info, "rotors %.2f times as fast on the ceiling as on the same thrust in free air", (double)_perch_hold.unload());
	}

	if (events & PerchHold::EVENT_PROBE_REFUSED) {
		say(Notice::Warning, "not probing: the rotors' speed does not show the seal (%.2f times as fast sealed, %.2f needed)",
		    (double)_perch_hold.unload(), (double)PerchHold::PROBE_UNLOAD_MIN);
	}

	if (events & PerchHold::EVENT_SPEED_LOST) {
		say(Notice::Warning, "ESC speed telemetry lost: holding the last thrust");
	}

	// came off the ceiling (a bump, too little thrust): it is already falling, so brake at once, then catch and land
	if (events & PerchHold::EVENT_DETACHED) {
		say(Notice::Warning, "detached from the ceiling after %.1f s (%s: gap %.3f m, down %.2f m/s), catching",
		    (double)in.time, _perch_hold.detachedByGap() ? "the gap" : "falling", (double)_gap, (double)in.down_speed);
		_release_reason = ceiling_perch_status_s::RELEASE_DETACHED;
		_z_release = _vehicle_local_position.z;
		_yaw_hold = yaw();
		// the estimate's reading at rest, as it was on the ceiling
		_down_speed_release = _fall_speed.atRest();
		startBrake(now);
		enter(ceiling_perch_status_s::PHASE_BRAKE, now);
		return;
	}

	uint8_t reason = ceiling_perch_status_s::RELEASE_NONE;
	const float hold_time = _param_perch_hold_t.get();

	if (manual_control_lost) {
		reason = ceiling_perch_status_s::RELEASE_MANUAL_CONTROL_LOST;

	} else if (takeover) {
		reason = ceiling_perch_status_s::RELEASE_TAKEOVER;

	} else if (failsafeWaiting()) {
		reason = ceiling_perch_status_s::RELEASE_FAILSAFE;

	} else if (modeAskedFor()) {
		reason = ceiling_perch_status_s::RELEASE_MODE_CHANGE;

	} else if (_exit_pending) {
		reason = ceiling_perch_status_s::RELEASE_STOP;

	} else if (_battery_low) {
		reason = ceiling_perch_status_s::RELEASE_BATTERY;

	} else if (_release_requested) {
		reason = ceiling_perch_status_s::RELEASE_COMMAND;

	} else if (_approach_end_reason != ceiling_perch_status_s::RELEASE_NONE) {
		// on the ceiling because an approach that was to end went on to it, and its release did not let go
		reason = _approach_end_reason;

	} else if ((hold_time >= 0.f) && (time - _hold_start > PerchHold::RAMP_TIME + hold_time)) {
		// from the first contact: perching on after sealing again in a brake does not start the time anew
		reason = ceiling_perch_status_s::RELEASE_TIME;
	}

	const bool waiting = PX4_ISFINITE(_release_retry_at) && (time < _release_retry_at);

	if ((reason != ceiling_perch_status_s::RELEASE_NONE) && !waiting) {
		startRelease(reason, now);
	}
}

void CeilingPerch::startRelease(uint8_t reason, const hrt_abstime now, bool at_rest)
{
	const float on_ceiling = perchTime(now) - _contact_time;

	switch (reason) {
	case ceiling_perch_status_s::RELEASE_TIME:
		say(Notice::Info, "letting go after %.0f s", (double)on_ceiling);
		break;

	case ceiling_perch_status_s::RELEASE_BATTERY:
		if (_battery_fresh) {
			say(Notice::Warning, "battery at its reserve (%.0f %%), letting go after %.0f s", (double)(100.f * _battery_remaining),
			    (double)on_ceiling);

		} else {
			say(Notice::Warning, "no battery data: taken as at its reserve, letting go after %.0f s", (double)on_ceiling);
		}

		break;

	case ceiling_perch_status_s::RELEASE_TAKEOVER:
		say(Notice::Warning, "pilot taking over: letting go, then Position mode");
		_handover = true;
		break;

	case ceiling_perch_status_s::RELEASE_MANUAL_CONTROL_LOST:
		say(Notice::Warning, "manual control lost: letting go, then landing");
		break;

	case ceiling_perch_status_s::RELEASE_STOP:
		say(Notice::Warning, "stopping: letting go");
		break;

	case ceiling_perch_status_s::RELEASE_MODE_CHANGE:
		say(Notice::Warning, "another flight mode asked for: letting go first");
		break;

	case ceiling_perch_status_s::RELEASE_FAILSAFE:
		say(Notice::Warning, "a failsafe is waiting: letting go first");
		break;

	default:
		say(Notice::Info, "letting go");
		break;
	}

	_release_reason = reason;
	_hand_back = _hand_back && handBackAfter(reason);
	_release_attempts++;
	_z_release = _vehicle_local_position.z;
	// the heading now: without a magnetometer it may have drifted over a long perch
	_yaw_hold = yaw();
	// What the release is confirmed against: the estimate's reading on the ceiling, at rest. Begun on the way up,
	// the reading now is the climb, and a vehicle that only stopped on the ceiling would pass for one that fell:
	// then what the estimate reads at rest by the upward sensor (its bias), or zero.
	_down_speed_release = _vehicle_local_position.v_z_valid ? _vehicle_local_position.vz : NAN;

	// perched for a while: what it has read over the last half second there, not in this one cycle
	if (at_rest && _vehicle_local_position.v_z_valid && _fall_speed.settled(perchTime(now))) {
		_down_speed_release = _fall_speed.atRest();
	}

	if (!at_rest) {
		const float bias = _ceiling_speed_bias.bias();
		_down_speed_release = PX4_ISFINITE(bias) ? -bias : 0.f;
	}

	Release::Config config{};
	config.thrust = _param_perch_rel_frac.get();
	config.min_time = _param_perch_rel_t.get();
	config.confirm_time = _param_perch_rel_t.get() + RELEASE_CONFIRM_MARGIN;
	config.floor = PerchHold::THRUST_MIN;
	config.detach_gap = PerchHold::DETACH_GAP;
	_release.start(config, _down_speed_release);
	enter(ceiling_perch_status_s::PHASE_RELEASE, now);
}

void CeilingPerch::stepRelease(float t, float time, const hrt_abstime now)
{
	const Release::State state = _release.update(t, sensorAlive(now), gapValid(), sealGap(),
				     _vehicle_local_position.v_z_valid, _vehicle_local_position.vz);
	_thrust = math::constrain(_release.thrust() * _hover_thrust_ref, 0.f, 1.f);
	publishAttitude(_thrust, levelAttitude(), now);

	switch (state) {
	case Release::State::LetGo:
		if (_release.timed()) {
			say(Notice::Warning, "let go by time: no upward distance or vertical speed to confirm it");

		} else {
			say(Notice::Info, "let go at %.2f of hover thrust after %.2f s", (double)_release.thrust(), (double)t);
		}

		startBrake(now);
		enter(ceiling_perch_status_s::PHASE_BRAKE, now);
		break;

	case Release::State::Held:
		// never brake while attached: hold on, and try again later
		say(Notice::Error, "still on the ceiling at %.2f of hover thrust: holding on, trying again in %.0f s",
		    (double)_release.thrust(), (double)RELEASE_RETRY_TIME);
		_release_retry_at = time + RELEASE_RETRY_TIME;
		_release_reason = ceiling_perch_status_s::RELEASE_NONE;
		_perch_hold.resume(time - _contact_time, _release.thrust());
		enter(ceiling_perch_status_s::PHASE_PERCHED, now);
		break;

	default:
		break;
	}
}

void CeilingPerch::startBrake(const hrt_abstime now)
{
	Brake::Config config{};
	config.thrust = _param_perch_brk_frac.get();
	config.max_time = _param_perch_brake_t.get();
	_brake.start(config, _down_speed_release);
	_sealed_in_brake.reset();
}

void CeilingPerch::stepBrake(float t, const hrt_abstime now)
{
	const float z = _vehicle_local_position.z;
	const float drop = (_vehicle_local_position.z_valid && PX4_ISFINITE(_z_release)) ? z - _z_release : NAN;
	const float thrust = _brake.update(t, _vehicle_local_position.v_z_valid, _vehicle_local_position.vz,
					   gapValid() ? _gap : drop, _collective_thrust / _hover_thrust_ref, _specific_force);
	_thrust = math::constrain(thrust * _hover_thrust_ref, 0.f, 1.f);
	publishAttitude(_thrust, levelAttitude(), now);

	// A detach called close under the ceiling: the brake's thrust, about hover, and the suction can put the vehicle
	// back on. Sealed again it perches on: the catch would find it there a second later and let it go for nothing.
	// Only on the upward sensor reading it so. Usually the brake ends first (the vehicle coming up ends it) and the
	// catch finds it on the ceiling: see there.
	if (perchOnAgain() && _sealed_in_brake.update(t, gapValid() && (sealGap() < CATCH_TOUCH_GAP), RESEAL_BRAKE_TIME)) {
		perchOn("the brake", now);
		return;
	}

	if (_brake.done()) {
		const float hover = _brake.hover();

		if (PX4_ISFINITE(hover)) {
			_hover_thrust = hover * _hover_thrust_ref;
			say(Notice::Info, "hover thrust from the brake: %.3f", (double)_hover_thrust);

			// Measured clear of the ceiling: what the catch, a release still to come and the hover thrust estimator
			// go by. Only where it can be what the climb's has become since: one far from it is a wrong measurement
			// (the ceiling still carrying weight, a bump), and would stay with the vehicle after the perch.
			if (hoverThrustPlausible(_hover_thrust) && hoverThrustFollows(_hover_thrust, _hover_thrust_climb)) {
				_hover_thrust_ref = _hover_thrust;
				_hover_thrust_source = "the brake's";

			} else {
				say(Notice::Warning, "hover thrust from the brake not what the climb's %.3f can have become: not used",
				    (double)_hover_thrust_climb);
				_hover_thrust = NAN;
			}
		}

		_thrust = NAN;
		// until the upward sensor reads again, below the lower of the contact and release heights
		_z_catch = math::max(_z_contact, _z_release) + _param_perch_catch_gap.get();
		_catch_from_sensor = false;
		_catch_unplaced_reported = false;
		_catch_unaided_reported = false;
		_catch_height.reset();
		enter(ceiling_perch_status_s::PHASE_CATCH, now);
	}
}

bool CeilingPerch::perchOnAgain() const
{
	// Only a vehicle that came off unasked, not time after time, and not one somebody wants down: a release asked
	// for meanwhile, the pilot taking over, the module told to stop.
	return (_release_reason == ceiling_perch_status_s::RELEASE_DETACHED) && (_reseals < RESEALS_MAX)
	       && !_release_requested && !_handover && !_exit_pending;
}

void CeilingPerch::perchOn(const char *where, const hrt_abstime now)
{
	_reseals++;
	say(Notice::Info, "sealed on again in %s: perching on (%d)", where, _reseals);
	_release_reason = ceiling_perch_status_s::RELEASE_NONE;
	// what the upward sensor read sealed is the same sensor's still
	const float gap_baseline = _perch_hold.gapBaseline();
	contact(now, false);
	_perch_hold.keepGapBaseline(gap_baseline);
}

void CeilingPerch::stepCatch(float t, const hrt_abstime now)
{
	// The height estimate may have drifted while perched: place the catch by the ceiling itself. From a few
	// readings that show the vehicle off the ceiling, are not the sensor's maximum and fit the drop since the
	// release: one reading taken as it came (no target reported as 4 m) would place it metres up.
	if (!_catch_from_sensor) {
		const float max_gap = (PX4_ISFINITE(_sensor_max_distance) && (_sensor_max_distance > 0.f)) ?
				      _sensor_max_distance - _param_perch_top_off.get() : NAN;
		const float drop = (_vehicle_local_position.z_valid && PX4_ISFINITE(_z_release)) ?
				   _vehicle_local_position.z - _z_release : NAN;

		if (_catch_height.update(_sensor_new, gapValid(), _gap, max_gap, drop, _vehicle_local_position.z,
					 _param_perch_catch_gap.get())) {
			_z_catch = _catch_height.z();
			_catch_from_sensor = true;
		}
	}

	if (!PX4_ISFINITE(_z_catch)) {
		_z_catch = _vehicle_local_position.z;
	}

	if (!_catch_from_sensor && !_catch_unplaced_reported && (t > CATCH_PLACE_TIME)) {
		_catch_unplaced_reported = true;
		say(Notice::Warning, "catch not placed by the upward sensor (no reading fits the drop): held %.2f m under the contact by the estimate",
		    (double)(_z_catch - _z_contact));
	}

	// Zero horizontal velocity and the height, never a horizontal position. Flow measures velocity: over a long
	// perch the position's uncertainty grows past what position control accepts though the vehicle has not moved,
	// and the commander takes position setpoints on such a position for a lost offboard signal in the cycle it
	// finds it so, before this module can change over. The position estimate may also have drifted up there, and
	// holding it would fly the drift back. The vehicle was not moving: its velocity held at zero keeps it there.
	_catch_on_velocity = true;

	// the vehicle offered back: the source's setpoints, looked for before this cycle's own are published over them
	const bool source_sending = _hand_back_offer.offered() && otherOffboardSource(now);

	publishHeight(_z_catch, now);

	// attached until the upward sensor reads the ceiling clear above the vehicle again
	_attachment.update(perchTime(now), _sensor_new, gapValid(), _gap, _vehicle_local_position.v_z_valid,
			   _vehicle_local_position.vz);

	// Still on the ceiling, sealed, where position control cannot let go: the upward sensor reads the top touching,
	// or (a sensor that cannot read at contact) the vehicle is held up above the catch on too little thrust to
	// hover. Let go as from a perch.
	const bool touching = gapValid() && (sealGap() < CATCH_TOUCH_GAP);
	const bool held_up = touching || (_vehicle_local_position.z_valid && _vehicle_local_position.v_z_valid
					  && (_vehicle_local_position.z < _z_catch - CATCH_HELD_HEIGHT)
					  && (fabsf(_vehicle_local_position.vz) < CATCH_HELD_SPEED)
					  && (_collective_thrust < CATCH_HELD_THRUST * _hover_thrust_ref)
					  && !(gapValid() && (_gap > CATCH_MIN_GAP)));

	if (_catch_held.update(perchTime(now), held_up, CATCH_HELD_TIME)) {
		// Came off unasked (a bump) and is back on: it perches on. Letting it go now would end a perch nobody
		// asked to end.
		if (perchOnAgain()) {
			perchOn("the catch", now);
			return;
		}

		say(Notice::Warning, "still on the ceiling in the catch (gap %.3f m, %.2f of hover thrust), letting go", (double)_gap,
		    (double)(_collective_thrust / _hover_thrust_ref));
		_handover = false;

		// Back on the ceiling after a release and its brake: the brake pushed the vehicle up, on a hover thrust
		// taken too high. Lower it for the next release and brake.
		if ((++_catch_held_count > 1) && hoverThrustPlausible(CATCH_HELD_REFERENCE * _hover_thrust_ref)) {
			_hover_thrust_ref *= CATCH_HELD_REFERENCE;
			_hover_thrust_source = "lowered after sealing on again";
			say(Notice::Warning, "on the ceiling again after a release: hover thrust taken as %.3f", (double)_hover_thrust_ref);
		}

		// let go once more, as from a perch, for what it was let go for the first time (a mode asked for, the
		// battery, ...): the reason says what follows the catch. An offboard source still gets the vehicle back.
		const bool hand_back = _hand_back;
		const uint8_t reason = ((_release_reason == ceiling_perch_status_s::RELEASE_NONE)
					|| (_release_reason == ceiling_perch_status_s::RELEASE_DETACHED)) ?
				       static_cast<uint8_t>(ceiling_perch_status_s::RELEASE_STALL) : _release_reason;
		contact(now, false);
		startRelease(reason, now);
		_hand_back = hand_back;
		return;
	}

	// To the pilot, or back to the offboard source, only once seen clear: neither could let go of a vehicle still
	// on the ceiling. Never seen clear (no upward reading), as late as the landing, when the check above has had
	// its time.
	//
	// With nothing aiding the horizontal velocity (no flow from this height, and the hold by the ceiling over), the
	// estimate runs on the IMU alone and PX4 calls it invalid a few seconds on: no waiting under the ceiling then.
	// Down is where flow reads again; and where it does not, PX4's blind landing takes over on the way.
	const bool unaided = _vehicle_local_position.dead_reckoning;

	if (unaided && !_catch_unaided_reported && !_attachment.attached() && (t > HANDOVER_CATCH_TIME)) {
		_catch_unaided_reported = true;
		say(Notice::Warning, "no horizontal aiding in the catch: not waiting under the ceiling");
	}

	const float catch_time = ((_handover || _hand_back || unaided) && !_attachment.attached()) ? HANDOVER_CATCH_TIME :
				 CATCH_TIME;

	if (t > catch_time) {
		// Never seen clear (no upward reading to see it by), but not held up either through all of the catch, by the
		// check above: no longer taken as attached. The pilot's mode, or one waiting in the commander, could not be
		// taken otherwise.
		if (_attachment.attached()) {
			_attachment.reset();
		}

		// A mode, or a failsafe, waits in the commander: it is taken within a cycle or two of this, and the top of
		// step() follows it. Landing here, or handing over, would ask for another mode over it.
		if (modeAskedFor() || failsafeWaiting()) {
			if (!PX4_ISFINITE(_mode_wait_time)) {
				_mode_wait_time = t;
			}

			if (t - _mode_wait_time < HANDOVER_WAIT) {
				return;
			}
		}

		if (!_handover && _hand_back) {
			// Held for the offboard source that asked for the perch. It takes the vehicle by sending its setpoints
			// again, and this module stops in that cycle; a source that has gone leaves it to land.
			const bool offered = _hand_back_offer.offered();

			switch (_hand_back_offer.update(t, source_sending)) {
			case HandBack::State::Taken:
				say(Notice::Info, "handed back to the offboard source");
				enter(ceiling_perch_status_s::PHASE_DONE, now);
				break;

			case HandBack::State::Expired:
				say(Notice::Warning, "the offboard source did not take the vehicle back: landing");
				_hand_back = false;
				enter(ceiling_perch_status_s::PHASE_LAND, now);
				break;

			default:
				if (!offered) {
					say(Notice::Info, "offering the vehicle back to the offboard source");
				}

				break;
			}

		} else if (!_handover) {
			enter(ceiling_perch_status_s::PHASE_LAND, now);

		} else if (!_handover_requested) {
			requestNavState(vehicle_status_s::NAVIGATION_STATE_POSCTL, now);
			_handover_requested = true;
			_handover_time = t;

		} else if (t - _handover_time > HANDOVER_WAIT) {
			say(Notice::Warning, "Position mode refused: landing");
			_handover = false;
			enter(ceiling_perch_status_s::PHASE_LAND, now);
		}
	}
}

void CeilingPerch::stepLand(float t, const hrt_abstime now)
{
	if (!armed()) {
		say(Notice::Info, "landed");
		enter(ceiling_perch_status_s::PHASE_DONE, now);
		return;
	}

	if (t > LAND_TIMEOUT) {
		stop("landing timed out", now);
		return;
	}

	if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND) {
		_land_mode_seen = true; // the land mode flies the descent
		return;
	}

	if (_land_mode_seen || !inOffboard()) {
		stop("left the land mode", now); // the pilot or a failsafe took over
		return;
	}

	if (!_land_requested) {
		requestNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, now);
		_land_requested = true;
	}

	// until the land mode takes over, hold the catch
	if (t < LAND_MODE_WAIT) {
		if (_catch_on_velocity) {
			publishHeight(_z_catch, now);

		} else {
			publishPosition(_x_hold, _y_hold, _z_catch, now);
		}

		return;
	}

	// the land mode refused: descend here
	if (!_own_descent) {
		say(Notice::Warning, "land mode refused: descending on velocity setpoints");
		_own_descent = true;
	}

	publishDescent(LAND_SPEED, now);

	if (_vehicle_land_detected.landed) {
		if (!PX4_ISFINITE(_landed_since)) {
			_landed_since = t;
		}

		if (!_disarm_requested && (t - _landed_since > LANDED_DISARM_TIME)) {
			sendCommand(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM, vehicle_command_s::ARMING_ACTION_DISARM, now);
			_disarm_requested = true;
		}

	} else {
		_landed_since = NAN;
	}
}

void CeilingPerch::endApproach(uint8_t reason, const hrt_abstime now)
{
	// Perhaps sealed on already, where position control could not pull the vehicle off: let go as from a perch, so
	// that the release is confirmed and braked. Below the ceiling otherwise.
	if (nearCeiling()) {
		_approach_end_reason = reason;
		contact(now, false);
		startRelease(reason, now, false);

	} else {
		abortClimb(reason, now);
	}
}

void CeilingPerch::abortClimb(uint8_t reason, const hrt_abstime now)
{
	const float z = _vehicle_local_position.z;
	const float catch_gap = _param_perch_catch_gap.get();
	_release_reason = reason;
	_hand_back = _hand_back && handBackAfter(reason);
	// Out of the ceiling's suction: the catch gap below the ceiling as this perch read it on the way up, and not
	// long ago. Pressing on something the sensor did not see, or the sensor wrong: away from it. Never under the
	// floor: a ceiling "read" before the perch (a hand over the vehicle) under one the sensor does not reach placed
	// the catch there.
	const bool away = (reason == ceiling_perch_status_s::RELEASE_STALL)
			  || (reason == ceiling_perch_status_s::RELEASE_SPEED_CHECK);
	_z_catch = approachCatchHeight(z, _ceiling_height.z(perchTime(now)), catch_gap, away, _floor_height, _z_start,
				       _from_ground);
	_catch_from_sensor = true;
	enter(ceiling_perch_status_s::PHASE_CATCH, now);
}

void CeilingPerch::enter(Phase phase, const hrt_abstime now)
{
	_phase = phase;
	_phase_start = now;
	say(Notice::Info, "%s", phaseName(phase));

	if (phase == ceiling_perch_status_s::PHASE_ENGAGE) {
		_ceiling_speed_bias.reset();
		_ceiling_speed_mismatch.reset();
		_speed_unusable.reset();

	} else if (phase == ceiling_perch_status_s::PHASE_CLIMB) {
		_stall_detector.reset();

	} else if (phase == ceiling_perch_status_s::PHASE_CATCH) {
		_catch_held.reset();
		_mode_wait_time = NAN;
	}

	// a new perch, or the vehicle given to another mode, or over: not this module's to let go, nor to offer
	if ((phase == ceiling_perch_status_s::PHASE_ENGAGE) || (phase == ceiling_perch_status_s::PHASE_LAND)
	    || (phase == ceiling_perch_status_s::PHASE_DONE)) {
		_attachment.reset();
		_hand_back_offer.reset();
	}
}

void CeilingPerch::say(Notice level, const char *format, ...)
{
	// formatted once behind the prefix: the console and the log get the line, the ground station all of it
	static constexpr char PREFIX[] = "Perch: ";
	static constexpr size_t PREFIX_LENGTH = sizeof(PREFIX) - 1;
	memcpy(_message, PREFIX, PREFIX_LENGTH);
	va_list args;
	va_start(args, format);
	vsnprintf(_message + PREFIX_LENGTH, sizeof(_message) - PREFIX_LENGTH, format, args);
	va_end(args);
	const char *line = _message + PREFIX_LENGTH;

	switch (level) {
	case Notice::Info:
		PX4_INFO("%s", line);
		mavlink_vasprintf(_MSG_PRIO_INFO, &_mavlink_log_pub, "%s", _message);
		break;

	case Notice::Warning:
		PX4_WARN("%s", line);
		mavlink_vasprintf(_MSG_PRIO_WARNING, &_mavlink_log_pub, "%s", _message);
		break;

	case Notice::Error:
		PX4_ERR("%s", line);
		mavlink_vasprintf(_MSG_PRIO_CRITICAL, &_mavlink_log_pub, "%s", _message);
		break;
	}
}

void CeilingPerch::stop(const char *reason, const hrt_abstime now)
{
	say(Notice::Warning, "perch stopped: %s", reason);
	leaveOffboard(now);
	_handover_next = now + HANDOVER_RETRY;
	_handover_deadline = now + EXIT_TIMEOUT;
	enter(ceiling_perch_status_s::PHASE_DONE, now);
	publishStatus(now);
}

void CeilingPerch::leaveOffboard(const hrt_abstime now)
{
	if (!inOffboard()) {
		return;
	}

	if (!armed()) {
		if (_nav_state_at_start != vehicle_status_s::NAVIGATION_STATE_OFFBOARD) {
			requestNavState(_nav_state_at_start, now);
		}

		return;
	}

	// not on stale setpoints until the offboard loss failsafe: hold, else the pilot, else land, skipping a mode PX4
	// cannot set now (Hold needs a global position, which optical flow does not give); each call asks for the next,
	// as a mode it lists can still be refused
	const uint8_t modes[] = {vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, vehicle_status_s::NAVIGATION_STATE_POSCTL,
				 vehicle_status_s::NAVIGATION_STATE_AUTO_LAND
				};
	const uint32_t settable = _vehicle_status.can_set_nav_states_mask;

	while (_handover_attempt < static_cast<int>(sizeof(modes) / sizeof(modes[0]))) {
		const uint8_t mode = modes[_handover_attempt++];
		const bool usable = (mode == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND)
				    || ((settable & (1u << mode))
					&& ((mode != vehicle_status_s::NAVIGATION_STATE_POSCTL) || !_manual_control_lost));

		if (usable) {
			requestNavState(mode, now);
			return;
		}
	}
}

void CeilingPerch::publishOffboardMode(bool position, bool velocity, bool attitude, const hrt_abstime now)
{
	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.position = position;
	offboard_control_mode.velocity = velocity;
	offboard_control_mode.attitude = attitude;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);
	_offboard_mode_published = now;
}

void CeilingPerch::publishPosition(float x, float y, float z, const hrt_abstime now)
{
	publishOffboardMode(true, false, false, now);

	trajectory_setpoint_s setpoint{};
	setpoint.position[0] = x;
	setpoint.position[1] = y;
	setpoint.position[2] = z;

	for (int i = 0; i < 3; i++) {
		setpoint.velocity[i] = NAN;
		setpoint.acceleration[i] = NAN;
		setpoint.jerk[i] = NAN;
	}

	setpoint.yaw = _yaw_hold;
	setpoint.yawspeed = NAN;
	setpoint.timestamp = now;
	_trajectory_setpoint_pub.publish(setpoint);
}

void CeilingPerch::publishClimb(float climb_speed, const hrt_abstime now)
{
	publishOffboardMode(true, true, false, now);

	// horizontal position held, vertical speed commanded (NED: up is negative)
	trajectory_setpoint_s setpoint{};
	setpoint.position[0] = _x_hold;
	setpoint.position[1] = _y_hold;
	setpoint.position[2] = NAN;
	setpoint.velocity[0] = NAN;
	setpoint.velocity[1] = NAN;
	setpoint.velocity[2] = -climb_speed;

	for (int i = 0; i < 3; i++) {
		setpoint.acceleration[i] = NAN;
		setpoint.jerk[i] = NAN;
	}

	setpoint.yaw = _yaw_hold;
	setpoint.yawspeed = NAN;
	setpoint.timestamp = now;
	_trajectory_setpoint_pub.publish(setpoint);
}

void CeilingPerch::publishHeight(float z, const hrt_abstime now)
{
	publishOffboardMode(false, true, false, now);

	// zero horizontal velocity, height held on position (the altitude controller stays on in offboard velocity)
	trajectory_setpoint_s setpoint{};
	setpoint.position[0] = NAN;
	setpoint.position[1] = NAN;
	setpoint.position[2] = z;
	setpoint.velocity[0] = 0.f;
	setpoint.velocity[1] = 0.f;
	setpoint.velocity[2] = NAN;

	for (int i = 0; i < 3; i++) {
		setpoint.acceleration[i] = NAN;
		setpoint.jerk[i] = NAN;
	}

	setpoint.yaw = _yaw_hold;
	setpoint.yawspeed = NAN;
	setpoint.timestamp = now;
	_trajectory_setpoint_pub.publish(setpoint);
}

void CeilingPerch::publishDescent(float speed, const hrt_abstime now)
{
	if (!_catch_on_velocity) {
		publishClimb(-speed, now);
		return;
	}

	publishOffboardMode(false, true, false, now);

	trajectory_setpoint_s setpoint{};

	for (int i = 0; i < 3; i++) {
		setpoint.position[i] = NAN;
		setpoint.acceleration[i] = NAN;
		setpoint.jerk[i] = NAN;
	}

	setpoint.velocity[0] = 0.f;
	setpoint.velocity[1] = 0.f;
	setpoint.velocity[2] = speed;
	setpoint.yaw = _yaw_hold;
	setpoint.yawspeed = NAN;
	setpoint.timestamp = now;
	_trajectory_setpoint_pub.publish(setpoint);
}

void CeilingPerch::publishAttitude(float thrust, const Quatf &q, const hrt_abstime now)
{
	publishOffboardMode(false, false, true, now);

	// as the MAVLink receiver: the attitude setpoint is only published in offboard
	if (inOffboard()) {
		vehicle_attitude_setpoint_s attitude_setpoint{};
		q.copyTo(attitude_setpoint.q_d);
		attitude_setpoint.yaw_sp_move_rate = NAN;
		attitude_setpoint.thrust_body[0] = 0.f;
		attitude_setpoint.thrust_body[1] = 0.f;
		attitude_setpoint.thrust_body[2] = -thrust;
		attitude_setpoint.timestamp = now;
		_vehicle_attitude_setpoint_pub.publish(attitude_setpoint);
	}
}

void CeilingPerch::publishStatus(const hrt_abstime now)
{
	const bool after_contact = PX4_ISFINITE(_contact_time);
	const bool climbing = (_phase == ceiling_perch_status_s::PHASE_CLIMB) || (_phase == ceiling_perch_status_s::PHASE_CREEP);

	ceiling_perch_status_s status{};
	status.timestamp_sample = _sensor_timestamp;
	status.phase = _phase;
	status.attached = _attachment.attached() || nearCeiling();
	status.sealed = (_phase == ceiling_perch_status_s::PHASE_PERCHED) && _sealed;
	status.hand_back = _hand_back_offer.offered();
	status.gap = _gap;
	status.gap_last_valid = _contact_detector.lastValidGap();
	status.sensor_quality = _sensor_quality;
	status.sensor_state = !sensorAlive(now) ? ceiling_perch_status_s::SENSOR_SILENT :
			      (gapValid() ? ceiling_perch_status_s::SENSOR_VALID : ceiling_perch_status_s::SENSOR_NO_TARGET);
	status.thrust = _thrust;
	status.hover_thrust_ref = _hover_thrust_ref;
	status.z_contact = _z_contact;
	status.battery_remaining = _battery_remaining;
	status.release_reason = _release_reason;
	status.rotor_speed_ratio = PX4_ISFINITE(_speed_reference) ? _rotor_speed / _speed_reference : NAN;
	status.rotor_speed_escs = PX4_ISFINITE(_rotor_speed) ? _rotor_speed_tracker.used() : 0;
	status.rotor_speed_scale = _rotor_speed_tracker.scale();
	status.rotor_speed_target = after_contact ? _perch_hold.speedTarget() : NAN;
	status.topups = after_contact ? _perch_hold.topups() : 0;
	status.topup_active = after_contact && _perch_hold.topupActive();
	status.rotor_speed_shortfall = (_phase == ceiling_perch_status_s::PHASE_PERCHED) ? _perch_hold.shortfall() : NAN;
	status.seal_leaks = after_contact ? _perch_hold.sealLeaks() : 0;

	switch (after_contact ? _perch_hold.probeState() : SpeedProbe::State::Off) {
	case SpeedProbe::State::Settling: status.probe_state = ceiling_perch_status_s::PROBE_SETTLING; break;

	case SpeedProbe::State::Probing: status.probe_state = ceiling_perch_status_s::PROBE_PROBING; break;

	case SpeedProbe::State::Done: status.probe_state = ceiling_perch_status_s::PROBE_DONE; break;

	default: status.probe_state = ceiling_perch_status_s::PROBE_OFF; break;
	}

	status.probe_found = after_contact ? _perch_hold.probeFound() : NAN;
	status.hover_thrust = _hover_thrust;
	// on the ceiling: what the estimate reads at rest there, as a climb
	const bool perched = (_phase == ceiling_perch_status_s::PHASE_PERCHED);
	status.vertical_speed_bias = climbing ? _ceiling_speed_bias.bias()
				     : (perched ? -_fall_speed.atRest() : _floor_speed_bias.bias());
	status.release_attempts = _release_attempts;
	status.timestamp = now;
	_status_pub.publish(status);
}

void CeilingPerch::sendCommand(uint32_t command, float param1, const hrt_abstime now)
{
	vehicle_command_s vehicle_command{};
	vehicle_command.command = command;
	vehicle_command.param1 = param1;
	vehicle_command.target_system = _vehicle_status.system_id;
	vehicle_command.target_component = _vehicle_status.component_id;
	vehicle_command.source_system = _vehicle_status.system_id;
	vehicle_command.source_component = _vehicle_status.component_id;
	vehicle_command.from_external = false;
	vehicle_command.timestamp = now;
	_vehicle_command_pub.publish(vehicle_command);
}

void CeilingPerch::requestNavState(uint8_t nav_state, const hrt_abstime now)
{
	sendCommand(vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE, nav_state, now);
}

int CeilingPerch::task_spawn(int argc, char *argv[])
{
	CeilingPerch *instance = new CeilingPerch();

	if (instance) {
		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	desc.object.store(nullptr);
	desc.task_id = -1;

	return PX4_ERROR;
}

int CeilingPerch::print_status()
{
	const hrt_abstime now = hrt_absolute_time();
	PX4_INFO("phase: %s", phaseName(_phase));
	PX4_INFO("upward distance sensor: %s, gap %.3f m, quality %d %%", sensorAlive(now) ? "reading" : "silent",
		 (double)_gap, _sensor_quality);
	PX4_INFO("vertical speed against the downward distance sensor: %s, off by %.2f m/s, agreed for %.1f s",
		 floorSensorAlive(now) ? "reading" : "silent", (double)_floor_speed_bias.bias(), (double)_floor_agreed_for);
	PX4_INFO("hover thrust estimate %.3f, battery %.0f %% remaining%s, reserve %.0f %%", (double)_hover_thrust_estimate,
		 (double)(100.f * _battery_remaining), _battery_fresh ? "" : " (no data now)",
		 (double)(100.f * _param_perch_bat_res.get()));
	PX4_INFO("rotor speed from the ESCs: %.0f (%d reporting)", (double)_rotor_speed, _esc_status.esc_count);

	if (active()) {
		PX4_INFO("hover thrust reference %.3f", (double)_hover_thrust_ref);
	}

	if (PX4_ISFINITE(_thrust)) {
		PX4_INFO("thrust setpoint: %.3f", (double)_thrust);
	}

	perf_print_counter(_loop_perf);
	return 0;
}

int CeilingPerch::custom_command(int argc, char *argv[])
{
	if (!is_running(desc)) {
		PX4_INFO("not running");
		return PX4_ERROR;
	}

	CeilingPerch *instance = get_instance<CeilingPerch>(desc);
	Request request = Request::None;

	if (argc > 0 && strcmp(argv[0], "perch") == 0) {
		request = Request::Perch;

	} else if (argc > 0 && strcmp(argv[0], "release") == 0) {
		request = Request::Release;

	} else if (argc > 0 && strcmp(argv[0], "abort") == 0) {
		request = Request::Abort;

	} else {
		return print_usage("unknown command");
	}

	if (!instance->request(request)) {
		PX4_ERR("busy with the previous command, try again");
		return PX4_ERROR;
	}

	return PX4_OK;
}

int CeilingPerch::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Perches a multicopter on a flat ceiling and releases it, in offboard mode.

It needs an upward-facing distance sensor (distance_sensor with orientation
ROTATION_UPWARD_FACING), a local position and a hover thrust estimate, and
does not start without them. Started on the ground and disarmed, it arms once
and takes off to PERCH_HOVER_ALT, lowered under a ceiling the sensor reads; it
climbs when the vertical speed estimate has agreed with a downward distance
sensor, if there is one, for 5 s (started in the air, it must have already).
It climbs at PERCH_CLIMB_VEL until the sensor reads PERCH_CREEP_GAP, creeps up
at PERCH_CREEP_VEL, and calls contact when the climb has stopped with the gap
reading under 3 mm (or, for a sensor whose minimum range is above its height
under the top, with the reading gone quiet within 30 mm), the climb speed
corrected by the upward sensor. The climb stops, moves PERCH_CATCH_GAP below
the ceiling (as this perch has read it in the last 3 s, and never nearer the
floor than 0.3 m) and lands if the upward sensor goes silent, or if the vertical
speed estimate and the upward sensor disagree by 0.2 m/s; it is slowed by as
much as the gap closes faster than the estimate climbs. A vehicle that stops
climbing on 1.2 times hover thrust, or is still on the ceiling in the catch,
is let go as from a perch: it may have sealed where no other mode can let go.

Thrusts are fractions of the hover thrust measured in the steady climb (else the
estimator's). On the ceiling it flies attitude and collective-thrust setpoints:
the thrust eases to PERCH_HOLD_FRAC and the attitude setpoint follows the
measured attitude, so the rate integrators do not wind up. With ESC speed
telemetry it holds the rotors' speed (the median of the ESCs that report a
fresh one and agree) at PERCH_SPD_HOLD of the speed measured in the steady
climb, else in the take-off hover; without that speed it says why and holds
the thrust. Where the ceiling unloads the rotors so much that they turn faster
than PERCH_SPD_HOLD on the least thrust the hold gives (PERCH_REL_FRAC and
0.03), it holds the speed that thrust gives. A gap above PERCH_TOPUP_GAP, or
the rotors slowing PERCH_SEAL_DROP below the held speed (on a fixed thrust:
below what they have turned at for their thrust), tops the thrust up until it
seals again, 2 s at most.
The vehicle is taken to have come off when it moves down at 0.3 m/s for 0.1 s,
or when three upward readings in a row show a gap (one, with the vehicle
moving down or the rotors slowing). Its downward speed is the estimate's less
what that reads at rest, never the floor's distance: somebody may walk under
a perched vehicle.

After PERCH_HOLD_T, on 'release', at the battery reserve (or without battery
data, where a reserve is set or the perch holds until told), when the pilot
moves a stick past half travel or manual control is lost (if it has been there
on this perch), or on 'ceiling_perch stop', it lets go at PERCH_REL_FRAC. The release is
confirmed by the gap opening or the vehicle moving down; if not, the thrust
steps down to 0.3 of hover, and if it still holds the vehicle holds on and tries
again after 5 s. It never brakes while attached. The brake arrests the fall on
the vertical speed and measures the hover thrust once clear; then it holds
PERCH_CATCH_GAP below the ceiling and lands (descending itself if the land mode
is refused), or after a stick takeover hands over in Position mode once the
upward sensor reads the ceiling above the vehicle again.

No other mode can let go of the ceiling. So from the last 0.03 m of the creep
(the suction can seal the vehicle on before contact is called) until the catch
has read the ceiling 0.08 m above the vehicle again
(ceiling_perch_status.attached) the commander leaves a manual control loss to
this module: no manual control loss failsafe then, with COM_RCL_EXCEPT and
MAN_OVERRIDE_SPD as they are for every other flight. A flight mode asked for
then (PX4's stick override asks for Position mode) waits in the commander
while this module lets go, and is taken once the vehicle is clear (or after
6 s on the ceiling with no release going on, 20 s in all). The failsafes
that can wait do the same, for 20 s at most; those that cannot (geofence,
wind, flight time, a failure detected) still act on the ceiling, and a perch
does not start with a failsafe standing. The land detector does not call a
vehicle on the ceiling landed. Before and after, PX4 acts as in any offboard
flight, and this module follows its landing or ends. A disarm stops it.
'ceiling_perch stop' with a perch flying returns at once: the module lets go
(again, where a release did not), flies the catch, asks for Hold, else Position
mode (with manual control), else Land, and stops when one has the vehicle.

An offboard source that flies the vehicle (the AE3 bridge) asks for a perch and
for the release on ceiling_perch_command. The perch starts from its hover,
armed and in offboard mode, and after the catch the vehicle is offered back
(ceiling_perch_status.hand_back): the source takes it by sending its setpoints
again, and if it sends none for 3 s the vehicle lands. It lands, not offered,
after a release for the battery, a sensor, a stall or manual control. A pilot
who took over on the sticks has it in Position mode, and a stop gives it to
Hold, Position mode or Land: neither is offered to the source.

The ceiling_perch_status topic logs the phase, gap and thrust. What the module
writes on the console in a perch also goes to a ground station, as status
texts that begin "Perch: ".

### Examples
```
ceiling_perch start
ceiling_perch perch
```
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ceiling_perch", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("perch", "Fly a perch: from the ground (disarmed) or from the air");
	PRINT_MODULE_USAGE_COMMAND_DESCR("release", "Let go of the ceiling now (before contact: as abort)");
	PRINT_MODULE_USAGE_COMMAND_DESCR("abort", "Stop the climb and land, or let go when perched");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

int CeilingPerch::stopWhenClear()
{
	if (!is_running(desc)) {
		return 1;
	}

	CeilingPerch *instance = get_instance<CeilingPerch>(desc);

	if ((instance == nullptr) || !instance->active()) {
		return 1;
	}

	if (!instance->request(Request::Stop)) {
		PX4_ERR("busy with the previous command, try again");
		return PX4_ERROR;
	}

	PX4_INFO("a perch is flying: the module stops when the vehicle is off the ceiling and with another mode");
	return PX4_OK;
}

extern "C" __EXPORT int ceiling_perch_main(int argc, char *argv[])
{
	// 'stop' with a perch flying is the module's to do. PX4's stop forces a module out after 5 s, and a release that
	// does not let go at once is tried again later than that: the vehicle was left on the ceiling, with no module.
	if ((argc > 1) && (strcmp(argv[1], "stop") == 0)) {
		const int stopping = CeilingPerch::stopWhenClear();

		if (stopping != 1) {
			return stopping;
		}
	}

	return ModuleBase::main(CeilingPerch::desc, argc, argv);
}
