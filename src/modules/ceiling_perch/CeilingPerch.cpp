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

#include <cstring>

using namespace ceiling_perch;
using matrix::Eulerf;
using matrix::Quatf;

ModuleBase::Descriptor CeilingPerch::desc{task_spawn, custom_command, print_usage};

namespace
{
constexpr hrt_abstime LOOP_INTERVAL = 10_ms;    // setpoint stream, as fast as a companion's
constexpr hrt_abstime SENSOR_TIMEOUT = 300_ms;  // upward distance reading older than this is stale
constexpr hrt_abstime COMMAND_RETRY = 1_s;      // repeat a mode or arming command not yet in effect

constexpr float ENGAGE_STREAM_TIME = 0.5f;      // [s] setpoints streamed before asking for offboard
constexpr float ENGAGE_TIMEOUT = 30.f;          // [s]
constexpr float TAKEOFF_RAMP_TIME = 4.f;        // [s] eased climb to PERCH_HOVER_ALT
constexpr float TAKEOFF_TIME = 7.f;             // [s] ramp, then settle in hover
constexpr float CLIMB_RAMP_TIME = 1.f;          // [s] eased start of the climb
constexpr float CLIMB_TIMEOUT = 30.f;           // [s] no ceiling found
constexpr float CREEP_TIMEOUT = 15.f;           // [s] no contact
constexpr float THRUST_RAMP_TIME = 1.f;         // [s] from the thrust at contact to PERCH_THR_HOLD
// Pinned to the ceiling the vehicle cannot rotate, so an attitude error only winds up the rate
// integrators (the motors drift apart and kick it at release). After this time the attitude
// setpoint follows the measured attitude: attitude control idles while perched.
constexpr float FOLLOW_ATTITUDE_AFTER = 0.3f;   // [s]
constexpr float CATCH_TIME = 4.f;               // [s] held below the ceiling before landing
constexpr float CATCH_MIN_GAP = 0.05f;          // [m] gap the first reading after the release must show
constexpr float LAND_TIMEOUT = 60.f;            // [s]
constexpr hrt_abstime ESC_TIMEOUT = 100_ms;     // ESC telemetry older than this is stale
// rotor speed hold on the ceiling: thrust from the speed error (fraction of the climb speed); thrust maps
// on rotor speed with a slope near 1.3 hover fractions per unit, so these give a loop of about 0.4 s
constexpr float SPEED_KP = 0.3f;                // [thrust per speed fraction]
constexpr float SPEED_KI = 2.f;                 // [thrust per speed fraction and second]
constexpr float SPEED_INTEGRATOR_LIMIT = 0.3f;  // [thrust] the most the integrator may add or take away
// thrust top-up when the gap begins to open while perched
constexpr float TOPUP_DOWN_SPEED = 0.1f;        // [m/s] downward speed that also triggers it
constexpr float TOPUP_STEP = 0.02f;             // hold raised per top-up (speed fraction, or thrust open-loop)
constexpr float RESEAL_GAP = 0.002f;            // [m] gap read as sealed again
constexpr float RESEAL_TIME = 0.3f;             // [s] time sealed before the top-up ends
constexpr float DETACH_GAP = 0.01f;             // [m] gap that means the top has left the ceiling
// While a top-up pulls the vehicle back, the gap (read at the sensor's rate, so late) can pass DETACH_GAP on
// a slip it recovers; beyond this the ceiling's pull is spent and the top-up cannot win
constexpr float TOPUP_DETACH_GAP = 0.025f;      // [m]
constexpr float BRAKE_SPEED = 1.f;              // rotor speed of the brake, as a fraction of the climb's (hover)
constexpr float HOVER_THRUST_WINDOW = 0.2f;     // [s] end of the brake over which the hover thrust is measured
// the seal monitor starts once the thrust ramp after contact has settled
constexpr float SEAL_SETTLE_TIME = THRUST_RAMP_TIME + 0.5f; // [s]
// and again after a top-up, while the speed loop settles on its new target
constexpr float SEAL_SETTLE_AFTER_TOPUP = 1.f;  // [s]
// Sealed, the ceiling unloads the rotors, so they turn faster per unit of thrust than in free air. The brake
// needs the free-air thrust: measure the ratio once settled on the ceiling, before the probe starts.
constexpr float UNLOAD_WINDOW_START = SEAL_SETTLE_TIME;   // [s] after contact
constexpr float UNLOAD_WINDOW_END = SEAL_SETTLE_TIME + 1.f;
// While the seal monitor runs, a gap reading above PERCH_TOPUP_GAP without the rotors slowing is taken as sensor
// noise unless it lasts this long (an open seal slows them at once: torque about 1.1 of free air at 5 mm)
constexpr float GAP_CONFIRM_TIME = 0.1f;        // [s]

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
} // namespace

CeilingPerch::CeilingPerch() :
	ModuleParams(nullptr),
	ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::nav_and_controllers)
{
}

CeilingPerch::~CeilingPerch()
{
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

void CeilingPerch::Run()
{
	if (should_exit()) {
		ScheduleClear();
		exit_and_cleanup(desc);
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);
		updateParams();
	}

	const hrt_abstime now = hrt_absolute_time();
	updateSubscriptions(now);
	handleRequest(now);

	if (active()) {
		step(now);
		publishStatus(now);
	}

	perf_end(_loop_perf);
}

void CeilingPerch::updateSubscriptions(const hrt_abstime now)
{
	_vehicle_status_sub.update(&_vehicle_status);
	_vehicle_land_detected_sub.update(&_vehicle_land_detected);
	_vehicle_local_position_sub.update(&_vehicle_local_position);
	_vehicle_attitude_sub.update(&_vehicle_attitude);

	battery_status_s battery_status;

	if (_battery_status_sub.update(&battery_status) && battery_status.connected) {
		_battery_remaining = battery_status.remaining;
		const float reserve = _param_perch_bat_res.get();
		_battery_low = ((reserve > 0.f) && (_battery_remaining >= 0.f) && (_battery_remaining <= reserve))
			       || (battery_status.warning >= battery_status_s::WARNING_CRITICAL);
	}

	esc_status_s esc_status;

	if (_esc_status_sub.update(&esc_status)) {
		float sum = 0.f;
		int count = 0;

		for (int i = 0; i < math::min(static_cast<int>(esc_status.esc_count), static_cast<int>(esc_status_s::CONNECTED_ESC_MAX)); i++) {
			if (esc_status.esc_online_flags & (1 << i)) {
				sum += fabsf(static_cast<float>(esc_status.esc[i].esc_rpm));
				count++;
			}
		}

		_rotor_speed = (count > 0) ? sum / count : NAN;
		_esc_timestamp = esc_status.timestamp;
	}

	if ((_esc_timestamp == 0) || (now > _esc_timestamp + ESC_TIMEOUT)) {
		_rotor_speed = NAN;
	}

	failsafe_flags_s failsafe_flags;

	if (_failsafe_flags_sub.update(&failsafe_flags)) {
		_local_position_invalid = failsafe_flags.local_position_invalid;
	}

	vehicle_thrust_setpoint_s thrust_setpoint;

	if (_vehicle_thrust_setpoint_sub.update(&thrust_setpoint)) {
		_collective_thrust = -thrust_setpoint.xyz[2];
	}

	// the first upward-facing distance sensor with a fresh reading
	_gap = NAN;
	_sensor_quality = 0;

	for (int i = 0; i < _distance_sensor_subs.size(); i++) {
		distance_sensor_s distance_sensor;

		if (!_distance_sensor_subs[i].copy(&distance_sensor)
		    || (distance_sensor.orientation != distance_sensor_s::ROTATION_UPWARD_FACING)
		    || (distance_sensor.timestamp > now) || (now - distance_sensor.timestamp > SENSOR_TIMEOUT)) {
			continue;
		}

		_sensor_timestamp = distance_sensor.timestamp;
		const float distance = distance_sensor.current_distance;
		const bool valid = (distance_sensor.signal_quality != 0) && PX4_ISFINITE(distance)
				   && (distance >= distance_sensor.min_distance) && (distance <= distance_sensor.max_distance);

		if (valid) {
			const Eulerf euler(Quatf(_vehicle_attitude.q));
			_gap = verticalGap(distance, euler.phi(), euler.theta(), _param_perch_top_off.get());
			_sensor_quality = (distance_sensor.signal_quality < 0) ? 100 : distance_sensor.signal_quality;
		}

		break;
	}
}

void CeilingPerch::handleRequest(const hrt_abstime now)
{
	// take the pending request, leaving one that arrives meanwhile for the next cycle
	int pending = _request.load();

	while ((pending != static_cast<int>(Request::None))
	       && !_request.compare_exchange(&pending, static_cast<int>(Request::None))) {}

	const Request request = static_cast<Request>(pending);
	const float z = _vehicle_local_position.z;

	switch (request) {
	case Request::None:
		break;

	case Request::Perch:
		if (active()) {
			PX4_WARN("already perching (%s)", phaseName(_phase));
			break;
		}

		if (!_vehicle_local_position.xy_valid || !_vehicle_local_position.z_valid) {
			PX4_ERR("no local position, not perching");
			break;
		}

		if (_battery_low) {
			PX4_ERR("battery at its reserve (%.0f %%), not perching", (double)(100.f * _battery_remaining));
			break;
		}

		_from_ground = !armed();

		if (!_from_ground && _vehicle_land_detected.landed) {
			PX4_ERR("armed on the ground: take off first, or disarm to perch from the ground");
			break;
		}

		_x_hold = _vehicle_local_position.x;
		_y_hold = _vehicle_local_position.y;
		_z_start = z;
		_yaw_hold = Eulerf(Quatf(_vehicle_attitude.q)).psi();
		_z_contact = NAN;
		_z_release = NAN;
		_z_catch = NAN;
		_catch_from_sensor = false;
		_catch_on_velocity = false;
		_thrust = NAN;
		_release_requested = false;
		_release_reason = ceiling_perch_status_s::RELEASE_NONE;
		_climb_speed_sum = 0.f;
		_climb_thrust_sum = 0.f;
		_climb_speed_count = 0;
		_climb_thrust = NAN;
		_unload = NAN;
		_gap_high_since = NAN;
		_speed_reference = NAN;
		_speed_target = NAN;
		_topups = 0;
		_topup_active = false;
		_brake_ff = NAN;
		_perch_thrust_last = NAN;
		_leak_active = false;
		_seal_leaks = 0;
		_hover_thrust_sum = 0.f;
		_hover_thrust_count = 0;
		_hover_thrust = NAN;
		_seal_monitor.reset();
		_speed_probe.start(0.f, false, _param_perch_spd_margin.get(), _param_perch_spd_min.get());
		_contact_detector.reset();
		enter(ceiling_perch_status_s::PHASE_ENGAGE, now);
		break;

	case Request::Release:
		if (_phase == ceiling_perch_status_s::PHASE_PERCHED) {
			_release_requested = true;

		} else {
			PX4_WARN("not perched (%s)", phaseName(_phase));
		}

		break;

	case Request::Abort:
		switch (_phase) {
		case ceiling_perch_status_s::PHASE_ENGAGE:
			stop("aborted", now);
			break;

		case ceiling_perch_status_s::PHASE_TAKEOFF:
		case ceiling_perch_status_s::PHASE_CLIMB:
		case ceiling_perch_status_s::PHASE_CREEP:
			_z_catch = z;
			_catch_from_sensor = true; // hold where it is
			_release_reason = ceiling_perch_status_s::RELEASE_COMMAND;
			enter(ceiling_perch_status_s::PHASE_CATCH, now);
			break;

		case ceiling_perch_status_s::PHASE_PERCHED:
			_release_requested = true;
			break;

		default:
			PX4_INFO("nothing to abort (%s)", phaseName(_phase));
			break;
		}

		break;
	}
}

void CeilingPerch::step(const hrt_abstime now)
{
	// the pilot or a failsafe took the vehicle out of offboard: hand it over
	if ((_phase != ceiling_perch_status_s::PHASE_ENGAGE) && (_phase != ceiling_perch_status_s::PHASE_LAND)
	    && !inOffboard()) {
		stop("left offboard mode", now);
		return;
	}

	const float t = phaseTime(now);
	const float z = _vehicle_local_position.z;

	// battery at its reserve on the way up: hold where it is, then land
	if (_battery_low && ((_phase == ceiling_perch_status_s::PHASE_TAKEOFF) || (_phase == ceiling_perch_status_s::PHASE_CLIMB)
			     || (_phase == ceiling_perch_status_s::PHASE_CREEP))) {
		PX4_WARN("battery at its reserve (%.0f %%), landing", (double)(100.f * _battery_remaining));
		_z_catch = z;
		_catch_from_sensor = true;
		_release_reason = ceiling_perch_status_s::RELEASE_BATTERY;
		enter(ceiling_perch_status_s::PHASE_CATCH, now);
		return;
	}

	switch (_phase) {
	case ceiling_perch_status_s::PHASE_ENGAGE:
		publishPosition(_x_hold, _y_hold, _z_start, now);

		if ((t > ENGAGE_STREAM_TIME) && (now - _last_command > COMMAND_RETRY)) {
			if (!inOffboard()) {
				requestNavState(vehicle_status_s::NAVIGATION_STATE_OFFBOARD, now);

			} else if (_from_ground && !armed()) {
				sendCommand(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM, vehicle_command_s::ARMING_ACTION_ARM, now);
			}
		}

		if (inOffboard() && armed()) {
			enter(_from_ground ? ceiling_perch_status_s::PHASE_TAKEOFF : ceiling_perch_status_s::PHASE_CLIMB, now);

		} else if (t > ENGAGE_TIMEOUT) {
			stop("offboard or arming refused", now);
		}

		break;

	case ceiling_perch_status_s::PHASE_TAKEOFF:
		publishPosition(_x_hold, _y_hold, _z_start - _param_perch_hover_alt.get() * ease(t / TAKEOFF_RAMP_TIME), now);

		if (t > TAKEOFF_TIME) {
			enter(ceiling_perch_status_s::PHASE_CLIMB, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_CLIMB:
		publishClimb(_param_perch_climb_vel.get() * ease(t / CLIMB_RAMP_TIME), now);

		// the rotor speed in the steady climb is the reference the hold on the ceiling is a fraction of
		if ((t > CLIMB_RAMP_TIME) && PX4_ISFINITE(_rotor_speed) && PX4_ISFINITE(_collective_thrust)) {
			_climb_speed_sum += _rotor_speed;
			_climb_thrust_sum += _collective_thrust;
			_climb_speed_count++;
		}

		if (PX4_ISFINITE(_gap) && (_gap < _param_perch_creep_gap.get())) {
			enter(ceiling_perch_status_s::PHASE_CREEP, now);

		} else if (t > CLIMB_TIMEOUT) {
			PX4_WARN("no ceiling found");
			_z_catch = z;
			_catch_from_sensor = true;
			enter(ceiling_perch_status_s::PHASE_CATCH, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_CREEP:
		publishClimb(_param_perch_creep_vel.get(), now);

		if (_contact_detector.update(t, PX4_ISFINITE(_gap), _gap, -_vehicle_local_position.vz)) {
			_z_contact = z;
			_thrust_contact = PX4_ISFINITE(_collective_thrust) ? _collective_thrust : _param_perch_thr_hold.get();
			_detach_detector.reset();
			_speed_reference = (_climb_speed_count > 0) ? _climb_speed_sum / _climb_speed_count : NAN;
			_climb_thrust = (_climb_speed_count > 0) ? _climb_thrust_sum / _climb_speed_count : NAN;
			_unload_sum = 0.f;
			_unload_count = 0;
			_unload = NAN;
			_speed_target = ((_param_perch_spd_hold.get() > 0.f) && PX4_ISFINITE(_speed_reference)) ? _param_perch_spd_hold.get() :
					NAN;

			if ((_param_perch_spd_hold.get() > 0.f) && !PX4_ISFINITE(_speed_target)) {
				PX4_WARN("no ESC speed telemetry in the climb: holding PERCH_THR_HOLD open-loop");
			}

			_speed_contact = (PX4_ISFINITE(_speed_reference) && PX4_ISFINITE(_rotor_speed)) ?
					 _rotor_speed / _speed_reference : 1.f;
			// the speed loop runs from contact: start it at the thrust at contact
			_hold_integrator = math::constrain(_thrust_contact - _param_perch_thr_hold.get(),
							   -SPEED_INTEGRATOR_LIMIT, SPEED_INTEGRATOR_LIMIT);
			_hold_step = 0.f;
			_topup_active = false;
			_topup_end = NAN;
			_leak_active = false;
			_seal_monitor.reset();
			_seal_monitor.setDrop(_param_perch_seal_drop.get());
			// the probe needs the speed loop: holding is a matter of rotor speed
			_speed_probe.start(0.f, _param_perch_spd_probe.get() && PX4_ISFINITE(_speed_target),
					   _param_perch_spd_margin.get(), _param_perch_spd_min.get());
			enter(ceiling_perch_status_s::PHASE_PERCHED, now);

		} else if (t > CREEP_TIMEOUT) {
			PX4_WARN("no contact");
			_z_catch = z;
			enter(ceiling_perch_status_s::PHASE_CATCH, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_PERCHED: {
			// on the ceiling there is no height to hold, only a pull to keep above the weight: the thrust ramps to
			// PERCH_THR_HOLD, then holds the rotor speed at PERCH_SPD_HOLD of the climb's (or that thrust open-loop)
			const float dt = math::constrain(1e-6f * static_cast<float>(now - _last_step), 0.f, 0.1f);
			const float hold_ff = _param_perch_thr_hold.get();
			float hold_thrust;
			const float speed_ratio = PX4_ISFINITE(_speed_reference) ? _rotor_speed / _speed_reference : NAN;
			// the target eases from the speed at contact to the hold over THRUST_RAMP_TIME
			const float target = PX4_ISFINITE(_speed_target) ?
					     _speed_contact + (_speed_target - _speed_contact) * ease(t / THRUST_RAMP_TIME) : NAN;

			if (PX4_ISFINITE(_speed_target) && PX4_ISFINITE(_rotor_speed)) {
				const float error = target - speed_ratio;

				if (!_topup_active) { // the top-up overrides the thrust: do not wind up meanwhile
					_hold_integrator = math::constrain(_hold_integrator + SPEED_KI * error * dt,
									   -SPEED_INTEGRATOR_LIMIT, SPEED_INTEGRATOR_LIMIT);
				}

				hold_thrust = hold_ff + SPEED_KP * error + _hold_integrator;

			} else if (t < THRUST_RAMP_TIME) {
				hold_thrust = _thrust_contact + (hold_ff - _thrust_contact) * ease(t / THRUST_RAMP_TIME);

			} else {
				hold_thrust = hold_ff + _hold_step;
			}

			// a leak in the seal, from the rotors slowing on the same throttle: seen before the gap is
			// large enough for the upward sensor. Not while a top-up overrides the thrust.
			bool leak_start = false;

			if ((t > SEAL_SETTLE_TIME) && !_topup_active
			    && !(PX4_ISFINITE(_topup_end) && (t - _topup_end < SEAL_SETTLE_AFTER_TOPUP))) {
				const bool leak = _seal_monitor.update(t, speed_ratio, target);
				leak_start = leak && !_leak_active;
				_leak_active = leak;

				if (leak_start) {
					_seal_leaks++;
				}

			} else {
				_seal_monitor.pause();
				_leak_active = false;
			}

			// how much faster per unit of thrust the rotors turn sealed than in the climb
			if ((t > UNLOAD_WINDOW_START) && (t < UNLOAD_WINDOW_END) && !_topup_active && PX4_ISFINITE(speed_ratio)
			    && PX4_ISFINITE(_collective_thrust) && (_collective_thrust > 0.05f) && PX4_ISFINITE(_climb_thrust)) {
				_unload_sum += speed_ratio / _collective_thrust * _climb_thrust;
				_unload_count++;

			} else if ((t >= UNLOAD_WINDOW_END) && !PX4_ISFINITE(_unload) && (_unload_count > 0)) {
				_unload = math::constrain(_unload_sum / _unload_count, 0.8f, 2.f);
				PX4_INFO("rotors %.2f times as fast per unit of thrust on the ceiling as in the climb", (double)_unload);
			}

			// the gap beginning to open (or the seal leaking): top up to the thrust at contact until it seals
			// again, and hold faster. With the seal monitor running, a gap the rotors do not feel must last.
			const float topup_gap = _param_perch_topup_gap.get();
			const bool gap_high = (topup_gap > 0.f) && PX4_ISFINITE(_gap) && (_gap > topup_gap);

			if (gap_high) {
				if (!PX4_ISFINITE(_gap_high_since)) {
					_gap_high_since = t;
				}

			} else {
				_gap_high_since = NAN;
			}

			const bool monitor_running = PX4_ISFINITE(speed_ratio) && PX4_ISFINITE(target) && (_param_perch_seal_drop.get() > 0.f)
						     && (t > SEAL_SETTLE_TIME);
			const bool rotors_slow = PX4_ISFINITE(_seal_monitor.shortfall())
						 && (_seal_monitor.shortfall() > 0.5f * _param_perch_seal_drop.get());
			const bool gap_confirmed = gap_high && (!monitor_running || rotors_slow
								|| (t - _gap_high_since >= GAP_CONFIRM_TIME));
			const bool gap_opening = (topup_gap > 0.f) && (gap_confirmed || (_vehicle_local_position.vz > TOPUP_DOWN_SPEED));
			const bool topup_start = (t > FOLLOW_ATTITUDE_AFTER) && !_topup_active && (gap_opening || leak_start);

			if (topup_start) {
				_topup_active = true;
				_topups++;
				_reseal_since = NAN;
				_target_before_topup = _speed_target;
				_thrust_before_topup = _perch_thrust_last;

				if (_speed_probe.probing()) {
					// the probe found the lowest holding speed: hold a margin above it
					_speed_target = _speed_probe.update(t, _speed_target, true);
					PX4_INFO("lowest holding speed %.3f of the climb's: holding %.3f", (double)_speed_probe.found(),
						 (double)_speed_target);

				} else if (PX4_ISFINITE(_speed_target)) {
					_speed_target = math::min(_speed_target + TOPUP_STEP, 1.f);

				} else {
					_hold_step += TOPUP_STEP;
				}

				if (gap_opening) {
					PX4_WARN("gap opening (%.1f mm, down %.2f m/s): thrust top-up %d", (double)(1000.f * _gap),
						 (double)_vehicle_local_position.vz, _topups);

				} else {
					PX4_WARN("seal leaking (rotors %.1f %% slow): thrust top-up %d",
						 (double)(100.f * _seal_monitor.shortfall()), _topups);
				}

			} else if (PX4_ISFINITE(_speed_target)) {
				const bool was_probing = _speed_probe.probing();
				_speed_target = _speed_probe.update(t, _speed_target, false);

				if (!was_probing && _speed_probe.probing()) {
					PX4_INFO("probing for the lowest holding speed from %.3f", (double)_speed_target);

				} else if (was_probing && !_speed_probe.probing()) {
					PX4_INFO("probe at PERCH_SPD_MIN without a leak: holding %.3f", (double)_speed_target);
				}
			}

			if (_topup_active) {
				if (PX4_ISFINITE(_gap) && (_gap < RESEAL_GAP)) {
					if (!PX4_ISFINITE(_reseal_since)) {
						_reseal_since = t;
					}

					if (t - _reseal_since > RESEAL_TIME) {
						_topup_active = false;
						_topup_end = t;

						// carry on from the thrust that held before the top-up, scaled to the raised target
						// (rotor speed taken as proportional to thrust), not from the old target's
						if (PX4_ISFINITE(_speed_target) && PX4_ISFINITE(_target_before_topup) && (_target_before_topup > 0.f)
						    && PX4_ISFINITE(_thrust_before_topup)) {
							_hold_integrator = math::constrain(_thrust_before_topup * _speed_target / _target_before_topup - hold_ff,
											   -SPEED_INTEGRATOR_LIMIT, SPEED_INTEGRATOR_LIMIT);
						}

						PX4_INFO("sealed again");
					}

				} else {
					_reseal_since = NAN;
				}

				hold_thrust = math::max(hold_thrust, _thrust_contact);
			}

			_thrust = math::constrain(hold_thrust, 0.f, 1.f);

			if (!_topup_active) {
				_perch_thrust_last = _thrust;
			}

			publishAttitude(_thrust, (t > FOLLOW_ATTITUDE_AFTER) ? Quatf(_vehicle_attitude.q) : levelAttitude(), now);

			// came off the ceiling (a bump, too little thrust): it is already falling, so skip the
			// release and brake at once, then catch and land as after a release
			_detach_detector.setDetachGap(_topup_active ? TOPUP_DETACH_GAP : DETACH_GAP);

			if ((t > FOLLOW_ATTITUDE_AFTER)
			    && _detach_detector.update(t, PX4_ISFINITE(_gap), _gap, _vehicle_local_position.vz)) {
				PX4_WARN("detached from the ceiling after %.1f s (gap %.3f m, down %.2f m/s), catching",
					 (double)t, (double)_gap, (double)_vehicle_local_position.vz);
				_release_reason = ceiling_perch_status_s::RELEASE_DETACHED;
				_z_release = z;
				enter(ceiling_perch_status_s::PHASE_BRAKE, now);
				break;
			}

			const float hold_time = _param_perch_hold_t.get();

			if (_battery_low) {
				_release_reason = ceiling_perch_status_s::RELEASE_BATTERY;
				PX4_WARN("battery at its reserve (%.0f %%), letting go after %.0f s",
					 (double)(100.f * _battery_remaining), (double)t);

			} else if (_release_requested) {
				_release_reason = ceiling_perch_status_s::RELEASE_COMMAND;

			} else if ((hold_time >= 0.f) && (t > THRUST_RAMP_TIME + hold_time)) {
				_release_reason = ceiling_perch_status_s::RELEASE_TIME;
			}

			if (_release_reason != ceiling_perch_status_s::RELEASE_NONE) {
				_z_release = z;
				enter(ceiling_perch_status_s::PHASE_RELEASE, now);
			}
		}
		break;

	case ceiling_perch_status_s::PHASE_RELEASE:
		_thrust = _param_perch_thr_rel.get();
		publishAttitude(_thrust, levelAttitude(), now);

		if (t > _param_perch_rel_t.get()) {
			enter(ceiling_perch_status_s::PHASE_BRAKE, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_BRAKE:

		// PX4 holds the last attitude setpoint for a while when the control mode changes: ending
		// the attitude stream on a near-hover thrust keeps that hold from dropping the vehicle. With ESC
		// telemetry the brake holds the climb's rotor speed (hover) whatever the battery voltage, from the
		// thrust that held the perch speed scaled to it; without, PERCH_THR_BRAKE.
		if (!PX4_ISFINITE(_brake_ff)) {
			_brake_ff = _param_perch_thr_brake.get();

			if (PX4_ISFINITE(_speed_target) && (_speed_target > 0.f) && PX4_ISFINITE(_perch_thrust_last)) {
				// in free air the rotors need more thrust for a speed than on the ceiling (unloaded there)
				const float unload = PX4_ISFINITE(_unload) ? _unload : 1.f;
				_brake_ff = math::max(_brake_ff, _perch_thrust_last * unload * BRAKE_SPEED / _speed_target);
				PX4_INFO("brake feed-forward %.3f", (double)_brake_ff);
			}

			_hold_integrator = 0.f;
		}

		if (PX4_ISFINITE(_speed_target) && PX4_ISFINITE(_rotor_speed)) {
			const float dt = math::constrain(1e-6f * static_cast<float>(now - _last_step), 0.f, 0.1f);
			const float error = BRAKE_SPEED - _rotor_speed / _speed_reference;
			_hold_integrator = math::constrain(_hold_integrator + SPEED_KI * error * dt,
							   -SPEED_INTEGRATOR_LIMIT, SPEED_INTEGRATOR_LIMIT);
			_thrust = math::constrain(_brake_ff + SPEED_KP * error + _hold_integrator, 0.f, 1.f);

			// the thrust that turns the rotors at the climb's speed in free air is the hover thrust whatever the
			// battery voltage (rotor speed taken as proportional to thrust): the hover thrust estimator restarts
			// from it, as it learned nothing while the ceiling carried the weight
			const float speed_ratio = _rotor_speed / _speed_reference;

			if ((t > _param_perch_brake_t.get() - HOVER_THRUST_WINDOW) && (speed_ratio > 0.5f)) {
				_hover_thrust_sum += _thrust * BRAKE_SPEED / speed_ratio;
				_hover_thrust_count++;
			}

		} else {
			_thrust = _brake_ff;
		}

		publishAttitude(_thrust, levelAttitude(), now);

		if (t > _param_perch_brake_t.get()) {
			if (_hover_thrust_count > 0) {
				_hover_thrust = _hover_thrust_sum / _hover_thrust_count;
				PX4_INFO("hover thrust from the brake: %.3f", (double)_hover_thrust);
			}

			_thrust = NAN;
			// until the upward sensor reads again, below the lower of the contact and release heights
			_z_catch = math::max(_z_contact, _z_release) + _param_perch_catch_gap.get();
			enter(ceiling_perch_status_s::PHASE_CATCH, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_CATCH:

		// the height estimate may have drifted while perched: place the catch by the ceiling itself
		if (!_catch_from_sensor && PX4_ISFINITE(_gap) && (_gap > CATCH_MIN_GAP)) {
			_z_catch = z + (_param_perch_catch_gap.get() - _gap);
			_catch_from_sensor = true;
		}

		if (!PX4_ISFINITE(_z_catch)) {
			_z_catch = z;
		}

		// Flow measures velocity, not position: over a long perch the horizontal position's uncertainty
		// grows past what position control accepts, though the vehicle has not moved. Then hold zero
		// horizontal velocity and the height (offboard velocity control needs only a valid velocity).
		if (_local_position_invalid && !_catch_on_velocity) {
			_catch_on_velocity = true;
			PX4_WARN("horizontal position too uncertain for position control: catching on velocity");
		}

		if (_catch_on_velocity) {
			publishHeight(_z_catch, now);

		} else {
			publishPosition(_x_hold, _y_hold, _z_catch, now);
		}

		if (t > CATCH_TIME) {
			enter(ceiling_perch_status_s::PHASE_LAND, now);
		}

		break;

	case ceiling_perch_status_s::PHASE_LAND:
		if ((_vehicle_status.nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LAND)
		    && (now - _last_command > COMMAND_RETRY) && armed()) {
			requestNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LAND, now);
		}

		if (!armed()) {
			PX4_INFO("landed");
			enter(ceiling_perch_status_s::PHASE_DONE, now);

		} else if (t > LAND_TIMEOUT) {
			stop("landing timed out", now);
		}

		break;

	default:
		break;
	}

	_last_step = now;
}

void CeilingPerch::enter(Phase phase, const hrt_abstime now)
{
	_phase = phase;
	_phase_start = now;
	_last_command = 0;
	PX4_INFO("%s", phaseName(phase));
}

void CeilingPerch::stop(const char *reason, const hrt_abstime now)
{
	PX4_WARN("perch stopped: %s", reason);
	enter(ceiling_perch_status_s::PHASE_DONE, now);
	publishStatus(now);
}

void CeilingPerch::publishPosition(float x, float y, float z, const hrt_abstime now)
{
	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.position = true;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);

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
	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.position = true;
	offboard_control_mode.velocity = true;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);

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
	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.velocity = true;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);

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

void CeilingPerch::publishAttitude(float thrust, const Quatf &q, const hrt_abstime now)
{
	offboard_control_mode_s offboard_control_mode{};
	offboard_control_mode.attitude = true;
	offboard_control_mode.timestamp = now;
	_offboard_control_mode_pub.publish(offboard_control_mode);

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
	ceiling_perch_status_s status{};
	status.timestamp_sample = _sensor_timestamp;
	status.phase = _phase;
	status.gap = _gap;
	status.gap_last_valid = _contact_detector.lastValidGap();
	status.sensor_quality = _sensor_quality;
	status.thrust = _thrust;
	status.z_contact = _z_contact;
	status.battery_remaining = _battery_remaining;
	status.release_reason = _release_reason;
	status.rotor_speed_ratio = PX4_ISFINITE(_speed_reference) ? _rotor_speed / _speed_reference : NAN;
	status.rotor_speed_target = _speed_target;
	status.topups = _topups;
	status.topup_active = _topup_active;
	status.rotor_speed_shortfall = (_phase == ceiling_perch_status_s::PHASE_PERCHED) ? _seal_monitor.shortfall() : NAN;
	status.seal_leaks = _seal_leaks;

	switch (_speed_probe.state()) {
	case ceiling_perch::SpeedProbe::State::Settling: status.probe_state = ceiling_perch_status_s::PROBE_SETTLING; break;

	case ceiling_perch::SpeedProbe::State::Probing: status.probe_state = ceiling_perch_status_s::PROBE_PROBING; break;

	case ceiling_perch::SpeedProbe::State::Done: status.probe_state = ceiling_perch_status_s::PROBE_DONE; break;

	default: status.probe_state = ceiling_perch_status_s::PROBE_OFF; break;
	}

	status.probe_found = _speed_probe.found();
	status.hover_thrust = _hover_thrust;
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
	_last_command = now;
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
	PX4_INFO("phase: %s", phaseName(_phase));
	PX4_INFO("upward distance sensor: gap %.3f m, quality %d %%", (double)_gap, _sensor_quality);
	PX4_INFO("battery: %.0f %% remaining, reserve %.0f %%", (double)(100.f * _battery_remaining),
		 (double)(100.f * _param_perch_bat_res.get()));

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

	if (argc > 0 && strcmp(argv[0], "perch") == 0) {
		instance->request(Request::Perch);
		return PX4_OK;
	}

	if (argc > 0 && strcmp(argv[0], "release") == 0) {
		instance->request(Request::Release);
		return PX4_OK;
	}

	if (argc > 0 && strcmp(argv[0], "abort") == 0) {
		instance->request(Request::Abort);
		return PX4_OK;
	}

	return print_usage("unknown command");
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
ROTATION_UPWARD_FACING) and a local position. Started on the ground and
disarmed, it arms and takes off to PERCH_HOVER_ALT; started in the air, it
climbs from where it is. It climbs at PERCH_CLIMB_VEL until the sensor reads
PERCH_CREEP_GAP, creeps up at PERCH_CREEP_VEL, and calls contact when the
climb has stopped with the gap reading under 3 mm (or, for a sensor whose
minimum range is above its height under the top, with the reading gone quiet
within 30 mm). On the ceiling it flies attitude and collective-thrust setpoints:
the thrust ramps to PERCH_THR_HOLD and the attitude setpoint follows the
measured attitude, so the rate integrators do not wind up. After PERCH_HOLD_T
(or 'release', or when the battery falls to PERCH_BAT_RES or reaches a critical
warning) it cuts to PERCH_THR_REL, brakes at PERCH_THR_BRAKE, holds
PERCH_CATCH_GAP below the ceiling and lands. A battery at its reserve on the
way up stops the climb and lands. Coming off the ceiling unexpectedly while
perched (the upward sensor reads a gap above 10 mm, or the vehicle moves down
faster than 0.3 m/s for 0.1 s) goes straight to the brake and catch.

With ESC speed telemetry it holds the mean rotor speed at PERCH_SPD_HOLD of the
climb's instead of a fixed thrust. A gap above PERCH_TOPUP_GAP, or the rotors
slowing PERCH_SEAL_DROP below their target (the seal leaking: an unsealed rotor
carries more torque), tops the thrust up until it seals again. With
PERCH_SPD_PROBE it then lowers the held speed until the seal first leaks and
holds PERCH_SPD_MARGIN above that. In the brake it measures the thrust that
turns the rotors at the climb's speed (hover), from which the hover thrust
estimator restarts after the perch. If the horizontal position has become too
uncertain for position control by then (flow measures velocity only, and its
uncertainty grows over a long perch), the catch holds zero horizontal velocity
and the height instead.

Leaving offboard mode hands the vehicle back at once.

The ceiling_perch_status topic logs the phase, gap and thrust.

### Examples
```
ceiling_perch start
ceiling_perch perch
```
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("ceiling_perch", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("perch", "Fly a perch: from the ground (disarmed) or from the air");
	PRINT_MODULE_USAGE_COMMAND_DESCR("release", "Let go of the ceiling now");
	PRINT_MODULE_USAGE_COMMAND_DESCR("abort", "Stop the climb and hold, or let go when perched");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int ceiling_perch_main(int argc, char *argv[])
{
	return ModuleBase::main(CeilingPerch::desc, argc, argv);
}
