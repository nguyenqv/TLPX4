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
 * @file CeilingPerch.hpp
 *
 * Perch a multicopter on a flat ceiling and release it, in offboard mode.
 *
 * Finds the ceiling with an upward-facing distance sensor, creeps up until the
 * top touches, hangs on attitude and collective-thrust setpoints, lets go,
 * catches below the ceiling and lands.
 */

#pragma once

#include "CeilingPerchLogic.hpp"

#include <drivers/drv_hrt.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/ceiling_perch_status.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>

using namespace time_literals;

class CeilingPerch : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	CeilingPerch();
	~CeilingPerch() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

	int print_status() override;

	enum class Request : int {
		None = 0,
		Perch,
		Release,
		Abort,
	};

	void request(Request request) { _request.store(static_cast<int>(request)); }

private:
	using Phase = uint8_t;

	void Run() override;

	void updateSubscriptions(const hrt_abstime now);
	void handleRequest(const hrt_abstime now);
	void step(const hrt_abstime now);
	void enter(Phase phase, const hrt_abstime now);
	void stop(const char *reason, const hrt_abstime now);

	void publishPosition(float x, float y, float z, const hrt_abstime now);
	void publishClimb(float climb_speed, const hrt_abstime now);
	void publishHeight(float z, const hrt_abstime now);
	void publishAttitude(float thrust, const matrix::Quatf &q, const hrt_abstime now);
	void publishStatus(const hrt_abstime now);
	void sendCommand(uint32_t command, float param1, const hrt_abstime now);
	void requestNavState(uint8_t nav_state, const hrt_abstime now);

	bool active() const;
	bool inOffboard() const { return _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD; }
	bool armed() const { return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED; }
	float phaseTime(const hrt_abstime now) const { return 1e-6f * static_cast<float>(now - _phase_start); }
	matrix::Quatf levelAttitude() const { return matrix::Quatf(matrix::Eulerf(0.f, 0.f, _yaw_hold)); }

	// Publications
	uORB::Publication<ceiling_perch_status_s>     _status_pub{ORB_ID(ceiling_perch_status)};
	uORB::Publication<offboard_control_mode_s>    _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<trajectory_setpoint_s>      _trajectory_setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<vehicle_attitude_setpoint_s> _vehicle_attitude_setpoint_pub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Publication<vehicle_command_s>          _vehicle_command_pub{ORB_ID(vehicle_command)};

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::Subscription _failsafe_flags_sub{ORB_ID(failsafe_flags)};
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_sensor_subs{ORB_ID::distance_sensor};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};

	vehicle_attitude_s _vehicle_attitude{};
	vehicle_land_detected_s _vehicle_land_detected{};
	vehicle_local_position_s _vehicle_local_position{};
	vehicle_status_s _vehicle_status{};
	float _collective_thrust{NAN};    ///< latest collective thrust setpoint, from vehicle_thrust_setpoint
	float _battery_remaining{-1.f};   ///< remaining charge of the battery, -1 when unknown
	bool _local_position_invalid{false}; ///< commander finds the horizontal position too uncertain for position modes
	bool _catch_on_velocity{false};   ///< the catch holds zero horizontal velocity instead of a position
	float _rotor_speed{NAN};          ///< mean ESC rotor speed (ESC telemetry units), NaN without fresh telemetry
	hrt_abstime _esc_timestamp{0};

	// rotor speed hold and thrust top-up while perched
	float _climb_speed_sum{0.f};      ///< sum of rotor speeds in the steady climb
	float _climb_thrust_sum{0.f};     ///< sum of collective thrusts in the steady climb
	int _climb_speed_count{0};
	float _climb_thrust{NAN};         ///< mean collective thrust in the steady climb
	float _unload_sum{0.f};
	int _unload_count{0};
	float _unload{NAN};               ///< rotor speed per thrust on the ceiling over that in the climb
	float _gap_high_since{NAN};       ///< [s] phase time the gap has read above PERCH_TOPUP_GAP since
	float _speed_reference{NAN};      ///< mean rotor speed in the climb: the "hover" speed the hold is a fraction of
	float _speed_target{NAN};         ///< rotor speed held, as a fraction of _speed_reference; NaN: open-loop thrust
	float _hold_integrator{0.f};      ///< thrust from the speed loop's integrator
	float _speed_contact{NAN};        ///< rotor speed at contact, as a fraction of _speed_reference
	float _brake_ff{NAN};             ///< brake thrust feed-forward
	float _perch_thrust_last{NAN};    ///< thrust that held the perch speed last, for the brake feed-forward
	float _hold_step{0.f};            ///< open-loop thrust added by top-ups
	bool _topup_active{false};
	uint16_t _topups{0};
	float _topup_end{NAN};            ///< [s] phase time the last top-up ended
	float _target_before_topup{NAN};  ///< speed target before the top-up raised it
	float _thrust_before_topup{NAN};  ///< thrust that held the perch before the top-up
	bool _leak_active{false};         ///< the seal monitor sees a leak now
	uint16_t _seal_leaks{0};          ///< leaks seen from the rotor speed
	float _hover_thrust_sum{0.f};     ///< brake thrust scaled to the climb's rotor speed, summed over its end
	int _hover_thrust_count{0};
	float _hover_thrust{NAN};         ///< thrust that turns the rotors at the climb's speed in free air
	float _reseal_since{NAN};         ///< [s] phase time the gap has read closed since
	hrt_abstime _last_step{0};
	bool _battery_low{false};         ///< at PERCH_BAT_RES or critical
	uint8_t _release_reason{ceiling_perch_status_s::RELEASE_NONE};

	// upward distance sensor
	float _gap{NAN};                  ///< [m] vertical gap from the latest valid reading, NaN when invalid
	uint8_t _sensor_quality{0};
	hrt_abstime _sensor_timestamp{0};  ///< timestamp of the upward reading

	px4::atomic<int> _request{static_cast<int>(Request::None)};

	Phase _phase{ceiling_perch_status_s::PHASE_IDLE};
	hrt_abstime _phase_start{0};
	hrt_abstime _last_command{0};
	bool _from_ground{false};         ///< started disarmed on the ground: arm, take off, land
	bool _release_requested{false};   ///< 'release' or 'abort' while perched

	float _x_hold{0.f};
	float _y_hold{0.f};
	float _z_start{0.f};              ///< local z where the perch started
	float _yaw_hold{0.f};
	float _z_contact{NAN};
	float _z_release{NAN};
	float _z_catch{NAN};
	bool _catch_from_sensor{false};
	float _thrust_contact{NAN};
	float _thrust{NAN};               ///< collective thrust setpoint while on attitude setpoints

	ceiling_perch::ContactDetector _contact_detector{};
	ceiling_perch::DetachDetector _detach_detector{};
	ceiling_perch::SealMonitor _seal_monitor{};
	ceiling_perch::SpeedProbe _speed_probe{};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::PERCH_HOVER_ALT>) _param_perch_hover_alt,
		(ParamFloat<px4::params::PERCH_CLIMB_VEL>) _param_perch_climb_vel,
		(ParamFloat<px4::params::PERCH_CREEP_GAP>) _param_perch_creep_gap,
		(ParamFloat<px4::params::PERCH_CREEP_VEL>) _param_perch_creep_vel,
		(ParamFloat<px4::params::PERCH_TOP_OFF>) _param_perch_top_off,
		(ParamFloat<px4::params::PERCH_THR_HOLD>) _param_perch_thr_hold,
		(ParamFloat<px4::params::PERCH_HOLD_T>) _param_perch_hold_t,
		(ParamFloat<px4::params::PERCH_THR_REL>) _param_perch_thr_rel,
		(ParamFloat<px4::params::PERCH_REL_T>) _param_perch_rel_t,
		(ParamFloat<px4::params::PERCH_THR_BRAKE>) _param_perch_thr_brake,
		(ParamFloat<px4::params::PERCH_BRAKE_T>) _param_perch_brake_t,
		(ParamFloat<px4::params::PERCH_CATCH_GAP>) _param_perch_catch_gap,
		(ParamFloat<px4::params::PERCH_BAT_RES>) _param_perch_bat_res,
		(ParamFloat<px4::params::PERCH_SPD_HOLD>) _param_perch_spd_hold,
		(ParamFloat<px4::params::PERCH_TOPUP_GAP>) _param_perch_topup_gap,
		(ParamFloat<px4::params::PERCH_SEAL_DROP>) _param_perch_seal_drop,
		(ParamBool<px4::params::PERCH_SPD_PROBE>) _param_perch_spd_probe,
		(ParamFloat<px4::params::PERCH_SPD_MARGIN>) _param_perch_spd_margin,
		(ParamFloat<px4::params::PERCH_SPD_MIN>) _param_perch_spd_min
	)
};
