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
 * catches below the ceiling and lands, or hands over to the pilot.
 */

#pragma once

#include "CeilingPerchLogic.hpp"

#include <drivers/drv_hrt.h>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <lib/systemlib/mavlink_log.h>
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
#include <uORB/topics/ceiling_perch_command.h>
#include <uORB/topics/ceiling_perch_status.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/esc_status.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/hover_thrust_estimate.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/mavlink_log.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_acceleration.h>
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
		Stop,
	};

	/**
	 * 'ceiling_perch stop' with a perch flying: asks the module to let go, fly the catch, hand the vehicle over
	 * and then stop by itself.
	 *
	 * @return 1 when no perch is flying (PX4's own stop is to run), else PX4_OK or PX4_ERROR
	 */
	static int stopWhenClear();

	/** @return false while an earlier request has not been taken yet */
	bool request(Request request)
	{
		int expected = static_cast<int>(Request::None);
		return _request.compare_exchange(&expected, static_cast<int>(request));
	}

private:
	using Phase = uint8_t;

	void Run() override;

	void updateSubscriptions(const hrt_abstime now);
	void updateSpeedChecks(const hrt_abstime now);
	void handleRequest(const hrt_abstime now);
	bool startChecks(const hrt_abstime now, bool hand_back);
	bool otherOffboardSource(const hrt_abstime now);
	void handleStop(const hrt_abstime now, bool forced);
	void step(const hrt_abstime now);
	bool approachChecks(float time, float commanded_climb, const hrt_abstime now);
	bool speedMismatch(float time);
	float limitClimb(float climb_speed) const;
	float measuredClimbSpeed() const;
	void contact(const hrt_abstime now, bool climb_steady);
	void stepPerched(float time, bool manual_control_lost, bool takeover, const hrt_abstime now);
	void startRelease(uint8_t reason, const hrt_abstime now, bool at_rest = true);
	void stepRelease(float t, float time, const hrt_abstime now);
	void startBrake(const hrt_abstime now);
	void stepBrake(float t, const hrt_abstime now);
	void stepCatch(float t, const hrt_abstime now);
	/** Whether a vehicle found back on the ceiling after it came off is to perch on. */
	bool perchOnAgain() const;
	/** Back to the perch, sealed on again in the brake or the catch. */
	void perchOn(const char *where, const hrt_abstime now);
	void stepLand(float t, const hrt_abstime now);
	void abortClimb(uint8_t reason, const hrt_abstime now);
	void endApproach(uint8_t reason, const hrt_abstime now);
	void enter(Phase phase, const hrt_abstime now);
	void stop(const char *reason, const hrt_abstime now);

	/** How much a line matters: the console's level, and the ground station's severity. */
	enum class Notice : uint8_t { Info, Warning, Error };

	/**
	 * A line of the perch: to the console and the log as it is, and to the ground station as a status text
	 * with "Perch: " before it. Only from the work queue. What does not fit a status text is cut.
	 */
	void say(Notice level, const char *format, ...) __attribute__((format(printf, 3, 4)));
	void leaveOffboard(const hrt_abstime now);

	void publishOffboardMode(bool position, bool velocity, bool attitude, const hrt_abstime now);
	void publishPosition(float x, float y, float z, const hrt_abstime now);
	void publishClimb(float climb_speed, const hrt_abstime now);
	void publishHeight(float z, const hrt_abstime now);
	void publishDescent(float speed, const hrt_abstime now);
	void publishAttitude(float thrust, const matrix::Quatf &q, const hrt_abstime now);
	void publishStatus(const hrt_abstime now);
	void sendCommand(uint32_t command, float param1, const hrt_abstime now);
	void requestNavState(uint8_t nav_state, const hrt_abstime now);

	bool active() const;
	bool inOffboard() const { return _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD; }
	bool nearCeiling() const;
	bool modeAskedFor() const;
	bool failsafeWaiting() const;
	bool armed() const { return _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED; }
	float phaseTime(const hrt_abstime now) const { return 1e-6f * static_cast<float>(now - _phase_start); }
	float perchTime(const hrt_abstime now) const { return 1e-6f * static_cast<float>(now - _perch_start); }
	matrix::Quatf levelAttitude() const { return matrix::Quatf(matrix::Eulerf(0.f, 0.f, _yaw_hold)); }
	bool sensorAlive(const hrt_abstime now) const;
	static bool hoverThrustPlausible(float thrust);
	bool gapValid() const { return PX4_ISFINITE(_gap); }
	/** The gap over what the upward sensor reads sealed, where a top-up has shown that (see PerchHold). */
	float sealGap() const { return _gap - _perch_hold.gapBaseline(); }
	bool floorSensorAlive(const hrt_abstime now) const;
	bool speedAgreed(const hrt_abstime now) const;
	float climbSpeed() const { return _vehicle_local_position.v_z_valid ? -_vehicle_local_position.vz : NAN; }
	float yaw() const { return matrix::Eulerf(matrix::Quatf(_vehicle_attitude.q)).psi(); }

	// Publications
	uORB::Publication<ceiling_perch_status_s>     _status_pub{ORB_ID(ceiling_perch_status)};
	uORB::Publication<offboard_control_mode_s>    _offboard_control_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<trajectory_setpoint_s>      _trajectory_setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<vehicle_attitude_setpoint_s> _vehicle_attitude_setpoint_pub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Publication<vehicle_command_s>          _vehicle_command_pub{ORB_ID(vehicle_command)};
	orb_advert_t _mavlink_log_pub{nullptr};
	char _message[sizeof(mavlink_log_s::text)] {};   // "Perch: " and the line, as the ground station gets it

	// Subscriptions
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _battery_status_sub{ORB_ID(battery_status)};
	uORB::Subscription _ceiling_perch_command_sub{ORB_ID(ceiling_perch_command)};
	uORB::Subscription _esc_status_sub{ORB_ID(esc_status)};
	uORB::Subscription _failsafe_flags_sub{ORB_ID(failsafe_flags)};
	uORB::Subscription _hover_thrust_estimate_sub{ORB_ID(hover_thrust_estimate)};
	uORB::Subscription _manual_control_setpoint_sub{ORB_ID(manual_control_setpoint)};
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_sensor_subs{ORB_ID::distance_sensor};
	uORB::Subscription _vehicle_acceleration_sub{ORB_ID(vehicle_acceleration)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _offboard_control_mode_sub{ORB_ID(offboard_control_mode)};
	uORB::Subscription _vehicle_thrust_setpoint_sub{ORB_ID(vehicle_thrust_setpoint)};

	vehicle_attitude_s _vehicle_attitude{};
	vehicle_land_detected_s _vehicle_land_detected{};
	vehicle_local_position_s _vehicle_local_position{};
	vehicle_status_s _vehicle_status{};
	manual_control_setpoint_s _manual_control_setpoint{};
	float _collective_thrust{NAN};    ///< latest collective thrust setpoint, from vehicle_thrust_setpoint
	float _specific_force{NAN};       ///< [m/s^2] upward specific force along the body's vertical axis
	float _hover_thrust_estimate{NAN}; ///< latest from the hover thrust estimator
	bool _hover_thrust_estimate_valid{false};
	float _battery_remaining{-1.f};   ///< remaining charge of the battery, -1 when unknown
	bool _battery_low{true};          ///< at PERCH_BAT_RES, critical, or (where the perch is to end on it) without data
	bool _battery_fresh{false};       ///< a connected battery reported within BatteryReserve::TIMEOUT
	ceiling_perch::BatteryReserve _battery{};
	hrt_abstime _battery_timestamp{0}; ///< when it last reported
	bool _local_position_invalid{false}; ///< commander finds the horizontal position too uncertain for position modes
	bool _manual_control_lost{true};  ///< commander has no manual control
	esc_status_s _esc_status{};       ///< the latest: each ESC's speed ages by its own time stamp
	ceiling_perch::RotorSpeed _rotor_speed_tracker{}; ///< their median, continuous when an ESC drops out of it
	float _rotor_speed{NAN};          ///< the rotors' speed from it (ESC telemetry units), NaN without one
	hrt_abstime _last_run{0};

	// upward distance sensor
	float _gap{NAN};                  ///< [m] vertical gap from the latest valid reading, NaN when invalid
	uint8_t _sensor_quality{0};
	float _sensor_min_distance{0.f};  ///< [m] the upward sensor's minimum range
	float _sensor_max_distance{NAN};  ///< [m] and its maximum, which some report for no target
	hrt_abstime _sensor_timestamp{0}; ///< time of the latest fresh upward message, valid or not
	bool _sensor_new{false};          ///< a new upward message this cycle
	ceiling_perch::CeilingHeight _ceiling_height{}; ///< the ceiling's height, as this perch has read it

	// downward distance sensor, to check the vertical speed estimate over the floor
	float _floor_height{NAN};         ///< [m] height above the floor from the latest valid reading
	hrt_abstime _floor_timestamp{0};  ///< time of the latest fresh downward message, valid or not
	bool _floor_new{false};
	bool _floor_check{false};         ///< a downward sensor was there at the start: the vertical speed is checked
	ceiling_perch::SpeedBias _floor_speed_bias{};
	float _floor_agreed_for{0.f};     ///< [s] the estimate has agreed with the downward sensor for
	ceiling_perch::SpeedBias _ceiling_speed_bias{ceiling_perch::SpeedBias::Config{0.3f, 1.f, 1.5f, 0.5f}};
	ceiling_perch::Persistence _ceiling_speed_mismatch{};
	ceiling_perch::Persistence _speed_unusable{};

	px4::atomic<int> _request{static_cast<int>(Request::None)};

	Phase _phase{ceiling_perch_status_s::PHASE_IDLE};
	hrt_abstime _phase_start{0};
	hrt_abstime _perch_start{0};
	bool _from_ground{false};         ///< started disarmed on the ground: arm, take off, land
	uint8_t _nav_state_at_start{0};   ///< mode before the perch, restored if it stops on the ground
	bool _release_requested{false};   ///< 'release' or 'abort' while perched
	uint8_t _release_reason{ceiling_perch_status_s::RELEASE_NONE};
	uint8_t _approach_end_reason{ceiling_perch_status_s::RELEASE_NONE}; ///< why an approach was ended on the ceiling: it stays a reason to let go
	bool _manual_control_seen{false}; ///< manual control has been there on this perch: its loss lands the vehicle
	bool _hand_back{false};           ///< asked for by an offboard source, which gets the vehicle back after the catch
	bool _handover{false};            ///< hand over to Position mode after the catch (the pilot took over)
	bool _handover_requested{false};
	float _handover_time{NAN};        ///< [s] phase time of the Position mode request
	bool _exit_pending{false};        ///< stopped: off the ceiling and handed over first
	bool _stop_requested{false};      ///< by 'ceiling_perch stop', which waits for the vehicle however long the release takes
	hrt_abstime _exit_deadline{0};
	hrt_abstime _offboard_mode_published{0}; ///< the last offboard_control_mode of this module
	hrt_abstime _handover_next{0};    ///< stopped: when to ask for the next mode
	hrt_abstime _handover_deadline{0}; ///< stopped in the air: until when to ask
	int _handover_attempt{0};         ///< modes asked for so far when leaving offboard
	uint8_t _offboard_requests{0};
	bool _arm_requested{false};
	float _arm_request_time{NAN};     ///< [s] phase time of the arming request
	bool _speed_wait_reported{false};
	bool _land_requested{false};
	bool _land_mode_seen{false};
	bool _own_descent{false};         ///< the land mode was refused: descending on velocity setpoints
	bool _disarm_requested{false};
	float _landed_since{NAN};         ///< [s] phase time

	float _x_hold{0.f};
	float _y_hold{0.f};
	float _z_start{0.f};              ///< local z where the perch started
	float _yaw_hold{0.f};
	float _takeoff_height{NAN};       ///< [m] take-off height, PERCH_HOVER_ALT lowered under a low ceiling
	float _takeoff_limit{NAN};        ///< [m] and the most the take-off rises, by the ceiling as it is read on the way
	float _creep_timeout{NAN};        ///< [s]
	float _z_contact{NAN};
	float _z_release{NAN};
	float _z_catch{NAN};
	bool _catch_from_sensor{false};
	bool _catch_unplaced_reported{false};
	bool _catch_unaided_reported{false};
	ceiling_perch::CatchHeight _catch_height{};
	ceiling_perch::Persistence _sealed_in_brake{};
	int _reseals{0};                  ///< times a detached vehicle sealed on again in the brake and perched on
	float _hold_start{NAN};           ///< [s] perch time of the first contact: PERCH_HOLD_T counts from it
	bool _catch_on_velocity{false};   ///< holding zero horizontal velocity and the height (from the catch on), not a position
	bool _sealed{false};              ///< on the ceiling with evidence of the seal: EKF2 holds the horizontal velocity at zero on it
	ceiling_perch::Persistence _held_up{};
	ceiling_perch::FallSpeed _fall_speed{}; ///< how fast the vehicle comes off the ceiling, by its own estimate alone
	ceiling_perch::ResetCounter _xy_resets{};
	ceiling_perch::ResetCounter _z_resets{};
	ceiling_perch::ResetCounter _vz_resets{};
	ceiling_perch::ResetCounter _heading_resets{};
	float _hover_thrust_climb{NAN};   ///< hover thrust the perch went up on, to check the brake's against
	float _thrust{NAN};               ///< collective thrust setpoint while on attitude setpoints

	// thrusts and rotor speeds
	float _hover_thrust_ref{NAN};     ///< hover thrust the perch's thrusts are fractions of
	const char *_hover_thrust_source{"the estimator's"}; ///< where it comes from, for the console
	int _catch_held_count{0};         ///< times the catch found the vehicle still on the ceiling
	float _takeoff_thrust_sum{0.f};   ///< collective thrusts settled in the take-off hover
	int _takeoff_thrust_count{0};
	float _climb_thrust_sum{0.f};     ///< collective thrusts in the steady climb
	int _climb_thrust_count{0};
	ceiling_perch::SpeedReference _climb_reference{}; ///< the rotors' speed in the steady climb
	ceiling_perch::SpeedReference _hover_reference{}; ///< and settled in the take-off hover
	float _speed_reference{NAN};      ///< rotor speed the hold is a fraction of: the climb's, else the take-off hover's
	bool _thrust_invalid_reported{false};
	float _contact_time{NAN};         ///< [s] perch time of contact
	float _contact_thrust{NAN};       ///< collective thrust at the perch's first contact: what a top-up goes back to
	float _down_speed_release{NAN};   ///< [m/s] downward speed estimate when the release began
	float _hover_thrust{NAN};         ///< hover thrust measured in the brake
	uint8_t _release_attempts{0};
	float _release_retry_at{NAN};     ///< [s] perch time before which no release is begun (after one that held)
	float _mode_wait_time{NAN};       ///< [s] catch time at which the catch ended with a mode waiting in the commander

	ceiling_perch::ContactDetector _contact_detector{};
	ceiling_perch::StallDetector _stall_detector{};
	ceiling_perch::Persistence _catch_held{};
	ceiling_perch::StickTakeover _stick_takeover{};
	ceiling_perch::PerchHold _perch_hold{};
	ceiling_perch::Release _release{};
	ceiling_perch::Brake _brake{};
	ceiling_perch::Attachment _attachment{};
	ceiling_perch::HandBack _hand_back_offer{};

	perf_counter_t _loop_perf{perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::PERCH_HOVER_ALT>) _param_perch_hover_alt,
		(ParamFloat<px4::params::PERCH_CLIMB_VEL>) _param_perch_climb_vel,
		(ParamFloat<px4::params::PERCH_CREEP_GAP>) _param_perch_creep_gap,
		(ParamFloat<px4::params::PERCH_CREEP_VEL>) _param_perch_creep_vel,
		(ParamFloat<px4::params::PERCH_TOP_OFF>) _param_perch_top_off,
		(ParamFloat<px4::params::PERCH_HOLD_FRAC>) _param_perch_hold_frac,
		(ParamFloat<px4::params::PERCH_HOLD_T>) _param_perch_hold_t,
		(ParamFloat<px4::params::PERCH_REL_FRAC>) _param_perch_rel_frac,
		(ParamFloat<px4::params::PERCH_REL_T>) _param_perch_rel_t,
		(ParamFloat<px4::params::PERCH_BRK_FRAC>) _param_perch_brk_frac,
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
