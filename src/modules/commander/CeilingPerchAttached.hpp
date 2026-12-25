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
 * @file CeilingPerchAttached.hpp
 *
 * Whether ceiling_perch has the vehicle on a ceiling.
 *
 * On a ceiling no flight mode but ceiling_perch's own release can let go: the
 * collective thrust of every other mode stays above what the ducts' seal holds
 * on. Taken out of offboard mode there, the vehicle stays up until the battery
 * sags. So while ceiling_perch reports the vehicle attached, the commander
 * leaves a manual control loss to it: it lets go first, and once it reports the
 * vehicle clear the commander acts as in any other flight. A flight mode asked
 * for meanwhile waits for the same (ModeWait), the stick override's Position
 * mode among them, and so do the failsafes that can be deferred.
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <uORB/topics/vehicle_status.h>

namespace ceiling_perch_attached
{

/// ceiling_perch publishes its status every 10 ms while it flies: one this old comes from a module that has stopped
static constexpr hrt_abstime STATUS_TIMEOUT = 500 * 1000; // [us]

/**
 * @param attached ceiling_perch_status.attached
 * @param status_timestamp [us] time of that status, 0 for none
 * @param now [us]
 * @param armed whether the vehicle is armed
 * @param nav_state vehicle_status.nav_state
 * @return true while ceiling_perch has the vehicle on a ceiling: attached in a status that is not stale, armed,
 * in offboard mode
 */
static inline bool inOffboard(bool attached, hrt_abstime status_timestamp, hrt_abstime now, bool armed, uint8_t nav_state)
{
	return attached
	       && (status_timestamp != 0) && (now < status_timestamp + STATUS_TIMEOUT)
	       && armed
	       && (nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD);
}

/// On the ceiling without ceiling_perch letting go: longer than it waits before it tries a release again that did
/// not let go (5 s)
static constexpr hrt_abstime MODE_WAIT_IDLE_MAX = 6 * 1000 * 1000; // [us]
/// In all, however often it has tried: it lets go, brakes and reads the vehicle clear in about a second, and a catch
/// that cannot read it clear (no upward reading) ends within 5 s
static constexpr hrt_abstime MODE_WAIT_MAX = 20 * 1000 * 1000; // [us]

/// A failsafe held back while ceiling_perch has the vehicle on a ceiling acts after this at the latest, as
/// MODE_WAIT_MAX for a mode. ceiling_perch lets go on seeing one wait (vehicle_status.failsafe_defer_state).
static constexpr int FAILSAFE_DEFER_TIMEOUT_S = 20;

/**
 * Whether what the failsafe state machine has selected is a failsafe's mode, to be taken at once, and not part of a
 * mode the user asked for, which waits (ModeWait).
 *
 * A mode the user asks for that cannot run (Position without a horizontal position) comes out of the state machine
 * as a fallback action, above Warn like a failsafe, and one that is never deferred. Taken at once it would have a
 * vehicle on a ceiling in Altitude mode. So with a mode asked for, whatever is selected waits with it: the vehicle
 * is being let go already. With offboard still the user's mode, an action is a failsafe's.
 *
 * @param action_above_warn the selected action is more than a warning
 * @param user_intended_mode the mode the user asked for
 */
static inline bool failsafeTakesVehicle(bool action_above_warn, uint8_t user_intended_mode)
{
	return action_above_warn && (user_intended_mode == vehicle_status_s::NAVIGATION_STATE_OFFBOARD);
}

/**
 * A flight mode asked for while ceiling_perch has the vehicle on a ceiling.
 *
 * Taken at once, the mode would have a vehicle it cannot let go of. So it waits: the vehicle stays in offboard
 * mode, ceiling_perch sees the wish in vehicle_status.nav_state_user_intention and lets go, and the mode is taken
 * when the vehicle is no longer reported attached. A ceiling_perch that does not let go must not keep the pilot out
 * of a mode with the thrust on a stick, which can: the wait runs out after MODE_WAIT_IDLE_MAX on the ceiling with no
 * release going on, so not in the middle of one, and after MODE_WAIT_MAX whatever goes on.
 *
 * Only a mode the user asked for waits. A failsafe's is taken at once (failsafeTakesVehicle()): those that can be
 * deferred are deferred instead, by the commander, for as long as the vehicle is attached.
 */
class ModeWait
{
public:
	/**
	 * @param attached_in_offboard inOffboard()
	 * @param letting_go whether ceiling_perch is letting go now: in its release, brake or catch
	 * @param failsafe whether nav_state is a failsafe's choice
	 * @param nav_state the navigation state the commander would take now
	 * @param now [us]
	 * @return the navigation state to take
	 */
	uint8_t update(bool attached_in_offboard, bool letting_go, bool failsafe, uint8_t nav_state, hrt_abstime now)
	{
		const bool wish = attached_in_offboard && !failsafe && (nav_state != vehicle_status_s::NAVIGATION_STATE_OFFBOARD);

		if (!wish) {
			_waiting = false;
			_gave_up = false;
			return nav_state;
		}

		if (!_waiting) {
			_waiting = true;
			_since = now;
			_idle_since = now;
		}

		if (letting_go) {
			_idle_since = now;
		}

		_gave_up = (now >= _idle_since + MODE_WAIT_IDLE_MAX) || (now >= _since + MODE_WAIT_MAX);
		return _gave_up ? nav_state : vehicle_status_s::NAVIGATION_STATE_OFFBOARD;
	}

	/** A mode is waiting, or was taken at the last update because the wait ran out. */
	bool waiting() const { return _waiting; }

	/** The wait ran out at the last update: the mode was taken with the vehicle still reported attached. */
	bool gaveUp() const { return _gave_up; }

private:
	bool _waiting{false};
	bool _gave_up{false};
	hrt_abstime _since{0};      ///< [us] when the wait began
	hrt_abstime _idle_since{0}; ///< [us] when ceiling_perch was last letting go, or the wait began
};

} // namespace ceiling_perch_attached
