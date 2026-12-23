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
 * leaves a manual control loss and the sticks to it: it lets go first, and once
 * it reports the vehicle clear the commander acts as in any other flight.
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

} // namespace ceiling_perch_attached
