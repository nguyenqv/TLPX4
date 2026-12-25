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

#include <gtest/gtest.h>

#include "CeilingPerchAttached.hpp"

// to run: make tests TESTFILTER=CeilingPerchAttached

using namespace time_literals;

static constexpr uint8_t OFFBOARD = vehicle_status_s::NAVIGATION_STATE_OFFBOARD;

TEST(CeilingPerchAttached, AttachedFreshArmedOffboard)
{
	EXPECT_TRUE(ceiling_perch_attached::inOffboard(true, 10_s, 10_s + 10_ms, true, OFFBOARD));
}

TEST(CeilingPerchAttached, NotAttached)
{
	// in the climb, in the catch once clear, landing, done
	EXPECT_FALSE(ceiling_perch_attached::inOffboard(false, 10_s, 10_s + 10_ms, true, OFFBOARD));
}

TEST(CeilingPerchAttached, StaleStatus)
{
	// ceiling_perch stopped publishing (stopped, hung) while its last status said attached
	EXPECT_TRUE(ceiling_perch_attached::inOffboard(true, 10_s, 10_s + 499_ms, true, OFFBOARD));
	EXPECT_FALSE(ceiling_perch_attached::inOffboard(true, 10_s, 10_s + 500_ms, true, OFFBOARD));
	EXPECT_FALSE(ceiling_perch_attached::inOffboard(true, 10_s, 600_s, true, OFFBOARD));

	// never published
	EXPECT_FALSE(ceiling_perch_attached::inOffboard(true, 0, 100_ms, true, OFFBOARD));
}

TEST(CeilingPerchAttached, StatusNewerThanNow)
{
	// published between the reading of the clock and of the status: fresh, not an unsigned difference wrapped
	EXPECT_TRUE(ceiling_perch_attached::inOffboard(true, 10_s + 2_ms, 10_s, true, OFFBOARD));
}

TEST(CeilingPerchAttached, OnlyArmedInOffboard)
{
	EXPECT_FALSE(ceiling_perch_attached::inOffboard(true, 10_s, 10_s + 10_ms, false, OFFBOARD));

	// any other mode, a failsafe's included: the vehicle is no longer ceiling_perch's
	for (uint8_t nav_state = 0; nav_state < vehicle_status_s::NAVIGATION_STATE_MAX; nav_state++) {
		EXPECT_EQ(ceiling_perch_attached::inOffboard(true, 10_s, 10_s + 10_ms, true, nav_state), nav_state == OFFBOARD);
	}
}

static constexpr uint8_t POSCTL = vehicle_status_s::NAVIGATION_STATE_POSCTL;
static constexpr uint8_t LAND = vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
using ceiling_perch_attached::MODE_WAIT_IDLE_MAX;
using ceiling_perch_attached::MODE_WAIT_MAX;

TEST(CeilingPerchAttached, ModeWaitsWhileAttached)
{
	ceiling_perch_attached::ModeWait wait;

	// perching in offboard mode: nothing to wait for
	EXPECT_EQ(wait.update(true, false, false, OFFBOARD, 10_s), OFFBOARD);
	EXPECT_FALSE(wait.waiting());

	// Position mode asked for on the ceiling: offboard mode stays while ceiling_perch lets go
	for (hrt_abstime t = 10_s + 10_ms; t < 11_s; t += 10_ms) {
		EXPECT_EQ(wait.update(true, true, false, POSCTL, t), OFFBOARD);
		EXPECT_TRUE(wait.waiting());
		EXPECT_FALSE(wait.gaveUp());
	}

	// reported clear: the mode is taken, and the wait is over
	EXPECT_EQ(wait.update(false, true, false, POSCTL, 11_s), POSCTL);
	EXPECT_FALSE(wait.waiting());
	EXPECT_FALSE(wait.gaveUp());
}

TEST(CeilingPerchAttached, ModeNotAttachedIsTakenAtOnce)
{
	// in the climb, in the catch once clear, or without ceiling_perch at all
	ceiling_perch_attached::ModeWait wait;

	for (uint8_t nav_state = 0; nav_state < vehicle_status_s::NAVIGATION_STATE_MAX; nav_state++) {
		EXPECT_EQ(wait.update(false, false, false, nav_state, 10_s), nav_state);
		EXPECT_FALSE(wait.waiting());
	}
}

TEST(CeilingPerchAttached, FailsafeModeDoesNotWait)
{
	// a failsafe's landing on the ceiling is taken as before, also while a mode the user asked for waits
	ceiling_perch_attached::ModeWait wait;
	EXPECT_EQ(wait.update(true, false, true, LAND, 10_s), LAND);
	EXPECT_FALSE(wait.waiting());

	EXPECT_EQ(wait.update(true, false, false, POSCTL, 10_s + 10_ms), OFFBOARD);
	EXPECT_EQ(wait.update(true, false, true, LAND, 10_s + 20_ms), LAND);
	EXPECT_FALSE(wait.waiting());
}

TEST(CeilingPerchAttached, ModeWaitRunsOutOnAnIdleCeilingPerch)
{
	// ceiling_perch goes on reporting the vehicle attached and does not let go
	ceiling_perch_attached::ModeWait wait;
	const hrt_abstime start = 10_s;
	EXPECT_EQ(wait.update(true, false, false, POSCTL, start), OFFBOARD);
	EXPECT_EQ(wait.update(true, false, false, POSCTL, start + MODE_WAIT_IDLE_MAX - 10_ms), OFFBOARD);
	EXPECT_FALSE(wait.gaveUp());

	EXPECT_EQ(wait.update(true, false, false, POSCTL, start + MODE_WAIT_IDLE_MAX), POSCTL);
	EXPECT_TRUE(wait.gaveUp());

	// in the mode now, so no longer attached in offboard mode: over
	EXPECT_EQ(wait.update(false, false, false, POSCTL, start + MODE_WAIT_IDLE_MAX + 10_ms), POSCTL);
	EXPECT_FALSE(wait.gaveUp());
	EXPECT_FALSE(wait.waiting());
}

TEST(CeilingPerchAttached, ModeWaitDoesNotRunOutInARelease)
{
	// A release that does not let go (0.7 s), back on the ceiling for the 5 s before the next, which does: the mode
	// is not taken in the middle of that second release, 5.7 s to 6.7 s after it was asked for.
	ceiling_perch_attached::ModeWait wait;
	const hrt_abstime start = 10_s;

	for (hrt_abstime t = start; t < start + 7_s; t += 10_ms) {
		const hrt_abstime since = t - start;
		const bool letting_go = (since < 700_ms) || (since >= 5700_ms);
		EXPECT_EQ(wait.update(true, letting_go, false, POSCTL, t), OFFBOARD) << since;
	}

	EXPECT_EQ(wait.update(false, true, false, POSCTL, start + 7_s), POSCTL);
	EXPECT_FALSE(wait.gaveUp());
}

TEST(CeilingPerchAttached, ModeWaitRunsOutInTheEnd)
{
	// ceiling_perch letting go without end, the vehicle never reported clear: the mode all the same
	ceiling_perch_attached::ModeWait wait;
	const hrt_abstime start = 10_s;

	for (hrt_abstime t = start; t < start + MODE_WAIT_MAX; t += 10_ms) {
		ASSERT_EQ(wait.update(true, true, false, POSCTL, t), OFFBOARD);
	}

	EXPECT_EQ(wait.update(true, true, false, POSCTL, start + MODE_WAIT_MAX), POSCTL);
	EXPECT_TRUE(wait.gaveUp());
}

TEST(CeilingPerchAttached, ModeWaitStartsAfreshEachTime)
{
	// asked for, taken back (offboard mode again), asked for again later: the full wait again
	ceiling_perch_attached::ModeWait wait;
	EXPECT_EQ(wait.update(true, false, false, POSCTL, 10_s), OFFBOARD);
	EXPECT_EQ(wait.update(true, false, false, OFFBOARD, 13_s), OFFBOARD);
	EXPECT_FALSE(wait.waiting());

	EXPECT_EQ(wait.update(true, false, false, LAND, 15_s), OFFBOARD);
	EXPECT_EQ(wait.update(true, false, false, LAND, 15_s + MODE_WAIT_IDLE_MAX - 10_ms), OFFBOARD);
	EXPECT_EQ(wait.update(true, false, false, LAND, 15_s + MODE_WAIT_IDLE_MAX), LAND);
}

TEST(CeilingPerchAttached, AFailsafesModeIsTakenWithOffboardTheUsersMode)
{
	using ceiling_perch_attached::failsafeTakesVehicle;
	EXPECT_TRUE(failsafeTakesVehicle(true, OFFBOARD));
	EXPECT_FALSE(failsafeTakesVehicle(false, OFFBOARD));

	// With a mode asked for, what the state machine selects is the mode it can give for it (Altitude for a Position
	// that cannot run: a fallback action, above Warn, never deferred), or a failsafe that came while the vehicle is
	// being let go for that mode already: both wait with it.
	for (uint8_t nav_state = 0; nav_state < vehicle_status_s::NAVIGATION_STATE_MAX; nav_state++) {
		if (nav_state != OFFBOARD) {
			EXPECT_FALSE(failsafeTakesVehicle(true, nav_state));
			EXPECT_FALSE(failsafeTakesVehicle(false, nav_state));
		}
	}

	// and so the wait holds offboard mode for it
	ceiling_perch_attached::ModeWait wait;
	const uint8_t altctl = vehicle_status_s::NAVIGATION_STATE_ALTCTL;
	EXPECT_EQ(wait.update(true, false, failsafeTakesVehicle(true, POSCTL), altctl, 10_s), OFFBOARD);
	EXPECT_EQ(wait.update(false, true, failsafeTakesVehicle(true, POSCTL), altctl, 11_s), altctl);
}
