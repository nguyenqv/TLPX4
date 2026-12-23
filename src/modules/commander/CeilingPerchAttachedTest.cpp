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
