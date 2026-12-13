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

#include "CeilingPerchLogic.hpp"

using namespace ceiling_perch;

static constexpr float DT = 0.01f; // [s] module rate
static constexpr float CREEP = 0.10f; // [m/s]

TEST(CeilingPerchLogic, VerticalGapLevel)
{
	// level: the distance less the sensor-to-top height
	EXPECT_FLOAT_EQ(verticalGap(0.5f, 0.f, 0.f, 0.015f), 0.485f);
}

TEST(CeilingPerchLogic, VerticalGapTilted)
{
	// tilted 10 deg: a perpendicular reading of h / cos(tilt) gives the vertical gap back
	const float tilt = 10.f * static_cast<float>(M_PI) / 180.f;
	const float h = 0.3f;
	EXPECT_NEAR(verticalGap(h / std::cos(tilt), tilt, 0.f, 0.f), h, 1e-6f);
	EXPECT_NEAR(verticalGap(h / std::cos(tilt), 0.f, tilt, 0.f), h, 1e-6f);
}

TEST(CeilingPerchLogic, Ease)
{
	EXPECT_FLOAT_EQ(ease(-1.f), 0.f);
	EXPECT_FLOAT_EQ(ease(0.f), 0.f);
	EXPECT_NEAR(ease(0.5f), 0.5f, 1e-6f);
	EXPECT_FLOAT_EQ(ease(1.f), 1.f);
	EXPECT_FLOAT_EQ(ease(2.f), 1.f);
}

TEST(CeilingPerchLogic, ContactWhenSensorGoesQuietAndClimbStops)
{
	// creep up from 0.3 m, the sensor stops reading below 5 mm, the top touches at 0 and stops
	ContactDetector detector;
	float gap = 0.3f;
	float t = 0.f;
	float t_touch = NAN;
	float t_contact = NAN;

	while (t < 10.f) {
		const bool touching = gap <= 0.f;
		const float speed = touching ? 0.f : CREEP;

		if (touching && !std::isfinite(t_touch)) {
			t_touch = t;
		}

		if (detector.update(t, gap > 0.005f, gap, speed)) {
			t_contact = t;
			break;
		}

		gap = std::fmax(gap - CREEP * DT, 0.f);
		t += DT;
	}

	ASSERT_TRUE(std::isfinite(t_touch));
	ASSERT_TRUE(std::isfinite(t_contact));
	// called 0.2 s after the stop, not before the top touched
	EXPECT_GE(t_contact - t_touch, 0.2f);
	EXPECT_LT(t_contact - t_touch, 0.3f);
	EXPECT_LT(detector.lastValidGap(), 0.03f);
}

TEST(CeilingPerchLogic, NoContactWhileStillClimbing)
{
	// the sensor drops out near the ceiling but the vehicle keeps climbing: no contact
	ContactDetector detector;

	for (float t = 0.f; t < 0.5f; t += DT) {
		EXPECT_FALSE(detector.update(t, t < 0.1f, 0.02f, CREEP));
	}
}

TEST(CeilingPerchLogic, NoContactWhenStoppedFarBelow)
{
	// stopped 0.2 m below the ceiling with the sensor reading: not near, no contact
	ContactDetector detector;

	for (float t = 0.f; t < 2.f; t += DT) {
		EXPECT_FALSE(detector.update(t, true, 0.2f, 0.f));
	}
}

TEST(CeilingPerchLogic, ContactWhenStoppedNearWithReading)
{
	// stopped within 30 mm while the sensor still reads: contact after 0.3 s
	ContactDetector detector;
	float t_contact = NAN;

	for (float t = 0.f; t < 1.f; t += DT) {
		if (detector.update(t, true, 0.02f, 0.f)) {
			t_contact = t;
			break;
		}
	}

	ASSERT_TRUE(std::isfinite(t_contact));
	EXPECT_NEAR(t_contact, 0.31f, 0.015f);
}

TEST(CeilingPerchLogic, ResetForgetsTheLastGap)
{
	ContactDetector detector;
	detector.update(0.f, true, 0.01f, 0.f);
	detector.reset();
	EXPECT_FALSE(std::isfinite(detector.lastValidGap()));

	for (float t = 0.f; t < 1.f; t += DT) {
		EXPECT_FALSE(detector.update(t, false, 0.f, 0.f));
	}
}

TEST(CeilingPerchLogic, DetachNotWhileAttached)
{
	// on the ceiling: no reading, no motion
	DetachDetector detector;

	for (float t = 0.f; t < 10.f; t += DT) {
		EXPECT_FALSE(detector.update(t, false, 0.f, 0.f));
	}
}

TEST(CeilingPerchLogic, DetachWhenTheSensorReadsAGap)
{
	DetachDetector detector;
	EXPECT_FALSE(detector.update(0.f, true, 0.008f, 0.f)); // within the threshold: noise near the minimum range
	EXPECT_TRUE(detector.update(DT, true, 0.012f, 0.f));
}

TEST(CeilingPerchLogic, DetachWhenFallingLongEnough)
{
	// falling at 0.4 m/s with no reading: called after 0.1 s, not before
	DetachDetector detector;
	float t_detach = NAN;

	for (float t = 0.f; t < 1.f; t += DT) {
		if (detector.update(t, false, 0.f, 0.4f)) {
			t_detach = t;
			break;
		}
	}

	ASSERT_TRUE(std::isfinite(t_detach));
	EXPECT_NEAR(t_detach, 0.1f, 0.015f);
}

TEST(CeilingPerchLogic, NoDetachOnABriefDownwardBlip)
{
	// a 50 ms downward spike in the speed estimate is not a fall
	DetachDetector detector;

	for (float t = 0.f; t < 1.f; t += DT) {
		const float speed = (t > 0.5f && t < 0.55f) ? 0.5f : 0.f;
		EXPECT_FALSE(detector.update(t, false, 0.f, speed));
	}
}

TEST(CeilingPerchLogic, ContactWhenTheGapReadsZero)
{
	// a sensor that reads down to contact (minimum range below its height under the top):
	// the gap goes to zero, the climb stops, contact 0.1 s later
	ContactDetector detector;
	float gap = 0.05f;
	float t = 0.f;
	float t_touch = NAN;
	float t_contact = NAN;

	while (t < 5.f) {
		const bool touching = gap <= 0.f;

		if (touching && !std::isfinite(t_touch)) {
			t_touch = t;
		}

		if (detector.update(t, true, gap, touching ? 0.f : CREEP)) {
			t_contact = t;
			break;
		}

		gap = std::fmax(gap - CREEP * DT, 0.f);
		t += DT;
	}

	ASSERT_TRUE(std::isfinite(t_contact));
	EXPECT_GT(t_contact - t_touch, 0.1f);
	EXPECT_LT(t_contact - t_touch, 0.13f);
}

TEST(CeilingPerchLogic, NoDetachWhileAttachedAndReading)
{
	// attached with a sensor that reads: about zero gap with noise, no motion
	DetachDetector detector;

	for (float t = 0.f; t < 10.f; t += DT) {
		const float noise = 0.002f * std::sin(37.f * t);
		EXPECT_FALSE(detector.update(t, true, noise, 0.f));
	}
}

TEST(CeilingPerchLogic, WiderDetachGapWhileRecovering)
{
	// a 15 mm gap is a detachment normally, not while a top-up pulls the vehicle back (25 mm then)
	DetachDetector detector;
	detector.setDetachGap(0.025f);
	EXPECT_FALSE(detector.update(0.f, true, 0.015f, -0.1f));
	EXPECT_TRUE(detector.update(DT, true, 0.03f, 0.f));
	detector.setDetachGap(0.01f);
	EXPECT_TRUE(detector.update(2 * DT, true, 0.015f, 0.f));
}

TEST(CeilingPerchLogic, SealHoldsAtTheTarget)
{
	// sealed and held at the target, with a little speed noise: no leak
	SealMonitor monitor;
	bool leak = false;

	for (int i = 0; i < 500; i++) {
		const float noise = 0.005f * std::sin(0.7f * static_cast<float>(i));
		leak = leak || monitor.update(i * DT, 0.85f + noise, 0.85f);
	}

	EXPECT_FALSE(leak);
}

TEST(CeilingPerchLogic, SealLeakWhenTheSpeedDrops)
{
	// the gap opens at 1 s: the rotors slow 3 % below the target within a step; called after 20 ms
	SealMonitor monitor;
	float t_leak = NAN;

	for (int i = 0; i < 200; i++) {
		const float t = i * DT;
		const float speed = (t < 1.f) ? 0.85f : 0.85f * 0.97f;

		if (monitor.update(t, speed, 0.85f) && !std::isfinite(t_leak)) {
			t_leak = t;
		}
	}

	ASSERT_TRUE(std::isfinite(t_leak));
	EXPECT_NEAR(t_leak, 1.025f, 0.006f); // 20 ms after the drop, within a step
	EXPECT_NEAR(monitor.shortfall(), 0.85f * 0.03f, 1e-5f);
}

TEST(CeilingPerchLogic, SealNoLeakOnABriefDip)
{
	// a single 10 ms dip is shorter than the leak time
	SealMonitor monitor;
	bool leak = false;

	for (int i = 0; i < 200; i++) {
		const float speed = (i == 100) ? 0.80f : 0.85f;
		leak = leak || monitor.update(i * DT, speed, 0.85f);
	}

	EXPECT_FALSE(leak);
}

TEST(CeilingPerchLogic, SealSpeedAboveTheTargetIsNoLeak)
{
	// after a top-up, or while the target eases down, the rotors turn faster than the target
	SealMonitor monitor;
	bool leak = false;

	for (int i = 0; i < 200; i++) {
		leak = leak || monitor.update(i * DT, 0.95f, 0.85f);
	}

	EXPECT_FALSE(leak);
}

TEST(CeilingPerchLogic, SealLeakOnFixedThrustFromTheAverage)
{
	// no target: the slow average of the speed is the reference; a slow sag (battery) is followed,
	// a sudden 4 % drop is a leak
	SealMonitor monitor;
	bool leak_before = false;
	float t_leak = NAN;

	for (int i = 0; i < 1000; i++) {
		const float t = i * DT;
		const float sag = 0.80f - 0.002f * t; // 0.2 % a second
		const float speed = (t < 8.f) ? sag : 0.96f * sag;
		const bool leak = monitor.update(t, speed, NAN);

		if (t < 8.f) {
			leak_before = leak_before || leak;

		} else if (leak && !std::isfinite(t_leak)) {
			t_leak = t;
		}
	}

	EXPECT_FALSE(leak_before);
	ASSERT_TRUE(std::isfinite(t_leak));
	EXPECT_LT(t_leak, 8.05f);
}

TEST(CeilingPerchLogic, SealOffWithoutSpeedOrWithZeroDrop)
{
	SealMonitor monitor;
	bool leak = false;

	for (int i = 0; i < 100; i++) {
		leak = leak || monitor.update(i * DT, NAN, 0.85f);
	}

	EXPECT_FALSE(leak);
	EXPECT_FALSE(std::isfinite(monitor.shortfall()));

	monitor.setDrop(0.f);

	for (int i = 100; i < 200; i++) {
		leak = leak || monitor.update(i * DT, 0.5f, 0.85f);
	}

	EXPECT_FALSE(leak);
}

TEST(CeilingPerchLogic, ProbeFindsTheLeakAndHoldsAMarginAbove)
{
	// settle 3 s at 0.85, lower at 0.005/s; the seal leaks below 0.76: hold 0.80
	SpeedProbe probe;
	probe.start(0.f, true, 0.04f, 0.6f);
	float target = 0.85f;
	float t_found = NAN;

	for (int i = 1; i < 6000; i++) {
		const float t = i * DT;
		const bool leak = probe.probing() && (target < 0.76f);
		target = probe.update(t, target, leak);

		if ((probe.state() == SpeedProbe::State::Done) && !std::isfinite(t_found)) {
			t_found = t;
		}

		if (t < 3.f) {
			EXPECT_FLOAT_EQ(target, 0.85f);
		}
	}

	ASSERT_TRUE(std::isfinite(t_found));
	EXPECT_NEAR(t_found, 3.f + (0.85f - 0.76f) / 0.005f, 0.05f);
	EXPECT_NEAR(probe.found(), 0.76f, 0.001f);
	EXPECT_NEAR(target, 0.80f, 0.001f);
}

TEST(CeilingPerchLogic, ProbeStopsAtTheFloor)
{
	SpeedProbe probe;
	probe.start(0.f, true, 0.04f, 0.7f);
	float target = 0.85f;

	for (int i = 1; i < 10000; i++) {
		target = probe.update(i * DT, target, false);
	}

	EXPECT_EQ(probe.state(), SpeedProbe::State::Done);
	EXPECT_FLOAT_EQ(target, 0.7f);
	EXPECT_FALSE(std::isfinite(probe.found()));
}

TEST(CeilingPerchLogic, ProbeOffLeavesTheTarget)
{
	SpeedProbe probe;
	probe.start(0.f, false, 0.04f, 0.6f);
	float target = 0.85f;

	for (int i = 1; i < 2000; i++) {
		target = probe.update(i * DT, target, i == 1500);
	}

	EXPECT_EQ(probe.state(), SpeedProbe::State::Off);
	EXPECT_FLOAT_EQ(target, 0.85f);
}

TEST(CeilingPerchLogic, ProbeIgnoresALeakWhileSettling)
{
	// a leak in the first seconds (the snap settling) is the top-up's business, not the probe's
	SpeedProbe probe;
	probe.start(0.f, true, 0.04f, 0.6f);
	float target = 0.85f;
	target = probe.update(1.f, target, true);
	EXPECT_EQ(probe.state(), SpeedProbe::State::Settling);
	EXPECT_FLOAT_EQ(target, 0.85f);
}
