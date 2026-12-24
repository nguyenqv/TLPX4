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

namespace
{
// The approach with a sensor that reads nothing closer than blind_gap, a reading every period, the suction pulling
// the vehicle on at 0.2 m/s over the last centimetres: the time from the stop to the contact call, NaN without one.
float contactAfterBlindApproach(ContactDetector &detector, float blind_gap, float period)
{
	float gap = 0.3f;
	float gap_read = NAN;
	float t_read = -1.f;
	float t_touch = NAN;

	for (float t = 0.f; t < 10.f; t += DT) {
		const bool touching = gap <= 0.f;
		const float speed = touching ? 0.f : ((gap < 0.05f) ? 0.2f : CREEP);

		if (touching && !std::isfinite(t_touch)) {
			t_touch = t;
		}

		if (t - t_read >= period) {
			t_read = t;
			gap_read = (gap > blind_gap) ? gap : NAN;
		}

		if (detector.update(t, std::isfinite(gap_read), gap_read, speed)) {
			return t - t_touch;
		}

		gap = std::fmax(gap - speed * DT, 0.f);
	}

	return NAN;
}
} // namespace

TEST(CeilingPerchLogic, ContactWithASensorBlindTheLastOfTheWay)
{
	// a VL53L1X 15 mm under the top: nothing closer than 40 mm, a 25 mm gap, a reading every 37 ms. The vehicle
	// crosses 7 mm between two readings, so the last one is anywhere from 25 to 32 mm out.
	ContactDetector detector;
	detector.setBlindGap(0.025f);
	const float after = contactAfterBlindApproach(detector, 0.025f, 0.037f);
	ASSERT_TRUE(std::isfinite(after));
	EXPECT_GE(after, 0.2f);
	EXPECT_LT(after, 0.35f);
	EXPECT_GT(detector.lastValidGap(), 0.025f);
}

TEST(CeilingPerchLogic, NoContactWhenTheBlindGapIsNotKnown)
{
	// regression: the same approach read as a sensor that sees to contact. The last reading, over 30 mm out, is
	// not near, the contact is never called, and the creep ran into its timeout pressed on the ceiling (flown).
	ContactDetector detector;
	EXPECT_FALSE(std::isfinite(contactAfterBlindApproach(detector, 0.032f, 0.037f)));

	// told of it, the contact is called
	ContactDetector told;
	told.setBlindGap(0.032f);
	EXPECT_TRUE(std::isfinite(contactAfterBlindApproach(told, 0.032f, 0.037f)));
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

// ---------------------------------------------------------------------------------------------------------------
// The hold on the ceiling, against a small model of the vehicle under a ceiling

namespace
{
constexpr float CONTACT_THRUST = 1.2f; // [hover fractions]
constexpr float BUMP = 0.3f;           // [weights] downward push of a bump
constexpr float BUMP_TIME = 0.05f;     // [s]

// A vehicle under a flat ceiling, forces in units of its weight: thrust (hover fractions, through a motor lag),
// a suction that pulls it up near the ceiling, and the ceiling's contact. Rotor speed in fractions of the hover
// speed: thrust goes with its square, and sealed the rotors turn faster on the same thrust (unloaded).
struct CeilingPlant {
	float suction{0.55f};         // [weights] sealed: holds on any thrust above 0.45
	float suction_decay{0.003f};  // [m] gap over which the suction falls by e
	float unload{1.2f};           // rotor speed sealed over that in free air, on the same thrust
	float unload_decay{0.001f};   // [m]
	float motor_time{0.03f};      // [s]
	float gap{0.f};               // [m]
	float down_speed{0.f};        // [m/s]
	float thrust{1.f};            // thrust the rotors give, after the motor lag [hover fractions]
	float rotor_speed{1.2f};      // [fraction of the hover speed]

	void step(float dt, float thrust_command, float push = 0.f)
	{
		thrust += (thrust_command - thrust) * dt / (motor_time + dt);
		const float pull = suction * std::exp(-gap / suction_decay);
		float accel = GRAVITY * (1.f + push - thrust - pull); // down positive

		if ((gap <= 0.f) && (accel <= 0.f) && (down_speed <= 0.f)) { // pressed on the ceiling
			accel = 0.f;
			down_speed = 0.f;
		}

		down_speed += accel * dt;
		gap += down_speed * dt;

		if (gap < 0.f) {
			gap = 0.f;
			down_speed = (down_speed < 0.f) ? 0.f : down_speed;
		}

		rotor_speed = std::sqrt(thrust > 0.f ? thrust : 0.f) * (1.f + (unload - 1.f) * std::exp(-gap / unload_decay));
	}
};

struct HoldRun {
	PerchHold hold{};
	CeilingPlant plant{};
	float t{0.f};
	float thrust{NAN};
	int detached{0};
	int speed_lost_events{0};

	void start(const PerchHold::Config &config)
	{
		// contact: the creep pressed the top on with more than hover thrust, the rotors already unloaded
		plant.step(DT, CONTACT_THRUST);
		hold.start(config, CONTACT_THRUST, plant.rotor_speed);
	}

	float blind_gap{0.f}; // [m] the upward sensor reads nothing closer (a VL53L1X: 0.025 with 15 mm under the top)

	void run(float until, float push = 0.f, bool telemetry = true)
	{
		while (t < until) {
			PerchHold::Input in{};
			in.time = t;
			in.speed = telemetry ? plant.rotor_speed : NAN;
			in.thrust = plant.thrust;
			in.gap_valid = (blind_gap <= 0.f) || (plant.gap > blind_gap);
			in.gap = in.gap_valid ? plant.gap : NAN;
			in.down_speed_valid = true;
			in.down_speed = plant.down_speed;
			thrust = hold.update(in);
			detached += (hold.events() & PerchHold::EVENT_DETACHED) ? 1 : 0;
			speed_lost_events += (hold.events() & PerchHold::EVENT_SPEED_LOST) ? 1 : 0;
			plant.step(DT, thrust, push);
			t += DT;
		}
	}
};

PerchHold::Config speedHold(float target = 0.85f)
{
	PerchHold::Config config{};
	config.hold = 0.8f;
	config.speed_target = target;
	return config;
}
} // namespace

TEST(CeilingPerchLogic, HoldSettlesOnTheSpeedTarget)
{
	HoldRun run;
	run.start(speedHold());
	run.run(15.f);
	EXPECT_NEAR(run.plant.rotor_speed, 0.85f, 0.005f);
	// sealed the rotors turn 1.2 times as fast: (0.85 / 1.2)^2 of hover holds that speed
	EXPECT_NEAR(run.thrust, 0.85f * 0.85f / 1.44f, 0.01f);
	EXPECT_EQ(run.hold.topups(), 0);
	EXPECT_EQ(run.hold.sealLeaks(), 0);
	EXPECT_EQ(run.detached, 0);
	EXPECT_LT(run.plant.gap, 0.0005f);
	EXPECT_NEAR(run.hold.unload(), 1.2f, 0.05f);
}

TEST(CeilingPerchLogic, HoldEndsATopUpWithoutAGapReading)
{
	// regression: a sensor blind closer than 25 mm never showed the gap closed, and the top-up's thrust (over
	// hover) stayed on for the rest of the perch (flown). The rotors' speed shows the seal back.
	HoldRun run;
	run.blind_gap = 0.025f;
	run.start(speedHold());
	run.run(8.f);
	run.run(8.f + BUMP_TIME, BUMP);
	run.run(60.f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.detached, 0);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_LT(run.plant.gap, 0.0005f);
	EXPECT_NEAR(run.plant.rotor_speed, 0.87f, 0.005f);
}

TEST(CeilingPerchLogic, HoldEndsATopUpWithNeitherGapNorSpeed)
{
	// no reading and no ESC telemetry: the top-up ends after 2 s, and the fixed thrust holds a step higher
	HoldRun run;
	run.blind_gap = 0.025f;
	PerchHold::Config config{};
	config.hold = 0.8f;
	config.speed_target = NAN;
	run.start(config);
	run.run(8.f, 0.f, false);
	run.run(8.f + BUMP_TIME, 2.f * BUMP, false); // the hold thrust leaves more margin: a harder bump
	run.run(8.f + BUMP_TIME + 1.f, 0.f, false);
	EXPECT_TRUE(run.hold.topupActive());
	run.run(60.f, 0.f, false);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.detached, 0);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_LT(run.plant.gap, 0.0005f);
	EXPECT_NEAR(run.thrust, 0.8f + PerchHold::TOPUP_STEP_THRUST, 0.01f);
}

TEST(CeilingPerchLogic, HoldTopsUpOnceAfterABump)
{
	HoldRun run;
	run.start(speedHold());
	run.run(8.f);
	run.run(8.f + BUMP_TIME, BUMP); // a bump pulls the top off the ceiling
	EXPECT_GT(run.plant.gap, 0.001f);
	run.run(60.f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_LE(run.hold.sealLeaks(), 1); // the leak the bump caused, if the rotors saw it first
	EXPECT_EQ(run.detached, 0);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_LT(run.plant.gap, 0.0005f);
	// the hold was raised by one step
	EXPECT_NEAR(run.hold.speedTarget(), 0.85f + PerchHold::TOPUP_STEP, 1e-5f);
	EXPECT_NEAR(run.plant.rotor_speed, 0.87f, 0.005f);
}

TEST(CeilingPerchLogic, HoldTopsUpUntilTheSpeedHolds)
{
	// the seal weakens (a rougher patch of ceiling) below what the held speed needs: it leaks, and each top-up
	// raises the held speed until it holds. Regression: when a top-up ended the loop resumed where it was, its
	// proportional term on the rotors' speed from the top-up kicked the thrust down, and the seal leaked again
	// while the seal monitor waited (top-ups followed each other, 317 in one flight; here the vehicle falls off)
	HoldRun run;
	run.start(speedHold());
	run.run(5.f);
	run.plant.suction = 0.45f; // holds above 0.55 of hover: 1.2 sqrt(0.55) = 0.89 of the hover speed
	run.run(60.f);
	EXPECT_EQ(run.detached, 0);
	EXPECT_GE(run.hold.topups(), 1);
	EXPECT_LE(run.hold.topups(), 4);
	EXPECT_GE(run.hold.speedTarget(), 0.89f);
	EXPECT_LT(run.plant.gap, 0.0005f);
}

TEST(CeilingPerchLogic, HoldKeepsTheLastThrustWhenTelemetryIsLost)
{
	// regression: losing ESC telemetry stepped the thrust to the feed-forward, dropping the loop's correction
	HoldRun run;
	run.start(speedHold());
	run.run(10.f);
	const float settled = run.thrust;
	ASSERT_GT(std::fabs(settled - 0.8f), 0.1f); // the loop's correction is large
	run.run(20.f, 0.f, false);
	EXPECT_FLOAT_EQ(run.thrust, settled);
	EXPECT_EQ(run.speed_lost_events, 1);
	EXPECT_TRUE(run.hold.speedLost());
	EXPECT_EQ(run.detached, 0);
	// and back on the loop once it returns
	run.run(30.f);
	EXPECT_FALSE(run.hold.speedLost());
	EXPECT_NEAR(run.plant.rotor_speed, 0.85f, 0.005f);
}

TEST(CeilingPerchLogic, HoldOpenLoopWithoutTelemetry)
{
	// no ESC telemetry from contact: from the thrust at contact to the hold thrust, and each top-up adds a step
	HoldRun run;
	PerchHold::Config config = speedHold();
	config.speed_target = NAN;
	run.start(config);
	run.run(5.f, 0.f, false);
	EXPECT_FALSE(run.hold.closedLoop());
	EXPECT_FLOAT_EQ(run.thrust, 0.8f);
	run.run(5.f + BUMP_TIME, 2.f * BUMP, false); // the hold thrust leaves more margin: a harder bump
	run.run(15.f, 0.f, false);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_FLOAT_EQ(run.thrust, 0.8f + PerchHold::TOPUP_STEP_THRUST);
	EXPECT_EQ(run.speed_lost_events, 0);
}

TEST(CeilingPerchLogic, HoldDoesNotProbeWithoutTheRotorsShowingTheSeal)
{
	// rotors that turn no faster sealed than in free air (the real motors may: only a bench test tells) give the
	// probe nothing to stop on. It does not run, and the hold stays where it was set.
	HoldRun run;
	run.plant.unload = 1.f;
	PerchHold::Config config = speedHold();
	config.probe = true;
	run.start(config);
	int refused = 0;

	while (run.t < 40.f) {
		run.run(run.t + DT);
		refused += (run.hold.events() & PerchHold::EVENT_PROBE_REFUSED) ? 1 : 0;
	}

	EXPECT_EQ(refused, 1);
	EXPECT_EQ(run.hold.probeState(), SpeedProbe::State::Off);
	EXPECT_NEAR(run.hold.speedTarget(), 0.85f, 1e-5f);
	EXPECT_NEAR(run.hold.unload(), 1.f, 0.03f);
	EXPECT_EQ(run.hold.topups(), 0);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldProbesWhenTheRotorsShowTheSeal)
{
	// 1.2 times as fast sealed: the probe runs, finds the leak and holds a margin above it
	HoldRun run;
	PerchHold::Config config = speedHold();
	config.probe = true;
	run.start(config);
	run.run(120.f);
	EXPECT_EQ(run.hold.probeState(), SpeedProbe::State::Done);
	EXPECT_LT(run.hold.speedTarget(), 0.85f);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldProbeWaitsDuringATopUp)
{
	// regression: the probe kept lowering the held speed while a top-up overrode the thrust
	PerchHold hold;
	PerchHold::Config config = speedHold();
	config.probe = true;
	hold.start(config, 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;
	in.thrust = 0.5f; // sealed: 1.2 times as fast as free air would take on this thrust

	for (in.time = 0.f; in.time < 6.f; in.time += DT) {
		hold.update(in);
	}

	ASSERT_EQ(hold.probeState(), SpeedProbe::State::Probing);
	// the gap opens and stays open (a sensor that cannot read the seal, say): one top-up, which never ends
	in.gap = 0.006f;

	for (; in.time < 6.2f; in.time += DT) {
		hold.update(in);
	}

	ASSERT_TRUE(hold.topupActive());
	ASSERT_EQ(hold.probeState(), SpeedProbe::State::Done); // the top-up was the probe's leak
	const float target = hold.speedTarget();

	for (; in.time < 30.f; in.time += DT) {
		hold.update(in);
	}

	EXPECT_FLOAT_EQ(hold.speedTarget(), target);
}

TEST(CeilingPerchLogic, HoldProbePausedWhileTopUpThenResumes)
{
	PerchHold hold;
	PerchHold::Config config = speedHold();
	config.probe = true;
	hold.start(config, 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;
	in.thrust = 0.5f; // sealed: 1.2 times as fast as free air would take on this thrust

	for (in.time = 0.f; in.time < 2.5f; in.time += DT) { // still settling
		hold.update(in);
	}

	// a top-up while the probe settles: the held speed rises a step, and the probe has not started
	in.gap = 0.006f;

	for (; in.time < 2.7f; in.time += DT) {
		hold.update(in);
	}

	ASSERT_TRUE(hold.topupActive());
	in.gap = 0.f;

	for (; hold.topupActive() && (in.time < 3.5f); in.time += DT) {
		hold.update(in);
	}

	ASSERT_FALSE(hold.topupActive());
	EXPECT_NEAR(hold.speedTarget(), 0.87f, 0.001f);
	// then lowers at its rate (0.005 a second), without a jump for the time the top-up took
	const float before = hold.speedTarget();
	const float from = in.time;

	for (; in.time < 5.f; in.time += DT) {
		hold.update(in);
	}

	EXPECT_EQ(hold.probeState(), SpeedProbe::State::Probing);
	EXPECT_GE(hold.speedTarget(), before - 0.005f * (in.time - from) - 1e-4f);
	EXPECT_LT(hold.speedTarget(), before);
}

TEST(CeilingPerchLogic, HoldDetachesOnAGap)
{
	PerchHold hold;
	hold.start(speedHold(), 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;
	bool detached = false;

	for (in.time = 0.f; in.time < 5.f; in.time += DT) {
		in.gap = (in.time > 4.f) ? 0.015f : 0.f;
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_TRUE(detached);
}

TEST(CeilingPerchLogic, HoldDownSpeedNeedsValidity)
{
	PerchHold hold;
	hold.start(speedHold(), 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;

	// an invalid estimate reading 1 m/s down: no top-up, no detachment
	in.down_speed_valid = false;
	in.down_speed = 1.f;
	bool detached = false;

	for (in.time = 0.f; in.time < 3.f; in.time += DT) {
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_EQ(hold.topups(), 0);
	EXPECT_FALSE(detached);

	// valid: one sample above 0.1 m/s down tops up at once (a late top-up loses the seal)
	in.down_speed_valid = true;
	in.down_speed = 0.15f;
	hold.update(in);
	EXPECT_EQ(hold.topups(), 1);

	// but a detachment needs the fall to last 0.1 s
	in.down_speed = 0.5f;

	for (in.time += DT; in.time < 3.05f; in.time += DT) {
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_FALSE(detached);
}

TEST(CeilingPerchLogic, HoldResumesFromTheReleaseThrust)
{
	HoldRun run;
	run.plant.suction = 0.8f; // holds on any thrust above 0.2: a release at 0.3 does not let go
	run.start(speedHold());
	run.run(10.f);
	const float settled = run.thrust;
	// a release that did not let go ended on 0.3 of hover
	run.hold.resume(run.t, 0.3f);
	run.run(run.t + DT);
	EXPECT_LT(run.thrust, 0.35f);
	run.run(run.t + 2.f);
	EXPECT_NEAR(run.thrust, settled, 0.02f);
	EXPECT_EQ(run.detached, 0);
}

// ---------------------------------------------------------------------------------------------------------------
// The release

namespace
{
// a release from 0.59 of hover, stepping down by 0.1 to 0.3
Release::Config releaseConfig()
{
	Release::Config config{};
	config.thrust = 0.59f;
	return config;
}

Release::State releaseUntil(Release &release, float &t, float until, bool sensor_alive, bool gap_valid, float gap,
			    bool speed_valid, float down_speed)
{
	Release::State state = release.state();

	for (; (t < until) && (state == Release::State::Releasing); t += DT) {
		state = release.update(t, sensor_alive, gap_valid, gap, speed_valid, down_speed);
	}

	return state;
}
} // namespace

TEST(CeilingPerchLogic, ReleaseLetsGoOnTheGap)
{
	Release release;
	release.start(releaseConfig(), 0.f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 0.1f, true, true, 0.f, true, 0.f), Release::State::Releasing);
	// the gap opens at 0.1 s: let go, the brake after the release's least time
	EXPECT_EQ(releaseUntil(release, t, 0.19f, true, true, 0.012f, true, 0.f), Release::State::Releasing);
	EXPECT_EQ(releaseUntil(release, t, 1.f, true, true, 0.012f, true, 0.f), Release::State::LetGo);
	EXPECT_NEAR(t, 0.2f, 1.5f * DT);
	EXPECT_FLOAT_EQ(release.thrust(), 0.59f);
	EXPECT_FALSE(release.timed());
}

TEST(CeilingPerchLogic, ReleaseLetsGoOnTheFallNotOnTheBias)
{
	// the estimate reads 0.5 m/s down while attached: that is its bias, not a fall
	Release release;
	release.start(releaseConfig(), 0.5f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 0.29f, true, false, NAN, true, 0.5f), Release::State::Releasing);
	// falling: 0.15 m/s gained
	EXPECT_EQ(releaseUntil(release, t, 1.f, true, false, NAN, true, 0.65f), Release::State::LetGo);
	EXPECT_NEAR(t, 0.29f + 0.05f, 2.f * DT);
}

TEST(CeilingPerchLogic, ReleaseStepsDownThenGivesUp)
{
	// regression: the release and brake ran for fixed times and assumed the vehicle had let go
	Release release;
	release.start(releaseConfig(), 0.f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 0.3f, true, true, 0.f, true, 0.f), Release::State::Releasing);
	EXPECT_FLOAT_EQ(release.thrust(), 0.59f);
	releaseUntil(release, t, 0.4f, true, true, 0.f, true, 0.f);
	EXPECT_NEAR(release.thrust(), 0.49f, 1e-5f);
	releaseUntil(release, t, 0.6f, true, true, 0.f, true, 0.f);
	EXPECT_NEAR(release.thrust(), 0.39f, 1e-5f);
	releaseUntil(release, t, 0.8f, true, true, 0.f, true, 0.f);
	EXPECT_NEAR(release.thrust(), 0.3f, 1e-5f);
	EXPECT_EQ(releaseUntil(release, t, 2.f, true, true, 0.f, true, 0.f), Release::State::Held);
	EXPECT_NEAR(t, 0.9f, 3.5f * DT); // 0.2 s on the floor, reached at the third step
}

TEST(CeilingPerchLogic, ReleaseStepsDownUntilItLetsGo)
{
	Release release;
	release.start(releaseConfig(), 0.f);
	float t = 0.f;
	releaseUntil(release, t, 0.45f, true, true, 0.f, true, 0.f);
	EXPECT_EQ(releaseUntil(release, t, 1.f, true, true, 0.015f, true, 0.f), Release::State::LetGo);
	EXPECT_NEAR(release.thrust(), 0.49f, 1e-5f);
}

TEST(CeilingPerchLogic, ReleaseByTimeWithoutSensors)
{
	Release release;
	release.start(releaseConfig(), NAN);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 1.f, false, false, NAN, false, NAN), Release::State::LetGo);
	EXPECT_NEAR(t, 0.2f, 1.5f * DT);
	EXPECT_TRUE(release.timed());
	EXPECT_FLOAT_EQ(release.thrust(), 0.59f);
}

TEST(CeilingPerchLogic, ReleaseOutOfRangeSensorStillConfirms)
{
	// a sensor that cannot read while sealed (minimum range above the gap) is alive: the release waits for it to
	// read the gap, or for the fall
	Release release;
	release.start(releaseConfig(), 0.f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 0.25f, true, false, NAN, false, NAN), Release::State::Releasing);
	EXPECT_EQ(releaseUntil(release, t, 1.f, true, true, 0.03f, false, NAN), Release::State::LetGo);
}

// ---------------------------------------------------------------------------------------------------------------
// The brake

namespace
{
struct BrakeRun {
	Brake brake{};
	float hover{1.f};       // true hover thrust [fractions of the reference]
	float down_speed{0.6f}; // [m/s] at the start
	float drop{0.05f};      // [m] below the ceiling
	float t{0.f};
	float thrust{NAN};
	float max_thrust{0.f};

	void run(float down_speed_reference = 0.f)
	{
		while (!brake.done() && (t < 5.f)) {
			const float force = GRAVITY * (std::isfinite(thrust) ? thrust : 1.f) / hover;
			thrust = brake.update(t, true, down_speed + down_speed_reference, drop,
					      std::isfinite(thrust) ? thrust : 1.f, force);
			max_thrust = (thrust > max_thrust) ? thrust : max_thrust;
			down_speed += GRAVITY * (1.f - thrust / hover) * DT;
			drop += down_speed * DT;
			t += DT;
		}
	}
};
} // namespace

TEST(CeilingPerchLogic, BrakeArrestsTheFall)
{
	BrakeRun run;
	run.brake.start(Brake::Config{}, 0.f);
	run.run();
	EXPECT_TRUE(run.brake.done());
	EXPECT_LT(run.t, 0.6f + DT);
	EXPECT_LT(std::fabs(run.down_speed), 0.15f);
	EXPECT_LE(run.max_thrust, 1.8f);
	EXPECT_GT(run.max_thrust, 1.2f);
}

TEST(CeilingPerchLogic, BrakeEndsWhenTheVehicleComesBackUp)
{
	// regression: a hover thrust taken 1.2 times too high. The brake stopped the fall and went on at 1.2 times
	// hover to its least time, which under a ceiling carried the vehicle back up and sealed it on (flown, many
	// times over). It ends as the vehicle starts up.
	BrakeRun run;
	run.hover = 1.f / 1.2f;
	run.down_speed = 0.3f;
	run.brake.start(Brake::Config{}, 0.f);
	run.run();
	EXPECT_TRUE(run.brake.done());
	EXPECT_LT(run.t, 0.3f);
	EXPECT_GT(run.down_speed, -0.15f);
}

TEST(CeilingPerchLogic, BrakeMeasuresTheHoverThrust)
{
	// the pack has sagged: hover takes 1.1 times the reference
	BrakeRun run;
	run.hover = 1.1f;
	run.brake.start(Brake::Config{}, 0.f);
	run.run();
	EXPECT_NEAR(run.brake.hover(), 1.1f, 0.01f);
}

TEST(CeilingPerchLogic, BrakeDoesNotMeasureOnTheCeiling)
{
	// regression: a brake run while still sealed measured the hover thrust on the ceiling
	Brake brake;
	brake.start(Brake::Config{}, 0.f);

	for (float t = 0.f; !brake.done(); t += DT) {
		brake.update(t, true, 0.f, 0.f, 1.04f, GRAVITY);
	}

	EXPECT_FALSE(std::isfinite(brake.hover()));
}

TEST(CeilingPerchLogic, BrakeIgnoresTheSpeedEstimatesBias)
{
	// the estimate read 0.5 m/s down while attached: braking on it would drive the vehicle back up
	BrakeRun run;
	run.brake.start(Brake::Config{}, 0.5f);
	run.run(0.5f);
	EXPECT_LT(std::fabs(run.down_speed), 0.15f);
	EXPECT_LT(run.max_thrust, 1.4f);
}

TEST(CeilingPerchLogic, BrakeOpenLoopWithoutSpeed)
{
	Brake brake;
	brake.start(Brake::Config{}, 0.f);
	float t = 0.f;
	float thrust = NAN;

	for (; !brake.done(); t += DT) {
		thrust = brake.update(t, false, NAN, 0.1f, 1.04f, GRAVITY / 1.04f);
	}

	EXPECT_FLOAT_EQ(thrust, 1.04f);
	EXPECT_NEAR(t, 0.6f, 2.5f * DT);
}

// ---------------------------------------------------------------------------------------------------------------
// The checks on the way up

namespace
{
// noise from a fixed sequence, uniform in [-1, 1]
float noise(unsigned &state)
{
	state = state * 1664525u + 1013904223u;
	return static_cast<float>(state >> 8) / static_cast<float>(1u << 24) * 2.f - 1.f;
}
} // namespace

TEST(CeilingPerchLogic, SpeedBiasZeroWhenTheEstimateAgrees)
{
	// a downward VL53L1X: 15 Hz, 30 mm of noise (uniform, sd 17 mm)
	SpeedBias bias;
	unsigned seed = 1;
	float height = 0.f;
	float t = 0.f;
	float next_reading = 0.f;
	float worst = 0.f;

	while (t < 30.f) {
		const float climb = 0.3f * std::sin(0.5f * t); // up and down
		height += climb * DT;
		bias.integrate(DT, climb, true);

		if (t >= next_reading) {
			bias.reading(height + 0.03f * noise(seed));
			next_reading += 1.f / 15.f;
		}

		if (bias.valid()) {
			worst = (std::fabs(bias.bias()) > worst) ? std::fabs(bias.bias()) : worst;
		}

		t += DT;
	}

	EXPECT_TRUE(bias.valid());
	EXPECT_LT(worst, 0.03f);
}

TEST(CeilingPerchLogic, SpeedBiasFindsTheBias)
{
	// the estimate reads 0.7 m/s more descent than there is, as the nano's did after take-off
	SpeedBias bias;
	unsigned seed = 2;
	float t = 0.f;
	float next_reading = 0.f;

	while (t < 12.f) {
		bias.integrate(DT, -0.7f, true); // the vehicle hovers
		EXPECT_EQ(bias.valid(), std::isfinite(bias.bias()));

		if (t >= next_reading) {
			bias.reading(0.03f * noise(seed));
			next_reading += 1.f / 15.f;
		}

		t += DT;
	}

	ASSERT_TRUE(bias.valid());
	EXPECT_NEAR(bias.bias(), -0.7f, 0.05f);
}

TEST(CeilingPerchLogic, SpeedBiasStartsAgainWithoutReadings)
{
	SpeedBias bias;

	for (float t = 0.f; t < 6.f; t += DT) {
		bias.integrate(DT, 0.f, true);
		bias.reading(0.f);
	}

	ASSERT_TRUE(bias.valid());

	for (float t = 0.f; t < 0.6f; t += DT) {
		bias.integrate(DT, 0.f, true);
	}

	EXPECT_FALSE(bias.valid());
	bias.integrate(DT, 0.f, true);
	bias.reading(0.f);
	EXPECT_FALSE(bias.valid());

	// and with an invalid estimate
	for (float t = 0.f; t < 6.f; t += DT) {
		bias.integrate(DT, 0.f, true);
		bias.reading(0.f);
	}

	ASSERT_TRUE(bias.valid());
	bias.integrate(DT, 0.f, false);
	EXPECT_FALSE(bias.valid());
}

TEST(CeilingPerchLogic, NearTheCeilingBeforeContactIsCalled)
{
	// creep up from 0.3 m to the ceiling: near from the last 0.03 m on, well before the contact call
	ContactDetector detector;
	float gap = 0.3f;
	float t_near = NAN;
	float t_touch = NAN;
	float t_contact = NAN;
	float gap_near = NAN;

	for (float t = 0.f; t < 10.f; t += DT) {
		const bool touching = gap <= 0.f;

		if (touching && !std::isfinite(t_touch)) {
			t_touch = t;
		}

		const bool contact = detector.update(t, true, gap, touching ? 0.f : CREEP);

		if (detector.near() && !std::isfinite(t_near)) {
			t_near = t;
			gap_near = gap;
		}

		if (contact) {
			t_contact = t;
			break;
		}

		gap = std::fmax(gap - CREEP * DT, 0.f);
	}

	ASSERT_TRUE(std::isfinite(t_near));
	ASSERT_TRUE(std::isfinite(t_contact));
	EXPECT_NEAR(gap_near, 0.03f, 2.f * CREEP * DT);
	// near before the top touches, and so through all of the time contact takes to be called
	EXPECT_LT(t_near, t_touch);
	EXPECT_GT(t_contact - t_touch, 0.09f);
	EXPECT_TRUE(detector.near());

	// not near at the start of a creep, nor after a reset
	detector.reset();
	EXPECT_FALSE(detector.near());
	detector.update(0.f, true, 0.1f, CREEP);
	EXPECT_FALSE(detector.near());

	// a sensor blind over the last 0.04 m loses the ceiling that far out: near from 0.07 m
	detector.reset();
	detector.setBlindGap(0.04f);
	detector.update(0.f, true, 0.075f, CREEP);
	EXPECT_FALSE(detector.near());
	detector.update(DT, true, 0.065f, CREEP);
	EXPECT_TRUE(detector.near());
	// the readings stop there: still near
	detector.update(2.f * DT, false, NAN, CREEP);
	EXPECT_TRUE(detector.near());
	// read farther again (the vehicle sank): no longer
	detector.update(3.f * DT, true, 0.12f, -CREEP);
	EXPECT_FALSE(detector.near());
}

TEST(CeilingPerchLogic, StallPendingBeforeItIsCalled)
{
	StallDetector stall;
	float t = 0.f;

	// climbing: nothing pending
	for (; t < 1.f; t += DT) {
		EXPECT_FALSE(stall.update(t, 0.35f, 0.35f, 1.05f));
		EXPECT_FALSE(stall.pending());
	}

	// stopped on a high thrust: pending after 0.1 s (not on a sample or two), called 0.5 s after the stop
	const float stop = t;
	bool stalled = false;
	float pending_at = NAN;

	for (; !stalled && (t < 5.f); t += DT) {
		stalled = stall.update(t, 0.35f, 0.f, 1.3f);

		if (stall.pending() && !std::isfinite(pending_at)) {
			pending_at = t;
		}

		EXPECT_EQ(stall.pending(), std::isfinite(pending_at));
	}

	EXPECT_NEAR(pending_at - stop, 0.1f, 2.f * DT);
	EXPECT_NEAR(t - stop, 0.5f, 2.f * DT);

	// a single sample of it in a climb: not pending
	stall.reset();
	stall.update(t, 0.35f, 0.3f, 1.05f);
	stall.update(t + DT, 0.35f, 0.f, 1.3f);
	EXPECT_FALSE(stall.pending());
	stall.update(t + 2.f * DT, 0.35f, 0.3f, 1.05f);
	EXPECT_FALSE(stall.pending());
	t += 3.f * DT;

	for (int i = 0; i < 30; i++, t += DT) {
		stall.update(t, 0.35f, 0.f, 1.3f);
	}

	ASSERT_TRUE(stall.pending());

	// climbing again: no longer
	stall.update(t, 0.35f, 0.3f, 1.05f);
	EXPECT_FALSE(stall.pending());
	t += DT;

	// and not after a reset
	for (int i = 0; i < 30; i++, t += DT) {
		stall.update(t, 0.35f, 0.f, 1.3f);
	}

	ASSERT_TRUE(stall.pending());
	stall.reset();
	EXPECT_FALSE(stall.pending());
}

TEST(CeilingPerchLogic, StallWhenPushingWithoutClimbing)
{
	StallDetector stall;
	float t = 0.f;
	bool stalled = false;

	// climbing on hover thrust: no stall
	for (; t < 2.f; t += DT) {
		stalled |= stall.update(t, 0.35f, 0.35f, 1.05f);
	}

	EXPECT_FALSE(stalled);

	// stopped, thrust up: a stall after 0.5 s
	const float stop = t;

	for (; !stalled && (t < 5.f); t += DT) {
		stalled = stall.update(t, 0.35f, 0.f, 1.3f);
	}

	EXPECT_TRUE(stalled);
	EXPECT_NEAR(t - stop, 0.5f, 2.f * DT);

	// no climb commanded, or an invalid speed estimate: no stall
	stall.reset();
	stalled = false;

	for (t = 0.f; t < 2.f; t += DT) {
		stalled |= stall.update(t, 0.f, 0.f, 1.3f);
		stalled |= stall.update(t, 0.35f, NAN, 1.3f);
	}

	EXPECT_FALSE(stalled);
}

TEST(CeilingPerchLogic, StickTakeover)
{
	StickTakeover sticks;
	bool takeover = false;
	float t = 0.f;

	// centred sticks, throttle at mid: nothing
	for (; t < 1.f; t += DT) {
		takeover |= sticks.update(t, true, 0.f, 0.1f, -0.1f, 0.f);
	}

	EXPECT_FALSE(takeover);

	// a brief flick: nothing
	for (; t < 1.05f; t += DT) {
		takeover |= sticks.update(t, true, 0.7f, 0.f, 0.f, 0.f);
	}

	for (; t < 1.5f; t += DT) {
		takeover |= sticks.update(t, true, 0.f, 0.f, 0.f, 0.f);
	}

	EXPECT_FALSE(takeover);

	// pitch held over half: a takeover
	for (; t < 1.7f; t += DT) {
		takeover |= sticks.update(t, true, 0.f, -0.6f, 0.f, 0.f);
	}

	EXPECT_TRUE(takeover);

	// the throttle moved from where it started
	sticks.reset();
	takeover = false;

	for (t = 0.f; t < 1.f; t += DT) {
		takeover |= sticks.update(t, true, 0.f, 0.f, 0.f, -1.f); // throttle at the bottom
	}

	EXPECT_FALSE(takeover);

	for (; t < 1.2f; t += DT) {
		takeover |= sticks.update(t, true, 0.f, 0.f, 0.f, -0.4f);
	}

	EXPECT_TRUE(takeover);

	// invalid sticks: nothing
	sticks.reset();
	takeover = false;

	for (t = 0.f; t < 1.f; t += DT) {
		takeover |= sticks.update(t, false, 1.f, 1.f, 1.f, 1.f);
	}

	EXPECT_FALSE(takeover);
}

// The catch for the attachment, for a while: the upward sensor reads `gap` every `period` (NaN: no valid reading),
// at the times that are multiples of the period, and the vehicle moves down at `down_speed`.
static void catchFor(Attachment &attachment, float &t, float duration, float period, float gap, float down_speed,
		     bool speed_valid = true)
{
	const long cycles = std::lround(duration / DT);
	const long every = std::lround(period / DT);

	for (long i = 0; i < cycles; i++) {
		const bool reading_new = (std::lround(t / DT) % every) == 0;
		attachment.update(t, reading_new, std::isfinite(gap), gap, speed_valid, down_speed);
		t += DT;
	}
}

TEST(CeilingPerchLogic, AttachmentFromContactUntilReset)
{
	Attachment attachment;
	EXPECT_FALSE(attachment.attached());

	// before any contact the catch (after a stopped climb) changes nothing
	float t = 0.f;
	catchFor(attachment, t, 1.f, 0.04f, 0.3f, 0.f);
	EXPECT_FALSE(attachment.attached());

	attachment.contact();
	EXPECT_TRUE(attachment.attached());

	// given to another mode, or a new perch
	attachment.reset();
	EXPECT_FALSE(attachment.attached());
}

TEST(CeilingPerchLogic, AttachmentClearOnReadingsOverTime)
{
	// the catch reads the ceiling 0.3 m above at 25 Hz: clear on a reading 0.2 s after the first, not before
	Attachment attachment;
	attachment.contact();
	float t = 10.f;
	catchFor(attachment, t, 0.19f, 0.04f, 0.3f, 0.1f);
	EXPECT_TRUE(attachment.attached());
	catchFor(attachment, t, 0.06f, 0.04f, 0.3f, 0.1f);
	EXPECT_FALSE(attachment.attached());

	// and stays clear whatever is read afterwards: only a contact attaches again
	catchFor(attachment, t, 1.f, 0.04f, 0.001f, 0.f);
	EXPECT_FALSE(attachment.attached());
	attachment.contact();
	EXPECT_TRUE(attachment.attached());

	// a slow sensor (4 Hz): its third reading, half a second after the first
	t = 20.f;
	catchFor(attachment, t, 0.5f, 0.25f, 0.3f, 0.f);
	EXPECT_TRUE(attachment.attached());
	catchFor(attachment, t, 0.01f, 0.25f, 0.3f, 0.f);
	EXPECT_FALSE(attachment.attached());
}

TEST(CeilingPerchLogic, AttachmentNotClearOnReadingsGoneQuiet)
{
	// one reading of a clear gap, then the sensor says no more (the last reading stays valid a while): no evidence
	Attachment attachment;
	attachment.contact();
	float t = 0.f;
	attachment.update(t, true, true, 0.3f, true, 0.f);

	for (t = DT; t < 0.3f; t += DT) {
		attachment.update(t, false, true, 0.3f, true, 0.f);
	}

	EXPECT_TRUE(attachment.attached());

	// three readings in 40 ms from a fast sensor, then no more: they do not span the time, and no reading ends it
	Attachment fast;
	fast.contact();

	for (int i = 0; i < 30; i++) {
		fast.update(i * DT, (i == 0) || (i == 2) || (i == 4), true, 0.3f, true, 0.f);
	}

	EXPECT_TRUE(fast.attached());

	// the sensor back: clear on its next reading, which is 0.2 s after the first
	fast.update(0.3f, true, true, 0.3f, true, 0.f);
	EXPECT_FALSE(fast.attached());
}

TEST(CeilingPerchLogic, AttachmentNotClearCloseOrBlind)
{
	// within the ceiling's pull, or no reading (a blind or silent sensor, as on the ceiling): never clear
	Attachment close;
	close.contact();
	float t = 0.f;
	catchFor(close, t, 5.f, 0.04f, 0.07f, 0.f);
	EXPECT_TRUE(close.attached());

	Attachment blind;
	blind.contact();
	t = 0.f;
	catchFor(blind, t, 5.f, 0.04f, NAN, 0.3f);
	EXPECT_TRUE(blind.attached());

	// a reading back within the pull starts the evidence again
	Attachment dipping;
	dipping.contact();
	t = 0.f;
	catchFor(dipping, t, 0.16f, 0.04f, 0.3f, 0.f);
	catchFor(dipping, t, 0.04f, 0.04f, 0.05f, 0.f);
	catchFor(dipping, t, 0.19f, 0.04f, 0.3f, 0.f);
	EXPECT_TRUE(dipping.attached());
	catchFor(dipping, t, 0.06f, 0.04f, 0.3f, 0.f);
	EXPECT_FALSE(dipping.attached());
}

TEST(CeilingPerchLogic, AttachmentNotClearRisingToTheCeiling)
{
	// 0.12 m below but rising at 0.2 m/s (a brake that overshot): half a second on it is back on the ceiling
	Attachment attachment;
	attachment.contact();
	float t = 0.f;
	catchFor(attachment, t, 1.f, 0.04f, 0.12f, -0.2f);
	EXPECT_TRUE(attachment.attached());

	// the rise stopped: clear
	catchFor(attachment, t, 0.25f, 0.04f, 0.12f, 0.f);
	EXPECT_FALSE(attachment.attached());

	// rising far below the ceiling (up to the catch height) is clear
	Attachment far;
	far.contact();
	t = 0.f;
	catchFor(far, t, 0.25f, 0.04f, 0.6f, -0.3f);
	EXPECT_FALSE(far.attached());

	// no vertical speed estimate: the readings alone
	Attachment unknown;
	unknown.contact();
	t = 0.f;
	catchFor(unknown, t, 0.25f, 0.04f, 0.12f, -0.2f, false);
	EXPECT_FALSE(unknown.attached());
}

TEST(CeilingPerchLogic, HandBackTakenWhenTheSourceSends)
{
	// offered on the first call; held until the source's setpoints arrive, then stop at once
	HandBack hand_back;
	EXPECT_FALSE(hand_back.offered());
	EXPECT_EQ(hand_back.update(1.f, false), HandBack::State::Offered);
	EXPECT_TRUE(hand_back.offered());

	for (float t = 1.01f; t < 2.f; t += DT) {
		EXPECT_EQ(hand_back.update(t, false), HandBack::State::Offered);
	}

	EXPECT_EQ(hand_back.update(2.f, true), HandBack::State::Taken);
	EXPECT_FALSE(hand_back.offered());

	// and stays taken
	EXPECT_EQ(hand_back.update(9.f, false), HandBack::State::Taken);
}

TEST(CeilingPerchLogic, HandBackExpiresWithoutASource)
{
	// no source for 3 s: land
	HandBack hand_back;
	hand_back.update(10.f, false);
	EXPECT_EQ(hand_back.update(12.99f, false), HandBack::State::Offered);
	EXPECT_EQ(hand_back.update(13.01f, false), HandBack::State::Expired);
	EXPECT_FALSE(hand_back.offered());

	// a source that comes after that does not get the vehicle
	EXPECT_EQ(hand_back.update(13.02f, true), HandBack::State::Expired);
}

TEST(CeilingPerchLogic, HandBackOfferedAgainAfterAReset)
{
	// sealed on again in the catch: the offer is void, and made anew after the next release
	HandBack hand_back;
	hand_back.update(1.f, false);
	hand_back.reset();
	EXPECT_FALSE(hand_back.offered());

	// a source already sending on the very call that offers does not take a vehicle not yet offered
	EXPECT_EQ(hand_back.update(5.f, true), HandBack::State::Offered);
	EXPECT_EQ(hand_back.update(5.01f, true), HandBack::State::Taken);
}
