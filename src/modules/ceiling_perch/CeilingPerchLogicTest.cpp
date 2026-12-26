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
		EXPECT_FALSE(detector.update(t, false, false, 0.f, 0.f, false));
	}
}

TEST(CeilingPerchLogic, DetachWhenTheSensorReadsAGapForLong)
{
	// a sensor at 30 Hz reading 12 mm from 1 s on: not on the first reading, nor before 0.1 s of them
	DetachDetector detector;
	float t_detach = NAN;
	float next_reading = 0.f;
	int readings_open = 0;

	for (float t = 0.f; t < 2.f; t += DT) {
		const bool reading = t >= next_reading;
		const float gap = (t >= 1.f) ? 0.012f : 0.008f; // 8 mm: within the threshold, noise near the minimum range

		if (reading) {
			next_reading += 1.f / 30.f;
			readings_open += (t >= 1.f) ? 1 : 0;
		}

		if (detector.update(t, reading, true, gap, 0.f, false)) {
			t_detach = t;
			break;
		}
	}

	ASSERT_TRUE(std::isfinite(t_detach));
	EXPECT_GE(readings_open, 3);
	EXPECT_GE(t_detach, 1.1f);
	EXPECT_LT(t_detach, 1.2f);
	EXPECT_TRUE(detector.byGap());
}

TEST(CeilingPerchLogic, NoDetachOnOneWrongReading)
{
	// A VL53L1X 15 mm under the top reads nothing sealed. Every 3 s it gives one valid reading, of 60 mm: for the
	// 33 ms until its next reading that is all the module has. It is not a detachment.
	DetachDetector detector;
	float next_reading = 0.f;
	int reading_number = 0;
	bool wrong = false;

	for (float t = 0.f; t < 60.f; t += DT) {
		const bool reading = t >= next_reading;

		if (reading) {
			next_reading += 1.f / 30.f;
			wrong = (++reading_number % 90) == 0;
		}

		EXPECT_FALSE(detector.update(t, reading, wrong, wrong ? 0.06f : NAN, 0.f, false)) << "at " << t;
	}

	EXPECT_GT(reading_number, 1700);
}

TEST(CeilingPerchLogic, DetachOnOneReadingThatTheFallOrTheRotorsBearOut)
{
	// one reading over the gap with the vehicle moving down 0.15 m/s: at once
	DetachDetector moving;
	EXPECT_FALSE(moving.update(0.f, true, false, NAN, 0.15f, false));
	EXPECT_TRUE(moving.update(DT, true, true, 0.03f, 0.15f, false));
	EXPECT_TRUE(moving.byGap());

	// or with the rotors slower than a seal has them
	DetachDetector slow;
	EXPECT_FALSE(slow.update(0.f, true, false, NAN, 0.f, true));
	EXPECT_TRUE(slow.update(DT, true, true, 0.03f, 0.f, true));

	// neither says anything without a reading over the gap
	DetachDetector sealed;

	for (float t = 0.f; t < 1.f; t += DT) {
		EXPECT_FALSE(sealed.update(t, true, true, 0.002f, 0.15f, true));
	}
}

TEST(CeilingPerchLogic, DetachGapEvidenceStartsAgainOnAReadingUnderIt)
{
	// two readings over the gap, one under, two over: never three in a row
	DetachDetector detector;
	const float gaps[] = {0.03f, 0.03f, 0.002f, 0.03f, 0.03f, 0.002f, 0.03f, 0.03f, 0.002f};
	float t = 0.f;

	for (float gap : gaps) {
		// each reading stands for 50 ms, until the next
		for (int cycle = 0; cycle < 5; cycle++) {
			EXPECT_FALSE(detector.update(t, cycle == 0, true, gap, 0.f, false)) << "at " << t;
			t += DT;
		}
	}
}

TEST(CeilingPerchLogic, DetachWhenFallingLongEnough)
{
	// falling at 0.4 m/s with no reading: called after 0.1 s, not before
	DetachDetector detector;
	float t_detach = NAN;

	for (float t = 0.f; t < 1.f; t += DT) {
		if (detector.update(t, false, false, 0.f, 0.4f, false)) {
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
		EXPECT_FALSE(detector.update(t, false, false, 0.f, speed, false));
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
		EXPECT_FALSE(detector.update(t, true, true, noise, 0.f, false));
	}
}

TEST(CeilingPerchLogic, WiderDetachGapWhileRecovering)
{
	// a 15 mm gap is a detachment normally, not while a top-up pulls the vehicle back (25 mm then)
	DetachDetector detector;
	detector.setDetachGap(0.025f);
	float t = 0.f;

	for (; t < 0.5f; t += DT) {
		EXPECT_FALSE(detector.update(t, true, true, 0.015f, -0.1f, false));
	}

	detector.setDetachGap(0.01f);
	bool detached = false;

	for (; t < 1.f; t += DT) {
		detached |= detector.update(t, true, true, 0.015f, 0.f, false);
	}

	EXPECT_TRUE(detached);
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
	int speed_back_events{0};
	int topup_timeouts{0};
	int invalid_events{0};
	int floor_holds{0};
	float gap_offset{0.f}; // [m] the upward sensor reads this much more than the gap (PERCH_TOP_OFF off)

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
			in.gap_new = true;
			in.gap_valid = (blind_gap <= 0.f) || (plant.gap > blind_gap);
			in.gap = in.gap_valid ? plant.gap + gap_offset : NAN;
			in.down_speed_valid = true;
			in.down_speed = plant.down_speed;
			thrust = hold.update(in);
			detached += (hold.events() & PerchHold::EVENT_DETACHED) ? 1 : 0;
			speed_lost_events += (hold.events() & PerchHold::EVENT_SPEED_LOST) ? 1 : 0;
			speed_back_events += (hold.events() & PerchHold::EVENT_SPEED_BACK) ? 1 : 0;
			topup_timeouts += (hold.events() & PerchHold::EVENT_TOPUP_TIMEOUT) ? 1 : 0;
			invalid_events += (hold.events() & PerchHold::EVENT_THRUST_INVALID) ? 1 : 0;
			floor_holds += (hold.events() & PerchHold::EVENT_FLOOR_HOLD) ? 1 : 0;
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
	run.run(12.f, 0.f, false);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.topup_timeouts, 1);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_NEAR(run.thrust, 0.8f + PerchHold::TOPUP_STEP_THRUST, 0.002f);
	run.run(60.f, 0.f, false);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.detached, 0);
	EXPECT_LT(run.plant.gap, 0.0005f);
	EXPECT_GE(run.thrust, 0.8f); // the step fades
	EXPECT_LT(run.thrust, 0.8f + PerchHold::TOPUP_STEP_THRUST);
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
	EXPECT_NEAR(run.thrust, 0.8f + PerchHold::TOPUP_STEP_THRUST, 0.006f); // less what has faded in 10 s
	EXPECT_EQ(run.speed_lost_events, 0);
}

TEST(CeilingPerchLogic, HoldTakesTheLoopBackWithoutAStep)
{
	// Telemetry lost in the ramp after contact, with the loop far from settled, and back 10 s later: the target
	// has eased down meanwhile, the rotors still turn on the thrust held. Regression: the loop came back on its
	// old integrator and the new error, a step down in thrust. It takes over from the thrust held.
	HoldRun run;
	run.start(speedHold());
	run.run(0.5f);
	run.run(10.f, 0.f, false);
	const float held = run.thrust;
	ASSERT_GT(run.plant.rotor_speed, 0.95f); // well above the target of 0.85
	run.run(10.f + DT);
	EXPECT_NEAR(run.thrust, held, 0.005f);
	EXPECT_EQ(run.speed_back_events, 1);
	run.run(25.f);
	EXPECT_NEAR(run.plant.rotor_speed, 0.85f, 0.005f);
	EXPECT_EQ(run.detached, 0);
	EXPECT_EQ(run.hold.topups(), 0);
}

TEST(CeilingPerchLogic, HoldDoesNotProbeWithoutTelemetry)
{
	// Regression: with the telemetry gone the probe went on lowering a target nothing was held to, with no seal
	// monitor to stop it, and the loop came back to a target far down.
	HoldRun run;
	PerchHold::Config config = speedHold();
	config.probe = true;
	run.start(config);
	run.run(6.f);
	ASSERT_TRUE(run.hold.probeState() == SpeedProbe::State::Probing);
	const float target = run.hold.speedTarget();
	run.run(26.f, 0.f, false);
	EXPECT_NEAR(run.hold.speedTarget(), target, 1e-4f);
	run.run(28.f);
	EXPECT_LT(run.hold.speedTarget(), target); // and on from there
	EXPECT_GT(run.hold.speedTarget(), target - 0.02f);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldEndsATopUpOnAGapThatIsNotThere)
{
	// PERCH_TOP_OFF 6 mm off: sealed, the sensor reads 6 mm, over the top-up gap. Regression: the first top-up
	// never ended (the gap never read closed), the thrust stayed at contact's, the seal monitor and the probe
	// waited. It ends by time, and the reading is taken as the sensor's offset.
	HoldRun run;
	run.gap_offset = 0.006f;
	run.start(speedHold());
	run.run(5.f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.topup_timeouts, 1);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_NEAR(run.hold.gapBaseline(), 0.006f, 0.0005f);
	run.run(20.f);
	EXPECT_EQ(run.hold.topups(), 1); // not again on the same reading
	EXPECT_NEAR(run.plant.rotor_speed, 0.85f + PerchHold::TOPUP_STEP, 0.005f);
	EXPECT_LT(run.thrust, 0.6f);
	// a bump still tops up, and that top-up ends on the reading back at the offset, not by time
	run.run(20.f + BUMP_TIME, BUMP);
	run.run(20.f + BUMP_TIME + 1.f);
	EXPECT_EQ(run.hold.topups(), 2);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_EQ(run.topup_timeouts, 1);
	run.run(40.f);
	EXPECT_EQ(run.hold.topups(), 2);
	EXPECT_EQ(run.detached, 0);
	EXPECT_LT(run.plant.gap, 0.0005f);
}

namespace
{
// the hold fed readings directly, on a fixed thrust (no telemetry): what it makes of the gap alone
struct GapRun {
	PerchHold hold{};
	float t{0.f};
	int detached{0};
	int resealed{0};
	int timeouts{0};

	GapRun()
	{
		PerchHold::Config config{};
		config.hold = 0.8f;
		config.speed_target = NAN;
		hold.start(config, CONTACT_THRUST, NAN);
	}

	void run(float duration, float gap)
	{
		for (const float until = t + duration; t < until; t += DT) {
			PerchHold::Input in{};
			in.time = t;
			in.thrust = 0.8f;
			in.gap_new = true;
			in.gap_valid = true;
			in.gap = gap;
			in.down_speed_valid = true;
			hold.update(in);
			detached += (hold.events() & PerchHold::EVENT_DETACHED) ? 1 : 0;
			resealed += (hold.events() & PerchHold::EVENT_RESEALED) ? 1 : 0;
			timeouts += (hold.events() & PerchHold::EVENT_TOPUP_TIMEOUT) ? 1 : 0;
		}
	}
};
} // namespace

TEST(CeilingPerchLogic, HoldJudgesTheGapOverTheSensorsOffset)
{
	// Sealed, the sensor reads 6 mm. Regression: with that taken as its offset, the top-up was judged over it but
	// the detachment was not, so the gap that would start the next top-up (11 mm read) was past the one that
	// called the vehicle off (10 mm): a slip of 4 mm ended the perch with no top-up before it.
	GapRun run;
	run.run(5.f, 0.006f);
	ASSERT_EQ(run.hold.topups(), 1);
	ASSERT_EQ(run.timeouts, 1);
	EXPECT_NEAR(run.hold.gapBaseline(), 0.006f, 0.0002f);
	// 4.5 mm of opening: under the top-up gap, and not a detachment
	run.run(1.f, 0.0105f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.detached, 0);
	// 6 mm of opening: a top-up, which ends when the reading is back near the offset
	run.run(0.5f, 0.012f);
	EXPECT_EQ(run.hold.topups(), 2);
	EXPECT_TRUE(run.hold.topupActive());
	EXPECT_EQ(run.detached, 0);
	run.run(1.f, 0.0065f);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_EQ(run.resealed, 1);
	EXPECT_EQ(run.timeouts, 1);
	// 22 mm of opening, in the top-up it starts: within what a top-up may still pull back (28 mm read, which
	// without the offset was past it)
	run.run(0.2f, 0.028f);
	EXPECT_TRUE(run.hold.topupActive());
	EXPECT_EQ(run.detached, 0);
	// 26 mm: off the ceiling, once it has read so for a tenth of a second
	run.run(0.05f, 0.006f + PerchHold::TOPUP_DETACH_GAP + 0.001f);
	EXPECT_EQ(run.detached, 0);
	run.run(0.15f, 0.006f + PerchHold::TOPUP_DETACH_GAP + 0.001f);
	EXPECT_GT(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldTakesNoMoreForTheOffsetThanOneCanBe)
{
	// 12 mm read through a top-up that does not end: an offset of GAP_BASELINE_MAX at the most, so that a vehicle
	// hanging under the ceiling still reads as off it
	GapRun run;
	run.run(3.f, 0.012f);
	EXPECT_EQ(run.timeouts, 1);
	EXPECT_FLOAT_EQ(run.hold.gapBaseline(), PerchHold::GAP_BASELINE_MAX);
	EXPECT_EQ(run.detached, 0);
	// the 4 mm over it are under the top-up gap
	run.run(2.f, 0.012f);
	EXPECT_EQ(run.hold.topups(), 1);
	// and a vehicle hanging 26 mm under where the offset puts the ceiling is off it
	run.run(0.5f, PerchHold::GAP_BASELINE_MAX + PerchHold::TOPUP_DETACH_GAP + 0.001f);
	EXPECT_GT(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldLowersTheOffsetWhenTheSensorReadsLess)
{
	// what was taken for the offset was a vehicle hanging low: seated again the sensor reads 1 mm, and the gap is
	// judged from there, not from 6 mm under it
	GapRun run;
	run.run(5.f, 0.006f);
	ASSERT_NEAR(run.hold.gapBaseline(), 0.006f, 0.0002f);
	run.run(3.f, 0.001f);
	EXPECT_NEAR(run.hold.gapBaseline(), 0.001f, 0.0002f);
	EXPECT_EQ(run.hold.topups(), 1);
	// kept across a contact that follows a detachment (the same sensor), within what an offset can be
	run.hold.keepGapBaseline(0.02f);
	EXPECT_FLOAT_EQ(run.hold.gapBaseline(), PerchHold::GAP_BASELINE_MAX);
	run.hold.keepGapBaseline(NAN);
	EXPECT_FLOAT_EQ(run.hold.gapBaseline(), 0.f);
}

TEST(CeilingPerchLogic, HoldDoesNotTakeLoadedRotorsForASeal)
{
	// Contact called a moment before the seal, the rotors still loaded as in free air; sealed after, the unloading
	// measured. Later the sensor reads a gap and the rotors turn as in free air again: open. Regression: "as fast
	// as at contact" ended that top-up in a third of a second, and took the open gap for the sensor's offset.
	PerchHold hold;
	PerchHold::Config config = speedHold();
	const float unload = 1.2f;
	hold.start(config, CONTACT_THRUST, std::sqrt(CONTACT_THRUST));
	float thrust = CONTACT_THRUST;
	float t = 0.f;
	int resealed = 0;
	int timeouts = 0;

	auto run = [&](float duration, float gap, float rotors) {
		for (const float until = t + duration; t < until; t += DT) {
			PerchHold::Input in{};
			in.time = t;
			in.thrust = thrust;
			in.speed = rotors * std::sqrt(thrust);
			in.gap_valid = true;
			in.gap = gap;
			in.down_speed_valid = true;
			thrust = hold.update(in);
			resealed += (hold.events() & PerchHold::EVENT_RESEALED) ? 1 : 0;
			timeouts += (hold.events() & PerchHold::EVENT_TOPUP_TIMEOUT) ? 1 : 0;
		}
	};

	run(4.f, 0.f, unload);
	ASSERT_NEAR(hold.unload(), unload, 0.05f);
	ASSERT_EQ(hold.topups(), 0);
	// open: the gap read, the rotors loaded
	run(1.f, 0.007f, 1.f);
	EXPECT_GE(hold.topups(), 1);
	EXPECT_TRUE(hold.topupActive());
	EXPECT_EQ(resealed, 0);
	// sealed again though the sensor still reads its gap: the rotors unloaded on the top-up's thrust end it
	run(0.5f, 0.007f, unload);
	EXPECT_FALSE(hold.topupActive());
	EXPECT_EQ(resealed, 1);
	EXPECT_EQ(timeouts, 0);
}

TEST(CeilingPerchLogic, HoldEndsATopUpOnTheRotorsWhereTheyShowTheSeal)
{
	// The sensor's offset appears mid-perch (the estimate of the tilt, a warm sensor): the rotors, known by then
	// to show the seal, end the top-up in a third of a second.
	HoldRun run;
	run.start(speedHold());
	run.run(8.f);
	ASSERT_GT(run.hold.unload(), PerchHold::PROBE_UNLOAD_MIN);
	run.gap_offset = 0.006f;
	run.run(8.2f);
	ASSERT_TRUE(run.hold.topupActive());
	run.run(9.f);
	EXPECT_FALSE(run.hold.topupActive());
	EXPECT_EQ(run.topup_timeouts, 0);
	run.run(30.f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldOpenLoopTopUpsAreCappedAndFade)
{
	// no telemetry and a sensor blind at contact: bumped again and again, the fixed thrust rises by no more than
	// HOLD_STEP_MAX in all, and comes back when it is left alone
	HoldRun run;
	run.blind_gap = 0.025f;
	PerchHold::Config config{};
	config.hold = 0.8f;
	config.speed_target = NAN;
	run.start(config);
	run.run(5.f, 0.f, false);

	for (int i = 0; i < 6; i++) {
		const float at = 5.f + 5.f * static_cast<float>(i);
		run.run(at + BUMP_TIME, 2.f * BUMP, false);
		run.run(at + 5.f, 0.f, false);
	}

	EXPECT_EQ(run.hold.topups(), 6);
	EXPECT_LE(run.hold.holdStep(), PerchHold::HOLD_STEP_MAX);
	EXPECT_GT(run.hold.holdStep(), PerchHold::HOLD_STEP_MAX - 0.02f);
	EXPECT_EQ(run.detached, 0);
	// a hold that needed its step again and again keeps it: each top-up halves the fade
	run.run(35.f + PerchHold::HOLD_STEP_MAX / PerchHold::HOLD_STEP_DECAY + 10.f, 0.f, false);
	EXPECT_GT(run.hold.holdStep(), PerchHold::HOLD_STEP_MAX - 0.03f);
}

TEST(CeilingPerchLogic, HoldOpenLoopOneTopUpFadesInAMinute)
{
	// one bump (noise on the gap would do the same): the step it added is gone a minute later
	HoldRun run;
	run.blind_gap = 0.025f;
	PerchHold::Config config{};
	config.hold = 0.8f;
	config.speed_target = NAN;
	run.start(config);
	run.run(5.f, 0.f, false);
	run.run(5.f + BUMP_TIME, 2.f * BUMP, false);
	run.run(10.f, 0.f, false);
	ASSERT_EQ(run.hold.topups(), 1);
	EXPECT_GT(run.hold.holdStep(), 0.02f);
	run.run(10.f + PerchHold::TOPUP_STEP_THRUST / PerchHold::HOLD_STEP_DECAY + 1.f, 0.f, false);
	EXPECT_FLOAT_EQ(run.hold.holdStep(), 0.f);
	EXPECT_NEAR(run.thrust, 0.8f, 1e-4f);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldNeverUnderItsFloor)
{
	// a speed target that would take the thrust to a quarter of hover: never under the floor
	HoldRun run;
	PerchHold::Config config = speedHold(0.6f);
	config.floor = 0.5f;
	run.start(config);
	float lowest = INFINITY;

	for (float until = DT; until < 20.f; until += DT) {
		run.run(until);
		lowest = (run.thrust < lowest) ? run.thrust : lowest;
	}

	EXPECT_GE(lowest, 0.5f);
	// on the floor, or a little over it: the target has become the speed the floor gives and a hundredth more
	EXPECT_NEAR(run.thrust, 0.5f, 0.02f);
	EXPECT_NEAR(run.hold.speedTarget(), 1.2f * std::sqrt(0.5f) + PerchHold::FLOOR_TARGET_MARGIN, 0.005f);
	EXPECT_EQ(run.detached, 0);
	// On the floor the rotors turn well above the target (1.2 * sqrt(0.5) against 0.6). Regression: the seal
	// monitor went on comparing with the target, and a leak had a quarter of the speed to fall before it showed.
	EXPECT_NEAR(run.hold.shortfall(), 0.f, 0.01f);
	// and the loop has not wound down against the floor: asked for more, it gives more at once
	run.plant.unload = 1.f; // the seal gone from the rotors: they slow on the same thrust
	run.run(run.t + 0.3f);
	EXPECT_GT(run.hold.topups() + run.hold.sealLeaks(), 0);
}

TEST(CeilingPerchLogic, HoldEndsTheProbeWhereTheThrustIsOnItsFloor)
{
	// The speed held needs about half of hover, and that is the floor: lowering the target further changes nothing.
	// Regression: the probe went on down to its own floor, reported no leak, and left the seal monitor a target
	// the rotors were far above.
	HoldRun run;
	PerchHold::Config config = speedHold(0.85f);
	config.probe = true;
	config.probe_min = 0.6f;
	config.floor = 0.5f;
	run.start(config);
	float lowest = INFINITY;

	for (float until = DT; until < 30.f; until += DT) {
		run.run(until);
		lowest = (run.thrust < lowest) ? run.thrust : lowest;
	}

	EXPECT_EQ(run.hold.probeState(), SpeedProbe::State::Done);
	EXPECT_FALSE(std::isfinite(run.hold.probeFound()));
	// the speed the floor gives, 1.2 * sqrt(0.5), and a hundredth more
	EXPECT_NEAR(run.hold.speedTarget(), 1.2f * std::sqrt(0.5f) + PerchHold::FLOOR_TARGET_MARGIN, 0.005f);
	EXPECT_GE(lowest, 0.5f);
	EXPECT_EQ(run.hold.topups(), 0);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldKeepsAThrustWhenItsSettingIsNotANumber)
{
	// the hold thrust not a number (a parameter that never loaded): never passed on, the thrust at contact stays
	HoldRun run;
	PerchHold::Config config{};
	config.hold = NAN;
	config.speed_target = NAN;
	run.start(config);

	for (float until = DT; until < 5.f; until += DT) {
		run.run(until, 0.f, false);
		ASSERT_TRUE(std::isfinite(run.thrust));
	}

	EXPECT_FLOAT_EQ(run.thrust, CONTACT_THRUST);
	EXPECT_GT(run.invalid_events, 0);
	EXPECT_EQ(run.detached, 0);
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
	in.gap_new = true;
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;
	bool detached = false;

	// 15 mm that stays, the rotors not feeling it: a top-up when it has lasted, which may pull back up to 25 mm
	for (in.time = 0.f; in.time < 5.f; in.time += DT) {
		in.gap = (in.time > 4.f) ? 0.015f : 0.f;
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_FALSE(detached);
	EXPECT_EQ(hold.topups(), 1);

	// 30 mm is past that: off the ceiling, on the readings alone
	float t_detach = NAN;

	for (; in.time < 6.f; in.time += DT) {
		in.gap = 0.03f;
		hold.update(in);

		if ((hold.events() & PerchHold::EVENT_DETACHED) && !std::isfinite(t_detach)) {
			t_detach = in.time - 5.f;
		}
	}

	ASSERT_TRUE(std::isfinite(t_detach));
	EXPECT_GE(t_detach, 0.09f);
	EXPECT_LT(t_detach, 0.15f);
	EXPECT_TRUE(hold.detachedByGap());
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

namespace
{
// a release that does not let go: the rotors on its thrust for a while, the hold not asked
void heldRelease(HoldRun &run, float duration, float thrust)
{
	for (const float until = run.t + duration; run.t < until; run.t += DT) {
		run.plant.step(DT, thrust);
	}
}
} // namespace

TEST(CeilingPerchLogic, HoldResumesWithoutOvershootFromRotorsThatSlowed)
{
	// Through the release the rotors slowed to its thrust. Regression: the loop came back on the integrator it had
	// before, saw the rotors a quarter under the target, and wound up to its limit while the thrust eased in.
	HoldRun run;
	run.plant.suction = 0.8f;
	run.start(speedHold());
	run.run(10.f);
	const float settled = run.thrust;
	heldRelease(run, 1.5f, 0.3f);
	ASSERT_LT(run.plant.rotor_speed, 0.7f);
	run.hold.resume(run.t, 0.3f);
	float highest = 0.f;

	for (float until = run.t + DT; until < 16.f; until += DT) {
		run.run(until);
		highest = (run.thrust > highest) ? run.thrust : highest;
	}

	EXPECT_LT(highest, settled + 0.1f);
	EXPECT_NEAR(run.thrust, settled, 0.02f);
	EXPECT_NEAR(run.plant.rotor_speed, 0.85f, 0.01f);
	EXPECT_EQ(run.hold.topups(), 0);
	EXPECT_EQ(run.speed_back_events, 0);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldResumeEndsATopUpTheReleaseBeganIn)
{
	// A release begun in a top-up, which did not let go. Regression: the top-up was still on at the resume and
	// ended by time on the first update: the contact thrust for a cycle, and the gap the release had opened taken
	// for the sensor's offset.
	HoldRun run;
	run.start(speedHold());
	run.run(10.f);
	run.run(10.f + BUMP_TIME, BUMP);

	// the top-up has the top back on the ceiling, and is still on (it ends a third of a second after)
	while ((run.plant.gap > 0.0001f) && (run.t < 10.3f)) {
		run.run(run.t + DT);
	}

	ASSERT_TRUE(run.hold.topupActive());
	ASSERT_LT(run.plant.gap, 0.0002f);
	run.plant.suction = 0.8f; // holds on any thrust above 0.2: the release at 0.3 does not let go
	heldRelease(run, 3.f, 0.3f);
	run.hold.resume(run.t, 0.3f);
	EXPECT_FALSE(run.hold.topupActive());
	run.run(run.t + DT);
	EXPECT_LT(run.thrust, 0.35f);
	run.run(run.t + 3.f);
	EXPECT_EQ(run.topup_timeouts, 0);
	EXPECT_FLOAT_EQ(run.hold.gapBaseline(), 0.f);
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

TEST(CeilingPerchLogic, ReleaseNotOnAGapThatClosedAgain)
{
	// A release begun in the last centimetre of the creep: the top 12 mm under the ceiling, and on it a moment
	// later (the suction). Regression (flown): the gap once seen counted as let go, and the vehicle was braked on
	// the ceiling; the catch found it there a second later.
	Release release;
	release.start(releaseConfig(), 0.f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(release, t, 0.05f, true, true, 0.012f, true, 0.f), Release::State::Releasing);
	EXPECT_EQ(releaseUntil(release, t, 0.6f, true, true, 0.f, true, 0.f), Release::State::Releasing);
	// and let go when the gap opens for good
	EXPECT_EQ(releaseUntil(release, t, 1.f, true, true, 0.012f, true, 0.f), Release::State::LetGo);
	EXPECT_NEAR(t, 0.6f, 2.5f * DT);
	// the gap stays as last read between the sensor's readings
	Release sparse;
	sparse.start(releaseConfig(), 0.f);
	t = 0.f;
	EXPECT_EQ(releaseUntil(sparse, t, 0.05f, true, true, 0.012f, true, 0.f), Release::State::Releasing);
	EXPECT_EQ(releaseUntil(sparse, t, 1.f, true, false, NAN, true, 0.f), Release::State::LetGo);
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

namespace
{
float rotorsAt(float a, float b, float c, float d, bool driven = true)
{
	const EscReading escs[4] {{a, 0.f, true}, {b, 0.f, true}, {c, 0.f, true}, {d, 0.f, true}};
	return rotorSpeed(escs, 4, driven);
}
} // namespace

TEST(CeilingPerchLogic, RotorSpeedIsTheMedianOfTheEscs)
{
	EXPECT_FLOAT_EQ(rotorsAt(1000.f, 1010.f, 990.f, 1004.f), 1002.f);
	// one ESC stuck high, or wild: the mean would be 1500
	EXPECT_FLOAT_EQ(rotorsAt(1000.f, 1010.f, 990.f, 3000.f), 1000.f);
	EXPECT_FLOAT_EQ(rotorsAt(1000.f, 20.f, 990.f, 1010.f), 1000.f);
}

TEST(CeilingPerchLogic, RotorSpeedWithoutAZeroWhileDriven)
{
	// a failed decode repeats the last value, which starts at zero: not a rotor at rest while the thrust is on
	EXPECT_FLOAT_EQ(rotorsAt(1000.f, 0.f, 990.f, 1010.f), 1000.f);
	EXPECT_FALSE(std::isfinite(rotorsAt(1000.f, 0.f, 0.f, 1010.f)));
	EXPECT_FALSE(std::isfinite(rotorsAt(0.f, 0.f, 0.f, 0.f)));
	// at rest they are all at zero, and that is their speed
	EXPECT_FLOAT_EQ(rotorsAt(0.f, 0.f, 0.f, 0.f, false), 0.f);
}

TEST(CeilingPerchLogic, RotorSpeedByEachEscsOwnAge)
{
	EscReading escs[4] {{1000.f, 0.01f, true}, {1010.f, 0.02f, true}, {990.f, 0.5f, true}, {1004.f, 0.f, true}};
	EXPECT_FLOAT_EQ(rotorSpeed(escs, 4, true), 1004.f); // one stale: the other three
	escs[1].age = 0.2f;
	EXPECT_FALSE(std::isfinite(rotorSpeed(escs, 4, true))); // two: none
	escs[1].age = 0.02f;
	escs[2].age = NAN;
	EXPECT_FLOAT_EQ(rotorSpeed(escs, 4, true), 1004.f);
	escs[2].age = 0.f;
	escs[3].online = false;
	EXPECT_FLOAT_EQ(rotorSpeed(escs, 4, true), 1000.f);
	escs[0].speed = NAN;
	EXPECT_FALSE(std::isfinite(rotorSpeed(escs, 4, true)));
}

TEST(CeilingPerchLogic, RotorSpeedNoneWhenTheEscsDisagree)
{
	EXPECT_FALSE(std::isfinite(rotorsAt(1000.f, 2000.f, 500.f, 3000.f)));
	EXPECT_FALSE(std::isfinite(rotorsAt(1000.f, 1000.f, 2000.f, 2000.f)));
	// two ESCs: both, and in agreement
	const EscReading two[2] {{1000.f, 0.f, true}, {1040.f, 0.f, true}};
	EXPECT_FLOAT_EQ(rotorSpeed(two, 2, true), 1020.f);
	const EscReading apart[2] {{1000.f, 0.f, true}, {2000.f, 0.f, true}};
	EXPECT_FALSE(std::isfinite(rotorSpeed(apart, 2, true)));
	EXPECT_FALSE(std::isfinite(rotorSpeed(two, 0, true)));
}

TEST(CeilingPerchLogic, RotorSpeedGoesOnWhenAnEscDropsOut)
{
	// The rotors turn in two pairs, 6 % apart. Regression (flown): with one ESC gone the median stepped 3 %, the
	// speed loop turned that into thrust and the seal monitor into a leak.
	EscReading escs[4] {{2005.f, 0.f, true}, {1882.f, 0.f, true}, {2005.f, 0.f, true}, {1882.f, 0.f, true}};
	RotorSpeed rotors;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	EXPECT_EQ(rotors.used(), 0b1111);
	escs[1].online = false;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	EXPECT_EQ(rotors.used(), 0b1101);
	EXPECT_NEAR(rotors.scale(), 1943.5f / 2005.f, 1e-5f);

	// and follows the rotors from there
	for (EscReading &esc : escs) {
		esc.speed *= 0.9f;
	}

	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 0.9f * 1943.5f, 0.1f);
	// the ESC back: no step either
	escs[1].online = true;
	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 0.9f * 1943.5f, 0.1f);
	// a wild ESC leaves the median the same way
	escs[0].speed *= 10.f;
	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 0.9f * 1943.5f, 0.1f);
	EXPECT_EQ(rotors.used(), 0b1110);
	// started again, it is the median as it is
	rotors.reset();
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 0.9f * 1882.f);
}

TEST(CeilingPerchLogic, RotorSpeedBridgesAFewCyclesAndMakesUpForLittle)
{
	EscReading escs[4] {{2000.f, 0.f, true}, {2000.f, 0.f, true}, {2000.f, 0.f, true}, {2000.f, 0.f, true}};
	RotorSpeed rotors;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 2000.f);
	// the ESCs apart for a few cycles (the thrust stepping): the last speed stays
	escs[0].speed = 3000.f;
	escs[1].speed = 1000.f;
	float t = 0.f;

	for (; t < RotorSpeed::BRIDGE_TIME - 0.5f * DT; t += DT) {
		EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 2000.f);
	}

	// longer: there is none
	rotors.update(escs, 4, true, DT);
	EXPECT_FALSE(std::isfinite(rotors.update(escs, 4, true, DT)));
	// back, with nothing to go on from: the median as it is
	escs[0].speed = 2000.f;
	escs[1].speed = 2000.f;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 2000.f);
	// Changes of ESCs are not made up for without limit: an ESC out with the rotors in two pairs a quarter apart
	// (10 %), back with them even, out again with them apart (another 10 %).
	const auto pairsApart = [&escs]() {
		escs[0].speed = 2000.f;
		escs[1].speed = 2000.f;
		escs[2].speed = 2500.f;
		escs[3].speed = 2500.f;
	};
	const auto even = [&escs]() {
		for (EscReading &esc : escs) {
			esc.speed = 2250.f;
		}
	};
	rotors.reset();
	pairsApart();
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 2250.f);
	escs[0].online = false;
	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 2250.f, 0.1f);
	EXPECT_NEAR(rotors.scale(), 0.9f, 1e-4f);
	even();
	rotors.update(escs, 4, true, DT);
	escs[0].online = true;
	rotors.update(escs, 4, true, DT);
	EXPECT_NEAR(rotors.scale(), 0.9f, 1e-3f);
	pairsApart();
	rotors.update(escs, 4, true, DT);
	escs[0].online = false;
	rotors.update(escs, 4, true, DT);
	EXPECT_FLOAT_EQ(rotors.scale(), 1.f - RotorSpeed::SCALE_LIMIT);
}

TEST(CeilingPerchLogic, RotorSpeedShowsWhatTheRotorsDidAcrossAChangeOfEscs)
{
	// Regression (flown, one perch in fifteen): pulled onto the ceiling the rotors sped up by 11 % within a few
	// cycles, in which one ESC was off the others. Going on from the last speed took the 11 % for the step of a
	// changed median: the speed read a tenth low, the unloading was measured as 1.03 and the probe did not run.
	EscReading escs[4] {{2005.f, 0.f, true}, {1882.f, 0.f, true}, {2005.f, 0.f, true}, {1882.f, 0.f, true}};
	RotorSpeed rotors;
	const float before = rotors.update(escs, 4, true, DT);
	EXPECT_FLOAT_EQ(before, 1943.5f);

	// the rotors 5 % up and one ESC far off them, in one cycle
	for (EscReading &esc : escs) {
		esc.speed *= 1.05f;
	}

	escs[3].speed = 3000.f;
	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 1.05f * before, 1.f);
	EXPECT_EQ(rotors.used(), 0b0111);
	// further up, and the ESC back with the others
	escs[0].speed = 1.11f * 2005.f;
	escs[1].speed = 1.11f * 1882.f;
	escs[2].speed = 1.11f * 2005.f;
	escs[3].speed = 1.11f * 1882.f;
	EXPECT_NEAR(rotors.update(escs, 4, true, DT), 1.11f * before, 1.f);
	EXPECT_EQ(rotors.used(), 0b1111);
	EXPECT_NEAR(rotors.scale(), 1.f, 1e-3f);

	// nothing for a few cycles and then another set of ESCs: the same
	escs[0].speed = 4000.f;
	escs[1].speed = 1000.f;
	rotors.update(escs, 4, true, DT);
	rotors.update(escs, 4, true, DT);
	escs[0].speed = 1.2f * 2005.f;
	escs[1].online = false;
	escs[2].speed = 1.2f * 2005.f;
	escs[3].speed = 1.2f * 1882.f;
	const float after = rotors.update(escs, 4, true, DT);
	EXPECT_EQ(rotors.used(), 0b1101);
	// by the three ESCs in both sets, whose median went from 1.11 x 2005 to 1.2 x 2005
	EXPECT_NEAR(after, 1.11f * before * (1.2f / 1.11f), 1.f);
}

TEST(CeilingPerchLogic, RotorSpeedDropsItsRescalingAfterAGap)
{
	// One ESC out: the speed goes on, rescaled by 3 %. Then nothing for longer than is bridged, and all four back.
	// Regression: the 3 % stayed for the rest of the perch, and read as a leak in the seal.
	EscReading escs[4] {{2005.f, 0.f, true}, {1882.f, 0.f, true}, {2005.f, 0.f, true}, {1882.f, 0.f, true}};
	RotorSpeed rotors;
	rotors.update(escs, 4, true, DT);
	escs[1].online = false;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	ASSERT_LT(rotors.scale(), 0.98f);
	escs[0].online = false;

	for (float t = 0.f; t < 2.f * RotorSpeed::BRIDGE_TIME; t += DT) {
		rotors.update(escs, 4, true, DT);
	}

	EXPECT_FALSE(std::isfinite(rotors.update(escs, 4, true, DT)));
	escs[0].online = true;
	escs[1].online = true;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	EXPECT_FLOAT_EQ(rotors.scale(), 1.f);
}

TEST(CeilingPerchLogic, RotorSpeedEasesItsRescalingOutWithEveryEscBack)
{
	// An ESC drops out with the rotors in two pairs 6 % apart (rescaled by 3 %), and comes back with them even:
	// there is no step to make up for then, and the 3 % stay. They ease out over the next seconds, slowly against
	// the speed loop and the seal monitor. Regression: they stayed for the rest of the perch.
	EscReading escs[4] {{2005.f, 0.f, true}, {1882.f, 0.f, true}, {2005.f, 0.f, true}, {1882.f, 0.f, true}};
	RotorSpeed rotors;
	rotors.update(escs, 4, true, DT);
	escs[1].online = false;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);

	for (EscReading &esc : escs) {
		esc.speed = 2005.f;
	}

	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	escs[1].online = true;
	EXPECT_FLOAT_EQ(rotors.update(escs, 4, true, DT), 1943.5f);
	const float after_a_cycle = rotors.update(escs, 4, true, DT);
	EXPECT_GT(after_a_cycle, 1943.5f);
	EXPECT_LT(after_a_cycle, 1943.5f + 2005.f * 2.f * RotorSpeed::RELAX_RATE * DT);
	float speed = after_a_cycle;

	for (float t = 0.f; t < 2.f; t += DT) {
		speed = rotors.update(escs, 4, true, DT);
	}

	EXPECT_FLOAT_EQ(speed, 2005.f);
	EXPECT_FLOAT_EQ(rotors.scale(), 1.f);
	// with one ESC still out it stays: there is nothing to ease it to
	escs[1].speed = 1882.f;
	escs[3].speed = 1882.f;
	rotors.update(escs, 4, true, DT);
	escs[2].online = false;
	rotors.update(escs, 4, true, DT);
	const float scale = rotors.scale();
	EXPECT_GT(scale, 1.02f);

	for (float t = 0.f; t < 1.f; t += DT) {
		rotors.update(escs, 4, true, DT);
	}

	EXPECT_FLOAT_EQ(rotors.scale(), scale);
}

namespace
{
SpeedReference referenceOf(int samples, float speed, float thrust, float wobble = 0.f)
{
	SpeedReference reference;

	for (int i = 0; i < samples; i++) {
		reference.add(speed * (1.f + ((i % 2) ? wobble : -wobble)), thrust);
	}

	return reference;
}
} // namespace

TEST(CeilingPerchLogic, SpeedReferenceWantsEnoughSteadySamples)
{
	// regression: one sample of the climb was taken as the reference
	EXPECT_FALSE(referenceOf(1, 1950.f, 0.19f).valid());
	EXPECT_FALSE(referenceOf(49, 1950.f, 0.19f).valid());
	const SpeedReference steady = referenceOf(50, 1950.f, 0.19f, 0.02f);
	EXPECT_TRUE(steady.valid());
	EXPECT_NEAR(steady.speed(), 1950.f, 1.f);
	EXPECT_NEAR(steady.thrust(), 0.19f, 1e-5f);
	// a speed that wandered is no reference
	const SpeedReference wandering = referenceOf(200, 1950.f, 0.19f, 0.2f);
	EXPECT_TRUE(wandering.enough());
	EXPECT_FALSE(wandering.valid());
	EXPECT_FALSE(std::isfinite(wandering.speed()));
	// samples without a speed do not count
	SpeedReference none;

	for (int i = 0; i < 100; i++) {
		none.add(NAN, 0.19f);
		none.add(0.f, 0.19f);
	}

	EXPECT_EQ(none.count(), 0);
}

TEST(CeilingPerchLogic, SpeedReferenceFromTheClimbElseTheHover)
{
	const SpeedReference climb = referenceOf(200, 1954.f, 0.189f);
	const SpeedReference hover = referenceOf(300, 1949.f, 0.187f);
	const SpeedReference short_climb = referenceOf(4, 1971.f, 0.192f);
	const SpeedReference nothing;

	EXPECT_TRUE(chooseSpeedReference(climb, hover).source == SpeedReferenceSource::Climb);
	EXPECT_FLOAT_EQ(chooseSpeedReference(climb, hover).speed, climb.speed());
	EXPECT_TRUE(chooseSpeedReference(climb, nothing).source == SpeedReferenceSource::Climb);

	// regression: a climb that ended at once left no reference, and every closed-loop feature off, with the
	// take-off hover just flown
	const SpeedReferenceChoice from_hover = chooseSpeedReference(short_climb, hover);
	EXPECT_TRUE(from_hover.source == SpeedReferenceSource::Hover);
	EXPECT_FLOAT_EQ(from_hover.speed, hover.speed());
	EXPECT_FLOAT_EQ(from_hover.thrust, hover.thrust());
}

TEST(CeilingPerchLogic, SpeedReferenceSaysWhyThereIsNone)
{
	const SpeedReference hover = referenceOf(300, 1949.f, 0.187f);
	const SpeedReference short_climb = referenceOf(4, 1971.f, 0.192f);
	const SpeedReference nothing;
	// 1.3 times the hover's speed on 1.01 times its thrust: not what the thrust implies
	const SpeedReference wrong = referenceOf(200, 2534.f, 0.189f);
	const SpeedReference wandering = referenceOf(200, 1950.f, 0.19f, 0.2f);

	EXPECT_TRUE(chooseSpeedReference(nothing, nothing).source == SpeedReferenceSource::NoTelemetry);
	EXPECT_TRUE(chooseSpeedReference(short_climb, nothing).source == SpeedReferenceSource::TooShort);
	EXPECT_TRUE(chooseSpeedReference(wandering, nothing).source == SpeedReferenceSource::Unsteady);
	const SpeedReferenceChoice disagree = chooseSpeedReference(wrong, hover);
	EXPECT_TRUE(disagree.source == SpeedReferenceSource::Disagree);
	EXPECT_FALSE(std::isfinite(disagree.speed));
	EXPECT_FALSE(std::isfinite(chooseSpeedReference(nothing, nothing).speed));
}

TEST(CeilingPerchLogic, ResetCounterSeesTheEstimatorsResets)
{
	ResetCounter counter;
	EXPECT_FALSE(counter.changed(7)); // wherever it stands when first looked at
	EXPECT_FALSE(counter.changed(7));
	EXPECT_TRUE(counter.changed(8));
	EXPECT_FALSE(counter.changed(8));
	EXPECT_TRUE(counter.changed(0)); // it wraps
}

TEST(CeilingPerchLogic, HoverThrustAfterThePerchFollowsTheOneBefore)
{
	// the brake's measurement in the flights: 0.182 after a climb on 0.189
	EXPECT_TRUE(hoverThrustFollows(0.182f, 0.189f));
	// a battery that sagged over a long perch
	EXPECT_TRUE(hoverThrustFollows(0.26f, 0.189f));
	// measured with the ceiling still carrying weight, or on a bump: not the vehicle's
	EXPECT_FALSE(hoverThrustFollows(0.12f, 0.189f));
	EXPECT_FALSE(hoverThrustFollows(0.35f, 0.189f));
	EXPECT_FALSE(hoverThrustFollows(NAN, 0.189f));
	EXPECT_FALSE(hoverThrustFollows(0.182f, NAN));
	EXPECT_FALSE(hoverThrustFollows(0.182f, 0.f));
}

TEST(CeilingPerchLogic, BatteryReserveWantsFreshData)
{
	BatteryReserve battery;
	// regression: no battery data read as "not low", and a perch held until told stayed up until the brown-out
	EXPECT_TRUE(battery.low(0.f, 0.15f));
	EXPECT_FALSE(battery.fresh(0.f));
	EXPECT_FLOAT_EQ(battery.remaining(), -1.f);
	battery.reading(0.8f, false);
	EXPECT_TRUE(battery.fresh(1.f));
	EXPECT_FALSE(battery.low(1.f, 0.15f));
	// the data stopping counts as the reserve reached
	EXPECT_TRUE(battery.low(BatteryReserve::TIMEOUT + 0.1f, 0.15f));
	// at the reserve, and critical whatever the reserve
	battery.reading(0.15f, false);
	EXPECT_TRUE(battery.low(0.f, 0.15f));
	EXPECT_FALSE(battery.low(0.f, 0.f));
	battery.reading(0.5f, true);
	EXPECT_TRUE(battery.low(0.f, 0.f));
	// A battery that does not say its charge is no data: its message does not count, and the age runs on.
	// Regression: -1 read as a charge above every reserve, with no warning to come from it either.
	BatteryReserve unknown;
	EXPECT_FALSE(unknown.reading(-1.f, false));
	EXPECT_FALSE(unknown.reading(NAN, false));
	EXPECT_FALSE(unknown.fresh(0.f));
	EXPECT_TRUE(unknown.low(0.f, 0.15f));
	EXPECT_TRUE(unknown.reading(0.f, false));
	EXPECT_TRUE(unknown.fresh(0.f));
}

TEST(CeilingPerchLogic, CatchHeightFromTheMedianOfReadingsThatFit)
{
	// let go at z = -2.90 (down positive); the catch is to hold 0.45 m under the ceiling
	const float catch_gap = 0.45f;
	const float max_gap = 4.f;
	CatchHeight height;
	EXPECT_FALSE(height.update(true, true, 0.10f, max_gap, 0.10f, -2.80f, catch_gap));
	EXPECT_FALSE(height.update(false, true, 0.10f, max_gap, 0.10f, -2.80f, catch_gap)); // the same reading again
	EXPECT_FALSE(height.update(true, true, 0.13f, max_gap, 0.12f, -2.78f, catch_gap));
	EXPECT_TRUE(height.update(true, true, 0.15f, max_gap, 0.15f, -2.75f, catch_gap));
	// each puts the ceiling at z = -2.90 or -2.91: held 0.45 m under it
	EXPECT_NEAR(height.z(), -2.90f + catch_gap, 0.011f);
	// placed once
	EXPECT_TRUE(height.update(true, true, 1.f, max_gap, 1.f, -1.90f, catch_gap));
	EXPECT_NEAR(height.z(), -2.90f + catch_gap, 0.011f);
}

TEST(CeilingPerchLogic, EstimatorResetsReachWhatIsUnderWay)
{
	// The vertical speed estimate reset by 0.3 m/s down in a release: the vehicle has not begun to fall.
	// Regression: the speed the release began on was a copy the reset did not reach, and the step read as a fall.
	Release::Config config = releaseConfig();
	Release stepped;
	stepped.start(config, 0.f);
	float t = 0.f;
	EXPECT_EQ(releaseUntil(stepped, t, 0.5f, true, true, 0.f, true, 0.3f), Release::State::LetGo);
	Release followed;
	followed.start(config, 0.f);
	followed.speedReset(0.3f);
	t = 0.f;
	EXPECT_EQ(releaseUntil(followed, t, 0.5f, true, true, 0.f, true, 0.3f), Release::State::Releasing);

	// the height estimate reset by 1 m between the catch's readings: they still agree on the ceiling
	const float catch_gap = 0.45f;
	CatchHeight height;
	EXPECT_FALSE(height.update(true, true, 0.10f, 4.f, 0.10f, -2.80f, catch_gap));
	EXPECT_FALSE(height.update(true, true, 0.13f, 4.f, 0.12f, -2.78f, catch_gap));
	height.heightReset(1.f);
	EXPECT_TRUE(height.update(true, true, 0.15f, 4.f, 0.15f, -1.75f, catch_gap));
	EXPECT_NEAR(height.z(), -1.90f + catch_gap, 0.011f);
	height.heightReset(-1.f);
	EXPECT_NEAR(height.z(), -2.90f + catch_gap, 0.011f);
}

TEST(CeilingPerchLogic, CatchHeightNotFromAReadingThatCannotBe)
{
	const float catch_gap = 0.45f;
	const float max_gap = 4.f;
	CatchHeight height;

	// regression: "no target" reported as the sensor's maximum placed the catch 3.5 m up, into the ceiling
	for (int i = 0; i < 10; i++) {
		EXPECT_FALSE(height.update(true, true, 4.f, max_gap, 0.1f, -2.8f, catch_gap));
	}

	// a reading that does not fit the drop since the release (a glitch, something passing over the sensor)
	EXPECT_FALSE(height.update(true, true, 1.5f, max_gap, 0.1f, -2.8f, catch_gap));
	// still at the ceiling, an invalid one, one without a height to go with it
	EXPECT_FALSE(height.update(true, true, 0.02f, max_gap, 0.02f, -2.88f, catch_gap));
	EXPECT_FALSE(height.update(true, false, 0.2f, max_gap, 0.2f, -2.7f, catch_gap));
	EXPECT_FALSE(height.update(true, true, 0.2f, max_gap, 0.2f, NAN, catch_gap));
	EXPECT_FALSE(height.placed());
	EXPECT_FALSE(std::isfinite(height.z()));

	// one outlier among good ones does not move the median
	height.reset();
	height.update(true, true, 0.10f, max_gap, 0.10f, -2.80f, catch_gap);
	height.update(true, true, 0.29f, max_gap, 0.12f, -2.78f, catch_gap); // fits by 0.17 m, and is wrong
	EXPECT_TRUE(height.update(true, true, 0.15f, max_gap, 0.15f, -2.75f, catch_gap));
	EXPECT_NEAR(height.z(), -2.90f + catch_gap, 0.011f);

	// without a height estimate to check against, the readings alone
	height.reset();
	height.update(true, true, 0.10f, NAN, NAN, -2.80f, catch_gap);
	height.update(true, true, 0.12f, NAN, NAN, -2.78f, catch_gap);
	EXPECT_TRUE(height.update(true, true, 0.15f, NAN, NAN, -2.75f, catch_gap));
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

TEST(CeilingPerchLogic, HoldDoesNotDetachOnOneReading)
{
	// sealed on the default hold, the rotors at their target: one reading of 15 mm at 5 s, the sensor at 30 Hz.
	// Before, that reading was a detachment.
	PerchHold hold;
	hold.start(speedHold(), 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_valid = true;
	in.speed = 0.85f;
	in.down_speed_valid = true;
	bool detached = false;
	float next_reading = 0.f;
	bool wrong = false;

	for (in.time = 0.f; in.time < 10.f; in.time += DT) {
		in.gap_new = in.time >= next_reading;

		if (in.gap_new) {
			next_reading += 1.f / 30.f;
			wrong = (in.time >= 5.f) && (in.time < 5.f + 1.f / 30.f);
		}

		in.gap = wrong ? 0.015f : 0.f;
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_FALSE(detached);
	EXPECT_EQ(hold.topups(), 0);
}

TEST(CeilingPerchLogic, HoldSaysWhyItToppedUp)
{
	// moving down, the gap closed: a top-up for the movement, not for the gap
	PerchHold hold;
	hold.start(speedHold(), 1.f, 1.2f);
	PerchHold::Input in{};
	in.gap_new = true;
	in.gap_valid = true;
	in.gap = 0.f;
	in.speed = 0.85f;
	in.down_speed_valid = true;
	uint16_t events = 0;

	for (in.time = 0.f; in.time < 3.f; in.time += DT) {
		in.down_speed = (in.time > 2.f) ? 0.15f : 0.f;
		hold.update(in);
		events |= hold.events();
	}

	EXPECT_TRUE(events & PerchHold::EVENT_TOPUP_DOWN);
	EXPECT_FALSE(events & PerchHold::EVENT_TOPUP_GAP);
}

TEST(CeilingPerchLogic, FallSpeedReadsAFallAsFastAsTheEstimate)
{
	// let go on 0.65 of hover: 3.4 m/s^2 down. The detachment (0.3 m/s for 0.1 s) is called within a quarter second.
	FallSpeed fall;
	DetachDetector detector;
	fall.reset();
	float t = 0.f;

	for (; t < 5.f; t += DT) {
		EXPECT_FALSE(detector.update(t, false, false, NAN, fall.update(t, true, 0.02f), false)); // 2 cm/s at rest
	}

	const float t_fall = t;
	float t_detach = NAN;

	for (; t < t_fall + 1.f; t += DT) {
		if (detector.update(t, false, false, NAN, fall.update(t, true, 0.02f + 3.4f * (t - t_fall)), false)) {
			t_detach = t - t_fall;
			break;
		}
	}

	ASSERT_TRUE(std::isfinite(t_detach));
	EXPECT_LT(t_detach, 0.25f);
	EXPECT_GT(t_detach, 0.1f);
}

TEST(CeilingPerchLogic, FallSpeedTakesOutWhatTheEstimateReadsAtRest)
{
	// an estimate reading 5 cm/s down on a vehicle that is still: gone from the fall's speed, and known
	FallSpeed fall;
	fall.reset();
	float speed = NAN;

	for (float t = 0.f; t < 3.f; t += DT) {
		speed = fall.update(t, true, 0.05f);
	}

	EXPECT_NEAR(speed, 0.f, 0.002f);
	EXPECT_NEAR(fall.atRest(), 0.05f, 0.002f);
	EXPECT_TRUE(fall.settled(3.f));
	EXPECT_FALSE(fall.settled(1.f));
}

TEST(CeilingPerchLogic, FallSpeedDoesNotFollowTheEstimatorFollowingTheFloor)
{
	// Flown: a 0.3 m box put under a sealed vehicle. The estimator took the range and its speed went to 0.095 m/s
	// in 2 s, came back over 5 s, then the same the other way when the box left. The vehicle had not moved: no
	// top-up (0.1 m/s).
	FallSpeed fall;
	fall.reset();
	float worst = 0.f;

	for (float t = 0.f; t < 30.f; t += DT) {
		float estimate = 0.f;

		if ((t > 5.f) && (t <= 7.f)) {
			estimate = 0.095f * (t - 5.f) / 2.f;

		} else if ((t > 7.f) && (t <= 12.f)) {
			estimate = 0.095f * (12.f - t) / 5.f;

		} else if ((t > 12.f) && (t <= 14.f)) {
			estimate = -0.095f * (t - 12.f) / 2.f;

		} else if ((t > 14.f) && (t <= 19.f)) {
			estimate = -0.095f * (19.f - t) / 5.f;
		}

		const float speed = fall.update(t, true, estimate);
		worst = (std::fabs(speed) > worst) ? std::fabs(speed) : worst;
	}

	EXPECT_LT(worst, 0.05f);
}

TEST(CeilingPerchLogic, FallSpeedStartsAtRestNotAtTheClimb)
{
	// Contact is called with the estimate still reading the last of the climb, 0.3 m/s up for 30 ms. Started on
	// that reading, the vehicle stopping would read as a fall of 0.3 m/s.
	FallSpeed fall;
	fall.reset();
	float worst_down = 0.f;

	for (float t = 0.f; t < 3.f; t += DT) {
		const float speed = fall.update(t, true, (t < 0.03f) ? -0.3f : 0.f);
		worst_down = (speed > worst_down) ? speed : worst_down;
	}

	EXPECT_LT(worst_down, 0.03f);
}

TEST(CeilingPerchLogic, FallSpeedKeepsASinkFasterThanAnEstimateReadsAtRest)
{
	// a steady 0.4 m/s down is not what an estimate reads at rest: it stays a movement
	FallSpeed fall;
	fall.reset();
	float speed = NAN;

	for (float t = 0.f; t < 10.f; t += DT) {
		speed = fall.update(t, true, 0.4f);
	}

	EXPECT_GT(speed, 0.2f);
}

TEST(CeilingPerchLogic, FallSpeedNoneWithoutAnEstimateAndThroughAReset)
{
	FallSpeed fall;
	fall.reset();

	for (float t = 0.f; t < 2.f; t += DT) {
		EXPECT_FLOAT_EQ(fall.update(t, false, 1.f), 0.f);
		EXPECT_FLOAT_EQ(fall.update(t, true, NAN), 0.f);
	}

	// the estimate's speed reset by 0.1 m/s: its reading at rest goes along, the vehicle has not moved
	for (float t = 2.f; t < 5.f; t += DT) {
		fall.update(t, true, 0.02f);
	}

	fall.speedReset(0.1f);
	EXPECT_NEAR(fall.update(5.f, true, 0.12f), 0.f, 0.005f);
	fall.speedReset(NAN);
	EXPECT_NEAR(fall.update(5.01f, true, 0.12f), 0.f, 0.005f);
}

TEST(CeilingPerchLogic, FallSpeedQuietOnANoisyEstimate)
{
	// ten minutes of an estimate with 3 cm/s of noise and a slow wander: never a top-up's 0.1 m/s
	FallSpeed fall;
	fall.reset();
	unsigned seed = 7;
	float worst = 0.f;

	for (float t = 0.f; t < 600.f; t += DT) {
		const float speed = fall.update(t, true, 0.03f * noise(seed) + 0.04f * std::sin(0.2f * t));
		worst = (std::fabs(speed) > worst) ? std::fabs(speed) : worst;
	}

	EXPECT_LT(worst, 0.1f);
}

namespace
{
/// The estimate's bias against a floor that steps: the worst the bias reads, the estimate being right.
float worstBiasOverSteps(float step, float rate, unsigned seed, int *steps = nullptr)
{
	SpeedBias bias;
	float t = 0.f;
	float next_reading = 0.f;
	float worst = 0.f;

	while (t < 60.f) {
		bias.integrate(DT, 0.f, true); // hovering, the estimate right

		if (t >= next_reading) {
			// a floor 2.9 m under the vehicle; from 20 s to 40 s something `step` high stands on it
			const float floor = ((t > 20.f) && (t < 40.f)) ? step : 0.f;
			bias.reading(2.9f - floor + 0.02f * noise(seed));
			next_reading += 1.f / rate;
		}

		if (bias.valid()) {
			worst = (std::fabs(bias.bias()) > worst) ? std::fabs(bias.bias()) : worst;
		}

		t += DT;
	}

	if (steps != nullptr) {
		*steps = bias.steps();
	}

	return worst;
}
} // namespace

TEST(CeilingPerchLogic, SpeedBiasTakesOutTheFloorStepping)
{
	// somebody walks under the vehicle and out again. Filtered as drift, 1.7 m read as 0.44 m/s.
	int steps = 0;
	EXPECT_LT(worstBiasOverSteps(0.3f, 15.f, 1, &steps), 0.03f);
	EXPECT_EQ(steps, 2);
	EXPECT_LT(worstBiasOverSteps(1.2f, 15.f, 2), 0.03f);
	EXPECT_LT(worstBiasOverSteps(1.7f, 15.f, 3), 0.03f);
	EXPECT_LT(worstBiasOverSteps(1.7f, 30.f, 4), 0.03f);
	// no step, only the sensor's noise: nothing taken out
	EXPECT_LT(worstBiasOverSteps(0.f, 15.f, 5, &steps), 0.03f);
	EXPECT_EQ(steps, 0);
}

TEST(CeilingPerchLogic, SpeedBiasStillFindsTheBiasOverSteps)
{
	// the estimate 0.3 m/s off over the same floor: found, steps or not (between two readings it comes to 2 cm)
	SpeedBias bias;
	float height = 0.f;
	float t = 0.f;
	float next_reading = 0.f;
	unsigned seed = 3;

	while (t < 30.f) {
		const float climb = 0.2f;
		height += climb * DT;
		bias.integrate(DT, climb + 0.3f, true);

		if (t >= next_reading) {
			const float floor = (t > 15.f) ? 0.8f : 0.f;
			bias.reading(height - floor + 0.02f * noise(seed));
			next_reading += 1.f / 15.f;
		}

		t += DT;
	}

	ASSERT_TRUE(bias.valid());
	EXPECT_NEAR(bias.bias(), 0.3f, 0.05f);
	EXPECT_EQ(bias.steps(), 1);
}

TEST(CeilingPerchLogic, CeilingHeightOnlyOfThisPerchAndNotOld)
{
	CeilingHeight ceiling;
	EXPECT_FALSE(std::isfinite(ceiling.z(0.f)));

	// 0.3 m over a vehicle on the ground
	ceiling.reading(10.f, 0.f, 0.3f);
	EXPECT_FLOAT_EQ(ceiling.z(10.f), -0.3f);
	EXPECT_FLOAT_EQ(ceiling.z(13.f), -0.3f);
	// read too long ago
	EXPECT_FALSE(std::isfinite(ceiling.z(13.1f)));
	// a time before the reading is no age
	EXPECT_FALSE(std::isfinite(ceiling.z(9.f)));

	// the estimator's height reset goes along
	ceiling.reading(20.f, -1.f, 1.9f);
	ceiling.heightReset(0.5f);
	EXPECT_FLOAT_EQ(ceiling.z(20.5f), -2.4f);
	ceiling.heightReset(NAN);
	EXPECT_FLOAT_EQ(ceiling.z(20.5f), -2.4f);

	// a reading that is not a number is none
	ceiling.reading(21.f, NAN, 1.f);
	ceiling.reading(21.f, -1.f, NAN);
	EXPECT_FLOAT_EQ(ceiling.z(21.f), -2.4f);

	// a new perch
	ceiling.reset();
	EXPECT_FALSE(std::isfinite(ceiling.z(21.f)));
}

TEST(CeilingPerchLogic, ApproachCaughtUnderTheCeilingAndNeverUnderTheFloor)
{
	const float catch_gap = 0.45f;

	// far under the ceiling: where it is
	EXPECT_FLOAT_EQ(approachCatchHeight(-1.f, -2.9f, catch_gap, false, 1.f, 0.f, true), -1.f);
	// 0.1 m under it: the catch gap under the ceiling
	EXPECT_FLOAT_EQ(approachCatchHeight(-2.8f, -2.9f, catch_gap, false, 2.8f, 0.f, true), -2.45f);
	// the ceiling not known: where it is; pressing on something: the catch gap down
	EXPECT_FLOAT_EQ(approachCatchHeight(-2.f, NAN, catch_gap, false, 2.f, 0.f, true), -2.f);
	EXPECT_FLOAT_EQ(approachCatchHeight(-2.f, NAN, catch_gap, true, 2.f, 0.f, true), -1.55f);

	// Flown: a ceiling "known" 0.27 m over the ground, the vehicle 1.05 m up. The catch went 0.16 m under the floor.
	// By the downward sensor it stays 0.3 m over the floor.
	EXPECT_FLOAT_EQ(approachCatchHeight(-1.05f, -0.27f, catch_gap, false, 1.05f, 0.f, true), -0.3f);
	// without the downward sensor: 0.3 m over where it took off
	EXPECT_FLOAT_EQ(approachCatchHeight(-1.05f, -0.27f, catch_gap, false, NAN, 0.f, true), -0.3f);
	// started in the air, no downward sensor: no lower than where it started
	EXPECT_FLOAT_EQ(approachCatchHeight(-1.5f, -0.27f, catch_gap, false, NAN, -1.f, false), -1.f);

	// pressing on something 0.5 m over the floor: 0.2 m down, not 0.45
	EXPECT_FLOAT_EQ(approachCatchHeight(-2.f, NAN, catch_gap, true, 0.5f, 0.f, true), -1.8f);
	// already nearer the floor than the margin: where it is, never up
	EXPECT_FLOAT_EQ(approachCatchHeight(-0.1f, NAN, catch_gap, true, 0.1f, 0.f, true), -0.1f);
	EXPECT_FLOAT_EQ(approachCatchHeight(-0.1f, -0.27f, catch_gap, false, NAN, 0.f, true), -0.1f);
	// a start height that is not a number changes nothing
	EXPECT_FLOAT_EQ(approachCatchHeight(-2.f, NAN, catch_gap, false, NAN, NAN, false), -2.f);
}

// ---------------------------------------------------------------------------------------------------------------
// The second audit's WP10: leaks that are not there, and top-ups that raise nothing

TEST(CeilingPerchLogic, SealMonitorGoesByTheSpeedForTheThrust)
{
	// Fixed thrust with telemetry: the thrust eases from contact's 1.2 of hover to 0.8 in a second, and the rotors,
	// unloaded 1.1 times, slow with it. Told the thrust, the monitor sees no leak. Regression: it averaged the
	// speed alone, the slowing read as a shortfall, and its average does not follow a shortfall.
	SealMonitor by_thrust;
	SealMonitor by_speed;
	bool leak_by_thrust = false;
	bool leak_by_speed = false;
	float lagged = 1.2f;

	for (float t = 0.3f; t < 20.f; t += DT) {
		const float thrust = (t < 1.f) ? 1.2f - 0.4f * t : 0.8f;
		lagged += (thrust - lagged) * DT / (0.05f + DT);
		const float speed = 1.1f * std::sqrt(lagged);
		leak_by_thrust |= by_thrust.update(t, speed, NAN, std::sqrt(lagged));
		leak_by_speed |= by_speed.update(t, speed, NAN);
	}

	EXPECT_FALSE(leak_by_thrust);
	EXPECT_NEAR(by_thrust.shortfall(), 0.f, 1e-3f);
	EXPECT_TRUE(leak_by_speed); // what it did before, and still does when it is not told the thrust

	// a leak is still one: the rotors 4 % slower on the same thrust
	bool leak = false;

	for (float t = 20.f; t < 20.5f; t += DT) {
		leak |= by_thrust.update(t, 0.96f * 1.1f * std::sqrt(0.8f), NAN, std::sqrt(0.8f));
	}

	EXPECT_TRUE(leak);

	// and the seal made again is the reference from there
	by_thrust.rebase();
	leak = false;

	for (float t = 20.5f; t < 25.f; t += DT) {
		leak |= by_thrust.update(t, 0.96f * 1.1f * std::sqrt(0.8f), NAN, std::sqrt(0.8f));
	}

	EXPECT_FALSE(leak);
}

TEST(CeilingPerchLogic, HoldOnFixedThrustWithTelemetryCallsNoLeakOnItsOwnThrust)
{
	// PERCH_SPD_HOLD 0 with ESC telemetry. Flown before the fix: 44 "seal leaking" top-ups in a 16 s perch.
	HoldRun run;
	run.start(speedHold(NAN));
	run.run(30.f);
	EXPECT_EQ(run.hold.topups(), 0);
	EXPECT_EQ(run.hold.sealLeaks(), 0);
	EXPECT_NEAR(run.thrust, 0.8f, 1e-3f);

	// a bump (0.8 of hover holds against 0.35 of the weight: twice the usual push): topped up, sealed again, and
	// that is all
	run.run(run.t + BUMP_TIME, 2.f * BUMP);
	run.run(run.t + 20.f);
	EXPECT_GE(run.hold.topups(), 1);
	EXPECT_LE(run.hold.topups(), 2);
	EXPECT_EQ(run.detached, 0);

	// and a leak is still seen: the seal gone from the rotors
	const int leaks = run.hold.sealLeaks();
	run.plant.unload = 1.f;
	run.run(run.t + 0.3f);
	EXPECT_GT(run.hold.sealLeaks(), leaks);
}

TEST(CeilingPerchLogic, HoldOnItsFloorTakesTheSpeedTheFloorGivesForItsTarget)
{
	// A ceiling that unloads the rotors 1.5 times: on the least thrust the hold may give, 0.48 of hover, they turn
	// at 1.04 of the climb's speed, over the 0.85 held. Regression: the target stayed where nothing was held to
	// it, the monitor fell back on its own average, a bump set off top-up after top-up (34 in a minute), each
	// raising a target that could not go over 1 and so raised no thrust.
	HoldRun run;
	run.plant.unload = 1.5f;
	PerchHold::Config config = speedHold(0.85f);
	config.floor = 0.48f;
	run.start(config);
	run.run(10.f);
	const float floor_speed = 1.5f * std::sqrt(0.48f);
	EXPECT_EQ(run.floor_holds, 1);
	EXPECT_NEAR(run.hold.speedTarget(), floor_speed + PerchHold::FLOOR_TARGET_MARGIN, 0.005f);
	EXPECT_GT(run.hold.targetMax(), floor_speed + 0.2f);
	EXPECT_GE(run.thrust, 0.48f);
	EXPECT_LT(run.thrust, 0.51f);
	EXPECT_EQ(run.hold.topups(), 0);

	// a bump: a top-up or two, and the hold is over the floor for it
	run.run(run.t + BUMP_TIME, BUMP);
	run.run(run.t + 60.f);
	EXPECT_GE(run.hold.topups(), 1);
	EXPECT_LE(run.hold.topups(), 2);
	EXPECT_EQ(run.detached, 0);
	EXPECT_GT(run.hold.speedTarget(), floor_speed + PerchHold::FLOOR_TARGET_MARGIN + 0.5f * PerchHold::TOPUP_STEP);
	EXPECT_GT(run.thrust, 0.49f);
	EXPECT_EQ(run.floor_holds, 1);

	// the seal gone from the rotors shows against the target now
	const int leaks = run.hold.sealLeaks();
	run.plant.unload = 1.f;
	run.run(run.t + 0.3f);
	EXPECT_GT(run.hold.sealLeaks(), leaks);
}

TEST(CeilingPerchLogic, HoldTargetMayStandOverTheClimbsSpeedOnlyWhereTheRotorsUnloadThatMuch)
{
	// not known yet: the climb's speed
	PerchHold fresh;
	fresh.start(speedHold(0.85f), CONTACT_THRUST, 1.2f);
	EXPECT_FLOAT_EQ(fresh.targetMax(), 1.f);

	// unloaded 1.2 times, contact at 1.2 of hover: sealed, that thrust turns them at 1.2 * sqrt(1.2)
	HoldRun run;
	run.start(speedHold(0.85f));
	run.run(5.f);
	EXPECT_NEAR(run.hold.targetMax(), 1.2f * std::sqrt(CONTACT_THRUST), 0.03f);

	// top-ups raise the target, never past it and never down
	for (int i = 0; i < 40; i++) {
		run.run(run.t + BUMP_TIME, BUMP);
		run.run(run.t + 4.f);
	}

	EXPECT_LE(run.hold.speedTarget(), run.hold.targetMax() + 1e-4f);
	EXPECT_GT(run.hold.speedTarget(), 0.85f);
}

TEST(CeilingPerchLogic, HoldTopUpsRaiseTheThrustWhenTheLoopHasHadNoSpeed)
{
	// A speed to hold, and no rotor speed since contact (telemetry lost in the creep). Regression: the top-ups
	// raised the target, which nothing was held to, and the thrust stayed where it was however often it leaked.
	HoldRun run;
	run.start(speedHold(0.85f));
	run.run(5.f, 0.f, false);
	EXPECT_NEAR(run.thrust, 0.8f, 1e-3f);

	for (int i = 0; i < 2; i++) {
		run.run(run.t + BUMP_TIME, 2.f * BUMP, false);
		run.run(run.t + 4.f, 0.f, false);
	}

	EXPECT_GE(run.hold.topups(), 2);
	EXPECT_GT(run.hold.holdStep(), 0.03f);
	EXPECT_GT(run.thrust, 0.83f);
	EXPECT_FLOAT_EQ(run.hold.speedTarget(), 0.85f);
}

TEST(CeilingPerchLogic, HoldEasesBackFromATopUpWithoutTheSpeedLoop)
{
	// No telemetry: the top-up ends and the thrust goes back to the hold. Regression: in one cycle, 0.4 of hover
	// on a seal just made again; with the speed loop it comes back over a second.
	HoldRun run;
	run.start(speedHold(NAN));
	run.run(5.f, 0.f, false);
	run.run(run.t + BUMP_TIME, 2.f * BUMP, false);
	float last = run.thrust;
	float largest_fall = 0.f;
	float highest = 0.f;

	for (float until = run.t + DT; until < 15.f; until += DT) {
		run.run(until, 0.f, false);
		largest_fall = (last - run.thrust > largest_fall) ? last - run.thrust : largest_fall;
		highest = (run.thrust > highest) ? run.thrust : highest;
		last = run.thrust;
	}

	ASSERT_EQ(run.hold.topups(), 1);
	EXPECT_NEAR(highest, CONTACT_THRUST, 1e-3f); // it did top up to contact's thrust
	EXPECT_LT(largest_fall, 0.02f);
	EXPECT_NEAR(run.thrust, 0.8f + run.hold.holdStep(), 1e-3f);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldTakesTheOffsetWhereTheTopUpGapIsSmall)
{
	// PERCH_TOPUP_GAP 1 mm and a sensor that reads 1.5 mm sealed. Regression: 1.5 mm was over the gap that starts
	// a top-up and under the 2 mm that ends one as sealed, so the offset was never taken: 96 top-ups in 30 s.
	PerchHold hold;
	PerchHold::Config config{};
	config.hold = 0.8f;
	config.topup_gap = 0.001f;
	hold.start(config, CONTACT_THRUST, NAN);
	PerchHold::Input in{};
	in.thrust = 0.8f;
	in.gap_new = true;
	in.gap_valid = true;
	in.gap = 0.0015f;
	in.down_speed_valid = true;
	bool detached = false;

	for (in.time = 0.f; in.time < 30.f; in.time += DT) {
		hold.update(in);
		detached |= (hold.events() & PerchHold::EVENT_DETACHED) != 0;
	}

	EXPECT_EQ(hold.topups(), 1);
	EXPECT_NEAR(hold.gapBaseline(), 0.0015f, 1e-4f);
	EXPECT_FALSE(detached);
}

TEST(CeilingPerchLogic, HoldKeepsTheLoopsThrustWhenTelemetryGoesWhileEasingBack)
{
	// A release that did not let go (0.7 s on 0.46 of hover, which this seal holds); the hold eases back, and
	// 0.2 s into that the telemetry is lost. Regression: "the last thrust" was the ease's own, near the release's,
	// and the hold stayed there.
	HoldRun run;
	run.start(speedHold(0.95f));
	run.run(10.f);
	const float before = run.thrust;
	ASSERT_NEAR(before, 0.63f, 0.02f);

	for (int i = 0; i < 70; i++) {
		run.plant.step(DT, 0.46f);
		run.t += DT;
	}

	ASSERT_FLOAT_EQ(run.plant.gap, 0.f);
	run.hold.resume(run.t, 0.46f);
	run.run(run.t + 0.2f);
	run.run(30.f, 0.f, false);
	EXPECT_NEAR(run.thrust, before, 0.04f);
	EXPECT_EQ(run.detached, 0);
}

TEST(CeilingPerchLogic, HoldTakesTheSealMadeAgainForItsReference)
{
	// Fixed thrust with telemetry. The vehicle is knocked and seats a little differently: the rotors turn 5 % slower
	// than before on the same thrust, and stay so. A leak, a top-up, the gap read closed: sealed again. What they
	// turn at now is what this seal has them turn at. Without that the shortfall stood, and since the average does
	// not follow a shortfall, every return from a top-up was the next leak.
	HoldRun run;
	run.start(speedHold(NAN));
	run.run(10.f);
	ASSERT_EQ(run.hold.topups(), 0);
	run.plant.unload = 1.14f;
	run.run(40.f);
	EXPECT_EQ(run.hold.topups(), 1);
	EXPECT_EQ(run.hold.sealLeaks(), 1);
	EXPECT_EQ(run.detached, 0);

	// and from there a leak is one again
	run.plant.unload = 1.f;
	run.run(run.t + 0.3f);
	EXPECT_EQ(run.hold.sealLeaks(), 2);
}
