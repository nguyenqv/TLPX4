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
 * Test the zero horizontal velocity fused while the vehicle is held still by a contact in the air
 * (perched on a ceiling)
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"


// 3 m above the floor on a range finder and optical flow, in the air: velocity-only horizontal aiding
static void startAidedInAir(const std::shared_ptr<Ekf> &ekf, SensorSimulator &sim, EkfWrapper &wrapper)
{
	ekf->flowSource(0).setLimits(5.f, 0.f, 50.f);
	ekf->init(0);
	sim.runSeconds(0.1);
	ekf->set_in_air_status(false);
	ekf->set_vehicle_at_rest(true);
	sim.runSeconds(7);

	const float distance = 3.f;
	sim._trajectory[2].setCurrentPosition(-distance);
	sim._rng.setData(distance, 100);
	sim._rng.setLimits(0.1f, 9.f);
	sim.startRangeFinder();
	sim._flow.setData(sim._flow.dataAtRest());
	wrapper.enableFlowFusion();
	sim.startFlow();

	ekf->set_in_air_status(true);
	ekf->set_vehicle_at_rest(false);
	sim.runSeconds(10);
}

static float horizontalPositionVariance(const std::shared_ptr<Ekf> &ekf)
{
	const Vector3f var = ekf->getPositionVariance();
	return var(0) + var(1);
}

class EkfHeldByContactTest : public ::testing::Test
{
public:

	EkfHeldByContactTest(): ::testing::Test(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	void SetUp() override { startAidedInAir(_ekf, _sensor_simulator, _ekf_wrapper); }
};

TEST_F(EkfHeldByContactTest, horizontalPositionVarianceGrowsWithoutTheContact)
{
	// GIVEN: velocity-only horizontal aiding, not held
	const float var_start = horizontalPositionVariance(_ekf);

	// WHEN: five minutes still in the air
	_sensor_simulator.runSeconds(300);

	// THEN: the horizontal position's variance grows (what a perch looked like before)
	EXPECT_GT(horizontalPositionVariance(_ekf), 4.f * var_start);
}

TEST_F(EkfHeldByContactTest, horizontalPositionVarianceBoundedWhileHeld)
{
	// GIVEN: velocity-only horizontal aiding
	const float var_start = horizontalPositionVariance(_ekf);

	// WHEN: held by a contact for five minutes
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(300);

	// THEN: the horizontal position's variance stays near where it was (it still creeps up: the zero velocity is
	// fused with a finite noise) and the horizontal velocity is zero
	EXPECT_LT(horizontalPositionVariance(_ekf), 2.f * var_start);
	EXPECT_LT(_ekf->getVelocity().xy().norm(), 0.01f);
	EXPECT_LT(_ekf->getVelocityVariance()(0), sq(0.05f));
}

TEST_F(EkfHeldByContactTest, heldGrowsFarLessThanFree)
{
	// GIVEN: the same vehicle twice, one held by a contact
	std::shared_ptr<Ekf> ekf_free = std::make_shared<Ekf>();
	SensorSimulator sim_free(ekf_free);
	EkfWrapper wrapper_free(ekf_free);
	startAidedInAir(ekf_free, sim_free, wrapper_free);
	const float var_held_start = horizontalPositionVariance(_ekf);
	const float var_free_start = horizontalPositionVariance(ekf_free);

	// WHEN: ten minutes still in the air
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(600);
	sim_free.runSeconds(600);

	// THEN: the held one's variance grows by under a tenth of the free one's growth
	const float growth_held = horizontalPositionVariance(_ekf) - var_held_start;
	const float growth_free = horizontalPositionVariance(ekf_free) - var_free_start;
	EXPECT_GT(growth_free, 0.f);
	EXPECT_LT(growth_held, 0.1f * growth_free);
}

TEST_F(EkfHeldByContactTest, verticalVelocityUnaffected)
{
	// GIVEN: the same vehicle twice, one held by a contact
	std::shared_ptr<Ekf> ekf_free = std::make_shared<Ekf>();
	SensorSimulator sim_free(ekf_free);
	EkfWrapper wrapper_free(ekf_free);
	startAidedInAir(ekf_free, sim_free, wrapper_free);

	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(5);
	sim_free.runSeconds(5);

	// WHEN: both drop at 0.5 m/s (the contact letting go, the flag not yet cleared)
	_sensor_simulator.setTrajectoryTargetVelocity(Vector3f(0.f, 0.f, 0.5f));
	sim_free.setTrajectoryTargetVelocity(Vector3f(0.f, 0.f, 0.5f));
	_sensor_simulator.runTrajectorySeconds(1.f);
	sim_free.runTrajectorySeconds(1.f);

	// THEN: the held one sees the same vertical velocity; only its horizontal velocity is held at zero
	EXPECT_GT(ekf_free->getVelocity()(2), 0.2f);
	EXPECT_NEAR(_ekf->getVelocity()(2), ekf_free->getVelocity()(2), 0.02f);
	EXPECT_LT(_ekf->getVelocity().xy().norm(), 0.05f);
}

TEST_F(EkfHeldByContactTest, noEffectOnceReleased)
{
	// GIVEN: held, then released
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(30);
	_ekf->set_held_by_contact(false);
	const float var_released = horizontalPositionVariance(_ekf);

	// WHEN: five minutes in the air after the release
	_sensor_simulator.runSeconds(300);

	// THEN: the variance grows again as under any velocity-only aiding
	EXPECT_GT(horizontalPositionVariance(_ekf), 4.f * var_released);
}

TEST_F(EkfHeldByContactTest, statusFlagWhileFused)
{
	// the hold shows in the control status, for the log: not before it is asked for, not after
	EXPECT_FALSE(_ekf->control_status_flags().held_by_contact);
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(1);
	EXPECT_TRUE(_ekf->control_status_flags().held_by_contact);
	_ekf->set_held_by_contact(false);
	_sensor_simulator.runSeconds(1);
	EXPECT_FALSE(_ekf->control_status_flags().held_by_contact);
}

TEST_F(EkfHeldByContactTest, horizontalEstimateStaysValidWithoutFlow)
{
	// GIVEN: held, and optical flow gone (the floor out of its range under a ceiling)
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(2);
	_sensor_simulator.stopFlow();

	// WHEN: longer than the estimator dead-reckons without aiding
	_sensor_simulator.runSeconds(20);

	// THEN: the zero horizontal velocity counts as aiding, and there is an estimate to fly the vehicle off on.
	// Regression: it was credited on the ground only, and the horizontal estimate went invalid up there.
	EXPECT_TRUE(_ekf->isLocalHorizontalPositionValid());
	EXPECT_FALSE(_ekf->control_status_flags().inertial_dead_reckoning);
}

TEST_F(EkfHeldByContactTest, horizontalEstimateInvalidWithoutFlowWhenFree)
{
	// the same without the contact: dead reckoning, and then no estimate
	_sensor_simulator.stopFlow();
	_sensor_simulator.runSeconds(20);
	EXPECT_FALSE(_ekf->isLocalHorizontalPositionValid());
}

TEST_F(EkfHeldByContactTest, notHeldAgainstOpticalFlow)
{
	// GIVEN: said to be held, while optical flow sees the floor go by at 0.5 m/s (contact called a few
	// centimetres under the ceiling, or the vehicle come off it and not yet noticed)
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(2);
	ASSERT_TRUE(_ekf->control_status_flags().held_by_contact);
	flowSample moving = _sensor_simulator._flow.dataAtRest();
	moving.flow_rate = Vector2f(0.f, 0.5f / 3.f); // [rad/s] at 3 m above the floor
	_sensor_simulator._flow.setData(moving);

	// WHEN: for three seconds
	_sensor_simulator.runSeconds(3);

	// THEN: the hold is dropped, and the estimate follows the flow. Regression: the hold pinned the velocity at
	// zero and the flow that said otherwise was gated out as an outlier.
	EXPECT_FALSE(_ekf->control_status_flags().held_by_contact);
	EXPECT_GT(_ekf->getVelocity().xy().norm(), 0.25f);

	// and taken up again once flow finds the vehicle still
	_sensor_simulator._flow.setData(_sensor_simulator._flow.dataAtRest());
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->control_status_flags().held_by_contact);
	EXPECT_LT(_ekf->getVelocity().xy().norm(), 0.02f);
}

TEST_F(EkfHeldByContactTest, heldThroughFlowTheEkfDoesNotUse)
{
	// GIVEN: held, and flow samples that disagree wildly but are of no quality (the floor too dark or too far
	// from the ceiling): the EKF does not fuse them
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(2);
	ASSERT_TRUE(_ekf->control_status_flags().held_by_contact);
	flowSample poor = _sensor_simulator._flow.dataAtRest();
	poor.flow_rate = Vector2f(0.f, 2.f);
	poor.quality = 0;
	_sensor_simulator._flow.setData(poor);

	// WHEN: for three seconds
	_sensor_simulator.runSeconds(3);

	// THEN: the hold stays. Regression: their innovations are worked out and "rejected" like any sample's, and
	// three in a row dropped the hold, on the floor the hold is there for.
	EXPECT_TRUE(_ekf->control_status_flags().held_by_contact);
	EXPECT_LT(_ekf->getVelocity().xy().norm(), 0.05f);
}

TEST_F(EkfHeldByContactTest, heldAgainWhenFlowThatContradictedGoesQuiet)
{
	// GIVEN: the hold dropped against flow that saw the floor go by
	_ekf->set_held_by_contact(true);
	_sensor_simulator.runSeconds(2);
	flowSample moving = _sensor_simulator._flow.dataAtRest();
	moving.flow_rate = Vector2f(0.f, 0.5f / 3.f);
	_sensor_simulator._flow.setData(moving);
	_sensor_simulator.runSeconds(3);
	ASSERT_FALSE(_ekf->control_status_flags().held_by_contact);

	// WHEN: flow stops
	_sensor_simulator.stopFlow();
	_sensor_simulator.runSeconds(3);

	// THEN: the hold is taken up again. Regression: only flow could take a contradiction back, so with flow gone
	// it stood for the rest of the perch, and the estimate ran out of aiding.
	EXPECT_TRUE(_ekf->control_status_flags().held_by_contact);
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf->control_status_flags().held_by_contact);
	EXPECT_TRUE(_ekf->isLocalHorizontalPositionValid());
}

TEST_F(EkfHeldByContactTest, systemFlagUpdateSaysWhenItWasNotTaken)
{
	// The EKF takes one system flag update per observation interval. Regression: one that came sooner was
	// dropped without a word, and the end of a hold with it, until the next update half a second later.
	systemFlagUpdate flags{};
	flags.time_us = _ekf->time_delayed_us() + 1'000'000;
	flags.in_air = true;
	EXPECT_TRUE(_ekf->setSystemFlagData(flags));
	flags.time_us += 1'000;
	flags.held_by_contact = true;
	EXPECT_FALSE(_ekf->setSystemFlagData(flags));
	flags.time_us += 100'000;
	EXPECT_TRUE(_ekf->setSystemFlagData(flags));
}
