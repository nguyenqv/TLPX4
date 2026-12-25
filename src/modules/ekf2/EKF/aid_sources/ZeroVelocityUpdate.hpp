/****************************************************************************
 *
 *   Copyright (c) 2022-2023 PX4 Development Team. All rights reserved.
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

#ifndef EKF_ZERO_VELOCITY_UPDATE_HPP
#define EKF_ZERO_VELOCITY_UPDATE_HPP

#include "EstimatorAidSource.hpp"

class ZeroVelocityUpdate : public EstimatorAidSource
{
public:
	ZeroVelocityUpdate();
	virtual ~ZeroVelocityUpdate() = default;

	void reset() override;
	bool update(Ekf &ekf, const estimator::imuSample &imu_delayed) override;

	const auto &time_last_fuse() const { return _time_last_fuse; }

private:

	/**
	 * Whether optical flow says the vehicle moves while a contact is said to hold it. Against a horizontal
	 * velocity held at zero, flow that sees the floor go by leaves an innovation that does not average out, or,
	 * faster, is rejected sample after sample. Only samples the flow source fuses count (one of poor quality,
	 * or from out of the sensor's range, is rejected for what it is), and flow that has stopped saying anything
	 * contradicts nothing.
	 *
	 * @param time_us the EKF's delayed time
	 */
	bool flowContradictsTheHold(Ekf &ekf, uint64_t time_us);

	static constexpr int kFlowRejectsContradict = 3;    ///< rejected flow samples in a row: the hold is wrong
	static constexpr int kFlowFilterSamples = 30;       ///< samples the flow innovation is averaged over
	// in standard deviations of one innovation; its average over 30 samples at rest has 0.13
	static constexpr float kFlowContradictLevel = 0.6f; ///< averaged innovation above which the vehicle moves
	static constexpr float kFlowAgreeLevel = 0.3f;      ///< and under which it is still
	static constexpr int kFlowSamplesAgree = 20;        ///< still for this many samples: held after all
	static constexpr uint64_t kFlowQuietUs = 1'000'000; ///< without a sample that counts: flow says nothing

	uint64_t _time_last_fuse{0}; ///< last time of zero velocity update (uSec)

	uint64_t _flow_sample_seen{0}; ///< time of the last optical flow sample looked at
	uint64_t _flow_time_counted{0}; ///< EKF time of the last one that counted
	float _flow_innovation[2] {};  ///< the flow innovation, averaged
	int _flow_rejected{0};
	int _flow_still{0};
	bool _hold_contradicted{false};

};

#endif // !EKF_ZERO_VELOCITY_UPDATE_HPP
