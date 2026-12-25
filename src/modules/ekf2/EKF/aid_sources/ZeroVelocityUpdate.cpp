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

#include "ZeroVelocityUpdate.hpp"

#include "../ekf.h"

ZeroVelocityUpdate::ZeroVelocityUpdate()
{
	reset();
}

void ZeroVelocityUpdate::reset()
{
	_time_last_fuse = 0;
	_flow_sample_seen = 0;
	_flow_time_counted = 0;
	_flow_innovation[0] = 0.f;
	_flow_innovation[1] = 0.f;
	_flow_rejected = 0;
	_flow_still = 0;
	_hold_contradicted = false;
}

bool ZeroVelocityUpdate::flowContradictsTheHold(Ekf &ekf, uint64_t time_us)
{
	if (!ekf.held_by_contact()) {
		_flow_innovation[0] = 0.f;
		_flow_innovation[1] = 0.f;
		_flow_rejected = 0;
		_flow_still = 0;
		_hold_contradicted = false;
		return false;
	}

#if defined(CONFIG_EKF2_OPTICAL_FLOW)
	// Called with the vehicle stopped near a ceiling but not on it, or come off it and not yet noticed, the hold
	// pins a velocity that is not zero. Flow then keeps an innovation the hold overrules (at a ceiling's height
	// half a metre a second is within the innovation gate), or, faster, is gated out as an outlier.
	// Flow on slot 0, where a single flow sensor is.
	const auto &flow = ekf.aid_src_optical_flow();
	const bool sample_new = (flow.timestamp_sample != _flow_sample_seen);
	_flow_sample_seen = flow.timestamp_sample;

	// Only a sample the flow source fuses says anything about the vehicle's movement. Its innovation is worked out
	// for every sample, and one of poor quality, or taken out of the sensor's range, is "rejected" too: three of
	// those would drop the hold on a floor too dark or too far to read, which is where the hold is needed.
	if (sample_new && ekf.optical_flow_sample_usable()) {
		_flow_time_counted = time_us;

		const float variance = (flow.innovation_variance[0] > flow.innovation_variance[1]) ? flow.innovation_variance[0] :
				       flow.innovation_variance[1];
		float level = 0.f;

		if (PX4_ISFINITE(flow.innovation[0]) && PX4_ISFINITE(flow.innovation[1]) && (variance > 0.f)) {
			for (int i = 0; i < 2; i++) {
				_flow_innovation[i] += (flow.innovation[i] - _flow_innovation[i]) / static_cast<float>(kFlowFilterSamples);
			}

			level = sqrtf((_flow_innovation[0] * _flow_innovation[0] + _flow_innovation[1] * _flow_innovation[1]) / variance);
		}

		_flow_rejected = flow.innovation_rejected ? _flow_rejected + 1 : 0;

		if ((_flow_rejected >= kFlowRejectsContradict) || (level > kFlowContradictLevel)) {
			_hold_contradicted = true;
			_flow_still = 0;

		} else if (_hold_contradicted) {
			// flow taken, and it finds the vehicle still
			_flow_still = (!flow.innovation_rejected && (level < kFlowAgreeLevel)
				       && (ekf.state().vel.xy().norm() < 0.05f)) ? _flow_still + 1 : 0;

			if (_flow_still >= kFlowSamplesAgree) {
				_hold_contradicted = false;
			}
		}

	} else if (time_us > _flow_time_counted + kFlowQuietUs) {
		// Flow has stopped saying anything (silent, too dark, out of range): it contradicts nothing now. Left
		// standing, a contradiction could not be taken back, since only flow can do that, and the estimate would
		// run out of aiding on the ceiling.
		_flow_innovation[0] = 0.f;
		_flow_innovation[1] = 0.f;
		_flow_rejected = 0;
		_flow_still = 0;
		_hold_contradicted = false;
	}

#else
	(void)time_us;
#endif // CONFIG_EKF2_OPTICAL_FLOW

	return _hold_contradicted;
}

bool ZeroVelocityUpdate::update(Ekf &ekf, const estimator::imuSample &imu_delayed)
{
	// every optical flow sample is looked at, not one in a few
	const bool hold_contradicted = flowContradictsTheHold(ekf, imu_delayed.time_us);

	// Fuse zero velocity at a limited rate (every 200 milliseconds)
	const bool zero_velocity_update_data_ready = (_time_last_fuse + 200'000 < imu_delayed.time_us);

	if (zero_velocity_update_data_ready) {
		// held still by a contact in the air (below): not on the ground, not before the tilt is known, and not
		// against optical flow
		const bool held = ekf.held_by_contact() && ekf.control_status_flags().in_air
				  && ekf.control_status_flags().tilt_align && !hold_contradicted;
		ekf.set_held_by_contact_fused(held);

		const bool continuing_conditions_passing = ekf.control_status_flags().vehicle_at_rest
				&& ekf.control_status_prev_flags().vehicle_at_rest
				&& (!ekf.isVerticalVelocityAidingActive()
				    || !ekf.control_status_flags().tilt_align); // otherwise the filter is "too rigid" to follow a position drift

		if (continuing_conditions_passing) {
			Vector3f vel_obs{0.f, 0.f, 0.f};

			// Set a low variance initially for faster leveling and higher
			// later to let the states follow the measurements
			const float obs_var = ekf.control_status_flags().tilt_align ? sq(0.2f) : sq(0.001f);

			Ekf::VectorState state_correction;

			for (unsigned i = 0; i < 3; i++) {
				const float innovation = ekf.state().vel(i) - vel_obs(i);
				const float innov_var = ekf.getVelocityVariance()(i) + obs_var;
				ekf.accumulateDirectStateMeasurement(innovation, innov_var, obs_var, State::vel.idx + i, state_correction);
			}

			ekf.applyStateCorrection(state_correction);

			_time_last_fuse = imu_delayed.time_us;

			return true;
		}

		// Held still by a contact in the air (e.g. perched on a ceiling): the horizontal velocity is zero. Under
		// velocity-only horizontal aiding (optical flow) the horizontal position's variance otherwise grows
		// although the vehicle does not move. The vertical velocity is left free: it is what shows the contact
		// letting go.
		if (held) {
			static constexpr float kHeldVelocityNoise = 0.02f; // [m/s]
			const float obs_var = sq(kHeldVelocityNoise);

			Ekf::VectorState state_correction;

			for (unsigned i = 0; i < 2; i++) {
				const float innovation = ekf.state().vel(i);
				const float innov_var = ekf.getVelocityVariance()(i) + obs_var;
				ekf.accumulateDirectStateMeasurement(innovation, innov_var, obs_var, State::vel.idx + i, state_correction);
			}

			ekf.applyStateCorrection(state_correction);

			_time_last_fuse = imu_delayed.time_us;

			return true;
		}
	}

	return false;
}
