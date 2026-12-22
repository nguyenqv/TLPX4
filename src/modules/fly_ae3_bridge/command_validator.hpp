#pragma once

#include "ae3_protocol.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>

namespace ae3nav
{

// Fixed outer physical-envelope bounds. These are a second, independent
// sanity net -- they must always stay looser than the tunable AE3_VXY_MAX/
// AE3_VZ_MAX/AE3_YR_MAX limiter params (safety_limiter.hpp / module.yaml),
// never the other way around, or a limiter-param change could silently
// exceed what this validator will even accept.
// ...EGRESS_RUN=12, EXPLORE=13, LANDING=14, EGRESS_END=15,
// EGRESS_BLOCKED=16. Must track openmv_ae3/nav_types.py's STATE_* block: a
// state the AE3 can enter but this rejects is every command frame refused
// for as long as the vehicle stays in it. Firmware built before a state is
// added does not know it, so an AE3 update that adds one is a firmware
// update too.
static constexpr uint8_t kMaxNavState = 16;
static constexpr float kMaxHorizontalSpeedMps = 3.f; // outer bound for AE3_VXY_MAX
static constexpr float kMaxVerticalSpeedMps = 2.f;   // outer bound for AE3_VZ_MAX
static constexpr float kMaxYawRateRadS = 2.f;        // outer bound for AE3_YR_MAX
static constexpr float kMaxYawTargetRad = 3.2f;      // |absolute yaw setpoint| bound (pi + slack)
static constexpr float kMaxRangeM = 20.f;
static constexpr float kMaxClearanceMagnitudeM = 10.f;
static constexpr float kMaxProgressM = 100.f;

class CommandValidator
{
public:
	bool validate(const DecodedFrame &frame, uint32_t expected_session,
		      ControlCommandPayload &command)
	{
		if (frame.header.message_id != static_cast<uint8_t>(MessageId::ControlCommand)
		    || frame.header.payload_length != sizeof(ControlCommandPayload)) {
			++length_or_type_failures;
			return false;
		}

		if (frame.header.session_id != expected_session) {
			++session_failures;
			return false;
		}

		if (_have_sequence) {
			const uint16_t delta = static_cast<uint16_t>(frame.header.sequence - _last_sequence);

			// AE3 uses one sequence space for command, diagnostic, and health
			// frames, so a command-to-command delta greater than one is
			// normal. _max_forward_gap bounds how large that gap may be --
			// it must comfortably exceed a worst-case combined-message-rate
			// gap, but stay far below half the 16-bit sequence space, or a
			// replayed/reordered old frame looks like valid forward progress.
			if (delta == 0 || delta > _max_forward_gap) {
				++sequence_failures;
				return false;
			}
		}

		std::memcpy(&command, frame.payload.data(), sizeof(command));
		const float values[] = {
			command.vx_body_m_s, command.vy_body_m_s, command.vz_body_m_s,
			command.yaw_rate_rad_s, command.front_corridor_m, command.rear_range_m,
			command.min_lateral_clearance_m, command.min_vertical_clearance_m,
			command.confidence, command.progress_m,
			command.target_ned_n_m, command.target_ned_e_m,
			command.target_ned_d_m, command.yaw_target_rad,
			command.fc_echo_ms,
		};

		for (const float value : values) {
			if (!std::isfinite(value)) {
				++nonfinite_failures;
				return false;
			}
		}

		if (command.nav_state > kMaxNavState || std::fabs(command.vx_body_m_s) > kMaxHorizontalSpeedMps
		    || std::fabs(command.vy_body_m_s) > kMaxHorizontalSpeedMps
		    || std::fabs(command.vz_body_m_s) > kMaxVerticalSpeedMps
		    || std::fabs(command.yaw_rate_rad_s) > kMaxYawRateRadS || command.confidence < 0.f
		    || command.confidence > 1.001f || command.front_corridor_m < 0.f
		    || command.front_corridor_m > kMaxRangeM || command.rear_range_m < 0.f
		    || command.rear_range_m > kMaxRangeM
		    || std::fabs(command.min_lateral_clearance_m) > kMaxClearanceMagnitudeM
		    || std::fabs(command.min_vertical_clearance_m) > kMaxClearanceMagnitudeM
		    || std::fabs(command.progress_m) > kMaxProgressM || command.reserved != 0
		    || std::fabs(command.yaw_target_rad) > kMaxYawTargetRad
		    || command.fc_echo_ms < 0.f) {
			++physical_limit_failures;
			return false;
		}

		if ((command.command_flags & (CommandValid | FcStateFresh)) != (CommandValid | FcStateFresh)) {
			++invalid_flag_failures;
			return false;
		}

		// TrailActive is accepted here only when the operator has opted
		// in with AE3_TRAIL_EN; with the parameter off it authorizes
		// nothing and a trail is refused exactly as it was before the
		// flag existed. Both switches are required by design, as with
		// AE3_POS_EN.
		// CueActive rides on the same opt-in: both are "translation in
		// SEARCH without window geometry", and the parameter's meaning
		// is exactly that.
		const uint16_t trail_authority = _trail_enabled ? (TrailActive | CueActive) : 0;
		const bool geometry_or_commit = command.command_flags
						& (GeometryValid | CommitLatched | EgressActive | trail_authority);
		const bool translation_requested = command.vx_body_m_s > 1e-4f
						   || std::fabs(command.vy_body_m_s) > 1e-4f
						   || std::fabs(command.vz_body_m_s) > 1e-4f;
		const bool reverse_requested = command.vx_body_m_s < -1e-4f;
		const bool commit_state = command.nav_state == 5 || command.nav_state == 6;
		const bool egress_state = command.nav_state == 11 || command.nav_state == 12;
		// The trail is sequenced INSIDE search, so no new nav state
		// reaches the wire and this is the state it must appear in.
		const bool search_state = command.nav_state == 1;
		// ABORT (openmv_ae3/nav_types.py STATE_ABORT). A retrace is a
		// back-out, so it may appear nowhere else.
		const bool abort_state = command.nav_state == 9;
		// A reverse is authorized by a rear reading, or -- with nothing
		// measured behind -- by a retrace of the commit just flown, which
		// the operator opts in to with AE3_RETRACE_EN.
		const bool rear_authority = (command.command_flags & (RearValid | ReverseAllowed))
					    == (RearValid | ReverseAllowed);
		const bool retrace_authority = _retrace_enabled && abort_state
					       && !(command.command_flags & RearValid)
					       && (command.command_flags & (RetraceActive | ReverseAllowed))
					       == (RetraceActive | ReverseAllowed);

		if ((translation_requested && !geometry_or_commit)
		    || (reverse_requested && !rear_authority && !retrace_authority)
		    || (!abort_state && (command.command_flags & RetraceActive))
		    || (commit_state && !(command.command_flags & CommitLatched))
		    || (egress_state && !(command.command_flags & EgressActive))
		    || (!egress_state && (command.command_flags & EgressActive))
		    // One-directional, unlike the egress cross-check above. Egress
		    // states exist only to egress, so there the flag is required
		    // as well as restricted; search runs with and without a trail,
		    // so TrailActive may only APPEAR in search -- demanding it
		    // would refuse the ordinary scan.
		    || (!search_state && (command.command_flags & (TrailActive | CueActive)))) {
			++semantic_failures;
			return false;
		}

		_last_sequence = frame.header.sequence;
		_have_sequence = true;
		++valid_commands;
		return true;
	}

	void reset_sequence() { _have_sequence = false; }
	void set_max_sequence_gap(uint16_t value) { _max_forward_gap = value; }
	void set_trail_enabled(bool value) { _trail_enabled = value; }
	void set_retrace_enabled(bool value) { _retrace_enabled = value; }

	uint32_t valid_commands{0};
	uint32_t length_or_type_failures{0};
	uint32_t session_failures{0};
	uint32_t sequence_failures{0};
	uint32_t nonfinite_failures{0};
	uint32_t physical_limit_failures{0};
	uint32_t invalid_flag_failures{0};
	uint32_t semantic_failures{0};

private:
	bool _have_sequence{false};
	uint16_t _last_sequence{0};
	uint16_t _max_forward_gap{2000};
	bool _trail_enabled{false};
	bool _retrace_enabled{false};
};

} // namespace ae3nav
