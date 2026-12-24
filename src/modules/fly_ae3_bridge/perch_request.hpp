#pragma once

#include <cstdint>

namespace ae3nav
{

// What the bridge asks of ceiling_perch for the AE3's PerchRequested flag.
//
// The flag is a level: set, the AE3 wants the vehicle on the ceiling;
// cleared, off it. A perch is asked for once per setting of the flag, when
// the operator has opted in (AE3_PERCH_EN), the command asks for no motion,
// the bridge is flying the vehicle in Offboard and it holds still, and no
// perch is flying. The release is asked for when a valid command comes
// with the flag cleared while that perch can still be let go, and again,
// no more often than twice a second, for as long as the flag stays cleared
// and the perch on its way up or on the ceiling: a release can fail to let
// go, and nothing else would then end the perch.
//
// Only a valid command moves the flag. Commands that stop coming change
// nothing: a perch is not let go because the link went quiet, and a release
// the AE3 did ask for is seen through without it.
//
// Refused is told to the AE3 in FC_STATE for as long as it keeps the flag
// set: the operator has not opted in, or ceiling_perch did not start the
// perch in time (its start checks say why on the console).
class PerchRequest
{
public:
	enum class Ask : uint8_t {
		None,
		Perch,
		Release,
	};

	struct Input {
		uint64_t now_us{0};
		bool enabled{false};           // AE3_PERCH_EN
		bool command_new{false};       // a valid command arrived since the last update
		bool requested{false};         // PerchRequested in the latest valid command
		bool hover{false};             // that command asks for no motion
		bool flying{false};            // armed, in Offboard on this bridge's setpoints, holding still
		bool perch_active{false};      // ceiling_perch is flying a perch
		bool perch_releasable{false};  // on its way up or on the ceiling: a release still means something
	};

	// For ceiling_perch to report the perch it was asked for: it does so in
	// its next 10 ms cycle, or not at all.
	static constexpr uint64_t kStartWaitUs = 500000;

	Ask update(const Input &in)
	{
		Ask ask = Ask::None;

		if (in.command_new && !in.requested) {
			// Cleared. The perch asked for here is let go: also one not
			// reported yet, which may be starting. Whatever else was
			// pending is over.
			if (_state == State::Asked || _state == State::Flying) {
				if (_state == State::Asked || in.perch_releasable) {
					ask = Ask::Release;
					_released_at = in.now_us;
				}

				_state = State::Releasing;

			} else if (_state != State::Releasing) {
				_state = State::Idle;
			}

		} else if (in.command_new && _state == State::Idle) {
			_state = State::Waiting;
		}

		switch (_state) {
		case State::Waiting:
			if (!in.command_new) {
				break;		// only on a command that is there now
			}

			if (!in.enabled) {
				_state = State::Refused;

			} else if (!in.perch_active && in.hover && in.flying) {
				ask = Ask::Perch;
				_asked_at = in.now_us;
				_state = State::Asked;
			}

			break;

		case State::Asked:
			if (in.perch_active) {
				_state = State::Flying;

			} else if (ask == Ask::None && in.now_us > _asked_at + kStartWaitUs) {
				_state = State::Refused;
			}

			break;

		case State::Flying:
			if (!in.perch_active) {
				// Over by itself (its hold time, the battery, the pilot)
				// with the flag still set: no second perch on one setting.
				_state = State::Done;
			}

			break;

		case State::Releasing:

			// over, or never started (a perch let go before it was reported)
			if (!in.perch_active && in.now_us > _asked_at + kStartWaitUs) {
				_state = State::Idle;

			} else if (ask == Ask::None && !in.requested && in.perch_releasable
				   && in.now_us > _released_at + kStartWaitUs) {
				// Still, or again, on its way up or on the ceiling with
				// the flag cleared (the perch was letting go for a reason
				// of its own when the flag went, or the release did not
				// let go): ask again.
				ask = Ask::Release;
				_released_at = in.now_us;
			}

			break;

		default:
			break;
		}

		return ask;
	}

	bool refused() const { return _state == State::Refused; }
	// The perch that is flying was asked for here.
	bool flying() const { return _state == State::Flying || _state == State::Releasing; }

private:
	enum class State : uint8_t {
		Idle,		// flag cleared
		Waiting,	// flag set, not yet in a state to ask
		Asked,		// perch asked for, not yet reported
		Flying,		// the perch asked for is flying
		Releasing,	// flag cleared, that perch still flying
		Done,		// that perch is over, flag still set
		Refused,	// not started, flag still set
	};

	State _state{State::Idle};
	uint64_t _asked_at{0};
	uint64_t _released_at{0};
};

// The ground's wish for a perch, AE3_PERCH_REQ, as it is passed on to the AE3
// (FcPerchWanted).
//
// The parameter is stored. Left set after a flight, it would have the AE3
// ask for a perch in its first hover of the next one, with nobody having
// asked. So a value that was set when the bridge started is passed on only
// after it has been seen cleared once.
class GroundWish
{
public:
	/**
	 * @param enabled AE3_PERCH_EN
	 * @param requested AE3_PERCH_REQ
	 * @return whether the AE3 is told the ground wants a perch
	 */
	bool update(bool enabled, bool requested)
	{
		if (!requested) {
			_seen_clear = true;
		}

		return enabled && requested && _seen_clear;
	}

	/** Set from before the start, and not cleared since: it asks nothing. */
	bool stale(bool requested) const { return requested && !_seen_clear; }

private:
	bool _seen_clear{false};
};

} // namespace ae3nav
