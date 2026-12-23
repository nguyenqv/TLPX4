#include <gtest/gtest.h>

#include "perch_request.hpp"

// to run: make tests TESTFILTER=perch_request

using ae3nav::PerchRequest;
using Ask = ae3nav::PerchRequest::Ask;

namespace
{
// A valid hover command with the flag set, from an AE3 the bridge flies in
// Offboard, holding still, with the operator's opt-in: everything a perch
// request needs. Each test takes one thing away.
PerchRequest::Input hovering(uint64_t now_us)
{
	PerchRequest::Input in{};
	in.now_us = now_us;
	in.enabled = true;
	in.command_new = true;
	in.requested = true;
	in.hover = true;
	in.flying = true;
	return in;
}

// The same, with the perch that was asked for flying.
PerchRequest::Input perching(uint64_t now_us, bool requested, bool releasable = true)
{
	PerchRequest::Input in = hovering(now_us);
	in.requested = requested;
	in.flying = false;	// the bridge has stood down
	in.perch_active = true;
	in.perch_releasable = releasable;
	return in;
}
} // namespace

TEST(PerchRequest, AsksOnceForOneSettingOfTheFlag)
{
	PerchRequest request;
	EXPECT_EQ(request.update(hovering(1000000)), Ask::Perch);

	// reported flying 10 ms later; the flag stays set through the perch
	for (uint64_t t = 1010000; t < 9000000; t += 20000) {
		EXPECT_EQ(request.update(perching(t, true)), Ask::None);
		EXPECT_TRUE(request.flying());
		EXPECT_FALSE(request.refused());
	}

	// the perch ends by itself (its hold time) with the flag still set: no second perch
	for (uint64_t t = 9000000; t < 12000000; t += 20000) {
		EXPECT_EQ(request.update(hovering(t)), Ask::None);
		EXPECT_FALSE(request.refused());
	}

	// cleared and set again: the next perch
	PerchRequest::Input cleared = hovering(12000000);
	cleared.requested = false;
	EXPECT_EQ(request.update(cleared), Ask::None);
	EXPECT_EQ(request.update(hovering(12020000)), Ask::Perch);
}

TEST(PerchRequest, ReleasesOnceWhenTheFlagIsCleared)
{
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);
	ASSERT_EQ(request.update(perching(1020000, true)), Ask::None);

	EXPECT_EQ(request.update(perching(5000000, false)), Ask::Release);

	// let go, braking, in the catch: still flying, nothing more to ask, also if the flag comes back
	for (uint64_t t = 5020000; t < 7000000; t += 20000) {
		EXPECT_EQ(request.update(perching(t, (t / 20000) % 2 == 0, false)), Ask::None);
	}

	// over, with the flag set again meanwhile: a new setting, asked for from the hover the bridge flies
	EXPECT_EQ(request.update(hovering(7000000)), Ask::None);
	EXPECT_FALSE(request.flying());
	EXPECT_EQ(request.update(hovering(7020000)), Ask::Perch);
}

TEST(PerchRequest, NoReleaseOnceThePerchIsEndingByItself)
{
	// cleared in the brake or the catch of a perch that let go on its own: a release means nothing there
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);
	ASSERT_EQ(request.update(perching(1020000, true)), Ask::None);
	EXPECT_EQ(request.update(perching(5000000, false, false)), Ask::None);
	EXPECT_TRUE(request.flying());
}

TEST(PerchRequest, ALostLinkDoesNotRelease)
{
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);
	ASSERT_EQ(request.update(perching(1020000, true)), Ask::None);

	// no valid command for a minute: whatever the stale flag reads, the perch is not let go
	for (uint64_t t = 1040000; t < 61000000; t += 20000) {
		PerchRequest::Input in = perching(t, false);
		in.command_new = false;
		EXPECT_EQ(request.update(in), Ask::None);
	}

	EXPECT_TRUE(request.flying());
}

TEST(PerchRequest, WaitsForAHoverTheBridgeFlies)
{
	PerchRequest request;

	// still moving, then not flown by the bridge (not in Offboard, or the vehicle not still): not asked yet, not refused
	PerchRequest::Input moving = hovering(1000000);
	moving.hover = false;
	EXPECT_EQ(request.update(moving), Ask::None);

	PerchRequest::Input not_flying = hovering(1020000);
	not_flying.flying = false;
	EXPECT_EQ(request.update(not_flying), Ask::None);
	EXPECT_FALSE(request.refused());

	// a perch someone else started is flying: not asked on top of it
	PerchRequest::Input other = hovering(1040000);
	other.perch_active = true;
	EXPECT_EQ(request.update(other), Ask::None);

	EXPECT_EQ(request.update(hovering(1060000)), Ask::Perch);
}

TEST(PerchRequest, NotAskedOnAStaleCommand)
{
	// the flag was set in the last command before the link went quiet: no perch on it later
	PerchRequest request;
	PerchRequest::Input moving = hovering(1000000);
	moving.hover = false;
	ASSERT_EQ(request.update(moving), Ask::None);

	for (uint64_t t = 1020000; t < 3000000; t += 20000) {
		PerchRequest::Input in = hovering(t);
		in.command_new = false;
		EXPECT_EQ(request.update(in), Ask::None);
	}
}

TEST(PerchRequest, RefusedWithoutTheOptIn)
{
	PerchRequest request;
	PerchRequest::Input in = hovering(1000000);
	in.enabled = false;
	EXPECT_EQ(request.update(in), Ask::None);
	EXPECT_TRUE(request.refused());

	// refused for as long as the flag stays set, also once the operator opts in
	EXPECT_EQ(request.update(hovering(1020000)), Ask::None);
	EXPECT_TRUE(request.refused());

	// cleared: no longer refused, and the next setting asks
	in.requested = false;
	EXPECT_EQ(request.update(in), Ask::None);
	EXPECT_FALSE(request.refused());
	EXPECT_EQ(request.update(hovering(1060000)), Ask::Perch);
}

TEST(PerchRequest, RefusedWhenThePerchDoesNotStart)
{
	// ceiling_perch's start checks said no: it reports nothing
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);

	for (uint64_t t = 1020000; t <= 1500000; t += 20000) {
		EXPECT_EQ(request.update(hovering(t)), Ask::None);
		EXPECT_FALSE(request.refused());
	}

	EXPECT_EQ(request.update(hovering(1520000)), Ask::None);
	EXPECT_TRUE(request.refused());
	EXPECT_FALSE(request.flying());

	// not asked again until the flag has been cleared
	EXPECT_EQ(request.update(hovering(5000000)), Ask::None);
}

TEST(PerchRequest, ClearedBeforeThePerchIsReported)
{
	// set and cleared within the cycle it takes ceiling_perch to report: the perch may be starting, so let it go
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);

	PerchRequest::Input cleared = hovering(1005000);
	cleared.requested = false;
	EXPECT_EQ(request.update(cleared), Ask::Release);

	// it did start, and ends: nothing more is asked meanwhile, then a new setting asks again
	EXPECT_EQ(request.update(perching(1020000, true, false)), Ask::None);
	EXPECT_TRUE(request.flying());
	EXPECT_EQ(request.update(hovering(3000000)), Ask::None);
	EXPECT_EQ(request.update(hovering(3020000)), Ask::Perch);
}

TEST(PerchRequest, ClearedAndThePerchNeverStarted)
{
	// let go before it was reported, and ceiling_perch had refused it anyway: back to idle after the wait
	PerchRequest request;
	ASSERT_EQ(request.update(hovering(1000000)), Ask::Perch);

	PerchRequest::Input cleared = hovering(1005000);
	cleared.requested = false;
	ASSERT_EQ(request.update(cleared), Ask::Release);

	cleared.now_us = 1600000;
	EXPECT_EQ(request.update(cleared), Ask::None);
	EXPECT_FALSE(request.flying());
	EXPECT_FALSE(request.refused());
	EXPECT_EQ(request.update(hovering(1620000)), Ask::Perch);
}
