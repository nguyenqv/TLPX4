#pragma once

#include <cstddef>
#include <cstdint>

namespace ae3nav
{

// PX4's NuttX builds carry no C++ standard library beyond <cmath>, <new>
// and NuttX's C headers (-nostdinc++): no <array>, no <algorithm>. The
// module used both and only ever built for SITL, so the first build for a
// flight controller (holybro_kakuteh7mini) stopped at the include. These
// are the parts it used, written out; the host C++ tests build them too.
template <typename T, size_t N>
struct FixedArray {
	T elements[N];

	T &operator[](size_t index) { return elements[index]; }
	const T &operator[](size_t index) const { return elements[index]; }
	T *data() { return elements; }
	const T *data() const { return elements; }
	static constexpr size_t size() { return N; }
};

template <typename T>
constexpr T min_of(T a, T b) { return (b < a) ? b : a; }

template <typename T>
constexpr T max_of(T a, T b) { return (a < b) ? b : a; }

static constexpr uint16_t kMagic = 0xA3E3;
// v2: CONTROL_COMMAND grew yaw_target_rad (appended) plus the
// YawTargetValid/AltTargetValid flags. v3: CONTROL_COMMAND grew
// fc_echo_ms (appended) -- the bridge-clock timestamp of the last
// FC_STATE frame the AE3 control tick consumed, echoed back so the
// bridge can age the command's CONTENT in its own clock domain. The
// version byte is the only wire-level signal of the layout change.
static constexpr uint8_t kVersion = 3;
static constexpr size_t kMaxPayload = 192;
static constexpr size_t kHeaderSize = 16;
static constexpr size_t kMaxRawFrame = kHeaderSize + kMaxPayload + 2;
static constexpr size_t kMaxEncodedFrame = 224;

enum class MessageId : uint8_t {
	FcState = 1,
	ControlCommand = 2,
	NavDiagnostic = 3,
	Health = 4,
	SupervisorCommand = 5,
	Ack = 6,
};

enum FcFlags : uint32_t {
	FcAttitudeValid = 1u << 0,
	FcPositionValid = 1u << 1,
	FcVelocityValid = 1u << 2,
	FcDownRangeValid = 1u << 3,
	FcArmed = 1u << 4,
	FcOffboard = 1u << 5,
	FcLanded = 1u << 6,
	FcFailsafe = 1u << 7,
	FcNavEnable = 1u << 8,
	FcAbortRequest = 1u << 9,
	// A ceiling perch (PX4's ceiling_perch module) is flying: the AE3's
	// commands are validated but not flown until it is over.
	FcPerchActive = 1u << 10,
	// The vehicle is on the ceiling, or not yet read clear of it.
	FcPerchAttached = 1u << 11,
	// The perch asked for with PerchRequested did not start: AE3_PERCH_EN
	// is off, or ceiling_perch's start checks refused it. Held until the
	// AE3 clears PerchRequested.
	FcPerchRefused = 1u << 12,
	// The perch is over and ceiling_perch holds the vehicle for the AE3:
	// the next valid command is flown. With none for 3 s, it lands.
	FcPerchHandBack = 1u << 13,
	// The ground wants the vehicle on the ceiling (AE3_PERCH_REQ, with
	// AE3_PERCH_EN): the AE3 is to ask for a perch from its hover with
	// PerchRequested, and to clear that when this clears. A level.
	FcPerchWanted = 1u << 14,
};

enum CommandFlags : uint16_t {
	CommandValid = 1u << 0,
	ReverseAllowed = 1u << 1,
	CommitLatched = 1u << 2,
	LandRequested = 1u << 3,
	FrontValid = 1u << 4,
	RearValid = 1u << 5,
	GeometryValid = 1u << 6,
	FcStateFresh = 1u << 7,
	PositionTargetValid = 1u << 8,
	// Corridor egress authorized by the AE3 safety manager: translation is
	// accepted without window geometry (wall-following on side depth).
	EgressActive = 1u << 9,
	// yaw_target_rad carries an absolute NED yaw setpoint; PX4's attitude
	// loop closes the heading instead of the telemetry round-trip.
	YawTargetValid = 1u << 10,
	// target_ned_d_m alone is a position setpoint (altitude anchor); the
	// bridge writes only the z axis, x/y keep flying on velocity. n/e still
	// carry the current position so the finiteness rule and the
	// AE3_POS_MAX_D envelope (collapsing to |dz|) hold.
	AltTargetValid = 1u << 11,
	// Wall-following authorized by the AE3 safety manager: translation is
	// accepted without window geometry, as EgressActive does for the
	// corridor run. A trail has no window geometry by construction -- it
	// is looking for the opening, not at it. Accepted only in SEARCH and
	// only when AE3_TRAIL_EN is set; it grants nothing else, and in
	// particular none of EgressActive's other privileges.
	TrailActive = 1u << 12,
	// Camera far cue authorized by the AE3 safety manager: SEARCH is
	// flying toward a rectangle the camera framed beyond the depth
	// ring's reach. Accepted only in SEARCH and only under AE3_TRAIL_EN,
	// like TrailActive; unlike it, the forward gate applies the egress
	// rule (a blind front is the cue's normal state, only a VALID near
	// return stops it). vy and vz stay zeroed.
	CueActive = 1u << 13,
	// ABORT's back-out reversing over the stretch the commit has just
	// flown, with no rear reading (AE3 config.ABORT_RETRACE). In a room
	// the rear array often reads nothing: the wall behind is past its
	// range. Accepted only in ABORT and only under AE3_RETRACE_EN, and
	// only with ReverseAllowed; a rear reading, when there is one, is
	// judged as always and a near one still stops the reverse.
	RetraceActive = 1u << 14,
	// The AE3 wants the vehicle perched on the ceiling above it. A level:
	// held set for as long as it should stay there, cleared to let go.
	// The bridge passes it to ceiling_perch only under AE3_PERCH_EN, and
	// only from a hover: a command asking for no motion, flown in Offboard
	// by the bridge, the vehicle still. The AE3 keeps sending valid hover
	// commands through the perch; they are flown again when the perch
	// hands the vehicle back (FcPerchHandBack). Without AE3_PERCH_EN the
	// flag asks for nothing and FcPerchRefused answers it.
	PerchRequested = 1u << 15,
};

#pragma pack(push, 1)
struct Header {
	uint16_t magic;
	uint8_t version;
	uint8_t message_id;
	uint16_t payload_length;
	uint16_t sequence;
	uint32_t timestamp_ms;
	uint32_t session_id;
};

struct FcStatePayload {
	float q[4];
	float position_ned[3];
	float velocity_ned[3];
	float height_agl_m;
	float down_range_m;
	uint32_t status_flags;
};

struct ControlCommandPayload {
	uint8_t nav_state;
	uint8_t reserved;
	uint16_t command_flags;
	uint16_t fault_flags;
	float vx_body_m_s;
	float vy_body_m_s;
	float vz_body_m_s;
	float yaw_rate_rad_s;
	float front_corridor_m;
	float rear_range_m;
	float min_lateral_clearance_m;
	float min_vertical_clearance_m;
	float confidence;
	float progress_m;
	// NED position target; meaningful only with PositionTargetValid set in
	// command_flags. The bridge additionally gates use of it behind its own
	// AE3_POS_EN parameter and a distance envelope from the current position.
	float target_ned_n_m;
	float target_ned_e_m;
	float target_ned_d_m;
	// Absolute NED yaw setpoint; meaningful only with YawTargetValid.
	float yaw_target_rad;
	// Staleness echo: timestamp_ms (mod 2^24) of the last FC_STATE this
	// command's control tick consumed, in the BRIDGE's clock. Zero =
	// nothing consumed yet. Aged against AE3_ECHO_MAX by the bridge.
	float fc_echo_ms;
};

struct NavDiagnosticPayload {
	uint16_t boundary_valid_mask;
	uint16_t reserved;
	float values[32];
};

struct HealthPayload {
	uint32_t uptime_ms;
	uint32_t fault_flags;
	uint32_t camera_frames;
	uint32_t depth_frames;
	uint32_t rear_frames;
	uint32_t rx_valid;
	uint32_t tx_frames;
	uint16_t camera_failures;
	uint16_t depth_failures;
	uint16_t rear_failures;
	uint16_t protocol_errors;
	uint16_t state_transitions;
	uint16_t watchdog_resets;	// since 2026-12-04: machine.reset_cause() + 1 of the AE3's last start, 0 unknown
};

struct SupervisorPayload {
	uint8_t operation;
	uint8_t flags;
	uint16_t argument;
	uint32_t token;
};
#pragma pack(pop)

static_assert(sizeof(Header) == 16, "AE3NAV header layout changed");
static_assert(sizeof(FcStatePayload) == 52, "FC_STATE layout changed");
static_assert(sizeof(ControlCommandPayload) == 66, "CONTROL_COMMAND layout changed");
static_assert(sizeof(NavDiagnosticPayload) == 132, "NAV_DIAGNOSTIC layout changed");
static_assert(sizeof(HealthPayload) == 40, "HEALTH layout changed");

struct DecodedFrame {
	Header header{};
	FixedArray<uint8_t, kMaxPayload> payload{};
};

uint16_t crc16_ccitt(const uint8_t *data, size_t length, uint16_t initial = 0xFFFF);
bool cobs_encode(const uint8_t *input, size_t input_length,
		 uint8_t *output, size_t output_capacity, size_t &output_length);
bool cobs_decode(const uint8_t *input, size_t input_length,
		 uint8_t *output, size_t output_capacity, size_t &output_length);

bool encode_frame(MessageId message_id, uint16_t sequence, uint32_t timestamp_ms,
		  uint32_t session_id, const void *payload, uint16_t payload_length,
		  uint8_t *output, size_t output_capacity, size_t &output_length);
bool decode_frame(const uint8_t *encoded, size_t encoded_length, DecodedFrame &frame);

class StreamDecoder
{
public:
	bool ingest(uint8_t value, DecodedFrame &frame);
	void reset();

	uint32_t valid_frames() const { return _valid_frames; }
	uint32_t decode_errors() const { return _decode_errors; }
	uint32_t oversize_frames() const { return _oversize_frames; }

private:
	FixedArray<uint8_t, kMaxEncodedFrame> _encoded{};
	size_t _length{0};
	bool _discard_until_delimiter{false};
	uint32_t _valid_frames{0};
	uint32_t _decode_errors{0};
	uint32_t _oversize_frames{0};
};

} // namespace ae3nav
