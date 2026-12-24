/****************************************************************************
 * fly_ae3_bridge: thin AE3NAV v1 bridge for PX4 v1.16+
 *
 * Deliberate authority boundary:
 * - publishes only offboard_control_mode and trajectory_setpoint, and the
 *   second only while PX4 is in Offboard: in any other mode PX4's own flight
 *   task owns that topic;
 * - never publishes vehicle_command, actuator, rate, attitude, or thrust;
 * - never arms, disarms, changes mode, lands, or replaces a PX4 controller;
 * - stops its Offboard heartbeat after a short zero-command grace so PX4's
 *   native COM_OF_LOSS_T / COM_OBL_RC_ACT policy remains final authority.
 ****************************************************************************/

#include "ae3_protocol.hpp"
#include "command_validator.hpp"
#include "frame_transform.hpp"
#include "perch_request.hpp"
#include "safety_limiter.hpp"

#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/tasks.h>
#include <px4_platform_common/time.h>

#include <drivers/drv_hrt.h>
#include <lib/conversion/rotation.h>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/ceiling_perch_command.h>
#include <uORB/topics/ceiling_perch_status.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace
{
// A vehicle slower than this, each way, holds still enough for the AE3 to
// ask for a ceiling perch from where it is.
constexpr float kPerchStillSpeedMps = 0.2f;

// POSIX permits EAGAIN and EWOULDBLOCK to be the same value, and on Linux they
// are. PX4 builds with -Wlogical-op -Werror, which rejects the conventional
// `errno == EAGAIN || errno == EWOULDBLOCK` as a redundant comparison. Keep
// the portable two-value test only on platforms where they actually differ.
inline bool errno_would_block(int error_number)
{
#if EAGAIN == EWOULDBLOCK
	return error_number == EAGAIN;
#else
	return error_number == EAGAIN || error_number == EWOULDBLOCK;
#endif
}
} // namespace

#ifdef __PX4_POSIX
# include <arpa/inet.h>
# include <sys/socket.h>
#endif

using namespace time_literals;

class FlyAe3Bridge final : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	FlyAe3Bridge();
	~FlyAe3Bridge() override { close_transport(); }

	static int task_spawn(int argc, char *argv[]);
	static int run_trampoline(int argc, char *argv[]);
	static FlyAe3Bridge *instantiate(int argc, char *argv[])
	{
		(void)argc;
		(void)argv;
		return new FlyAe3Bridge();
	}
	static int custom_command(int argc, char *argv[])
	{
		(void)argc;
		(void)argv;
		return print_usage("unknown command");
	}
	static int print_usage(const char *reason = nullptr);
	int print_status() override;
	void run() override;

private:
	void update_subscriptions(hrt_abstime now);
	void update_limiter_config();
	void open_transport();
	void close_transport();
	void read_transport(hrt_abstime now);
	bool send_bytes(const uint8_t *data, size_t length);
	void process_frame(const ae3nav::DecodedFrame &frame, hrt_abstime now);
	void send_fc_state(hrt_abstime now);
	void update_setpoint_output(hrt_abstime now);
	void update_perch_request(hrt_abstime now);
	void update_attitude_cache(hrt_abstime now);
	bool publish_velocity(const ae3nav::ControlCommandPayload &command, hrt_abstime now);

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _land_detected_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _ceiling_perch_status_sub{ORB_ID(ceiling_perch_status)};
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_sensor_subs{ORB_ID::distance_sensor};
	uORB::Publication<trajectory_setpoint_s> _trajectory_setpoint_pub{ORB_ID(trajectory_setpoint)};
	uORB::Publication<offboard_control_mode_s> _offboard_mode_pub{ORB_ID(offboard_control_mode)};
	uORB::Publication<ceiling_perch_command_s> _ceiling_perch_command_pub{ORB_ID(ceiling_perch_command)};

	vehicle_attitude_s _attitude{};
	vehicle_local_position_s _local_position{};
	vehicle_status_s _vehicle_status{};
	vehicle_land_detected_s _land_detected{};
	ceiling_perch_status_s _ceiling_perch_status{};
	// Times the bridge stood down for a ceiling perch; see update_setpoint_output().
	uint32_t _perch_yields{0};
	// ceiling_perch's status, when fresh; see update_subscriptions().
	bool _perch_active{false};	// it is flying a perch
	bool _perch_attached{false};	// the vehicle is on the ceiling
	bool _perch_hand_back{false};	// it holds the vehicle for the source that asked for the perch
	bool _perch_releasable{false};	// on its way up or on the ceiling
	// The AE3's PerchRequested flag; see update_perch_request().
	ae3nav::PerchRequest _perch_request{};
	ae3nav::GroundWish _ground_wish{};	// AE3_PERCH_REQ, as passed on to the AE3
	bool _command_new{false};	// a valid command arrived in this loop iteration
	uint32_t _perch_asked{0};
	uint32_t _perch_releases{0};
	float _down_range_m{0.f};
	hrt_abstime _down_range_timestamp{0};

	// Normalized once per loop iteration in update_attitude_cache() rather
	// than independently in both send_fc_state() and publish_velocity().
	float _attitude_normalized_q[4] {1.f, 0.f, 0.f, 0.f};
	bool _attitude_normalized_valid{false};
	uint32_t _attitude_normalize_failures{0};
	uint32_t _position_setpoints{0};
	uint32_t _position_rejects{0};
	// trajectory_setpoint is published in Offboard only; see publish_velocity().
	uint32_t _setpoints_published{0};
	uint32_t _setpoints_withheld{0};

	ae3nav::StreamDecoder _decoder{};
	ae3nav::CommandValidator _validator{};
	ae3nav::SafetyLimiter _limiter{};
	ae3nav::ControlCommandPayload _latest_command{};
	ae3nav::HealthPayload _latest_health{};
	bool _have_command{false};
	uint32_t _echo_stale_rejects{0};
	bool _publishing{false};
	hrt_abstime _last_valid_command{0};
	hrt_abstime _last_setpoint_publish{0};
	hrt_abstime _last_fc_state_send{0};
	uint16_t _tx_sequence{0};
	uint32_t _session_id{0};
	uint32_t _rx_frames{0};
	uint32_t _tx_frames{0};
	uint32_t _transport_errors{0};

	int _uart_fd{-1};
#ifdef __PX4_POSIX
	int _udp_fd {-1};
	sockaddr_in _udp_peer{};
	bool _udp_peer_valid{false};
#endif
	hrt_abstime _last_open_attempt {0};
	bool _configured_udp{false};
	int _configured_port{-1};
	int _configured_tty{-2};
	int _configured_baud{0};

	DEFINE_PARAMETERS(
		(ParamBool<px4::params::AE3_ENABLE>) _param_enable,
		(ParamBool<px4::params::AE3_ABORT>) _param_abort,
		(ParamBool<px4::params::AE3_UDP_EN>) _param_udp_enable,
		(ParamInt<px4::params::AE3_UDP_PORT>) _param_udp_port,
		(ParamInt<px4::params::AE3_TTYS>) _param_ttys,
		(ParamInt<px4::params::AE3_BAUD>) _param_baud,
		(ParamFloat<px4::params::AE3_CMD_TO>) _param_command_timeout,
		(ParamFloat<px4::params::AE3_ZERO_T>) _param_zero_grace,
		(ParamFloat<px4::params::AE3_VXY_MAX>) _param_vxy_max,
		(ParamFloat<px4::params::AE3_VZ_MAX>) _param_vz_max,
		(ParamBool<px4::params::AE3_TRAIL_EN>) _param_trail_enable,
		(ParamBool<px4::params::AE3_RETRACE_EN>) _param_retrace_enable,
		(ParamFloat<px4::params::AE3_YR_MAX>) _param_yaw_rate_max,
		(ParamFloat<px4::params::AE3_ACC_MAX>) _param_acceleration_max,
		(ParamFloat<px4::params::AE3_YA_MAX>) _param_yaw_acceleration_max,
		(ParamFloat<px4::params::AE3_F_STOP>) _param_front_stop,
		(ParamFloat<px4::params::AE3_F_SLOW>) _param_front_slow,
		(ParamFloat<px4::params::AE3_R_STOP>) _param_rear_stop,
		(ParamFloat<px4::params::AE3_R_SLOW>) _param_rear_slow,
		(ParamFloat<px4::params::AE3_LAT_STOP>) _param_lateral_stop,
		(ParamFloat<px4::params::AE3_LAT_SLOW>) _param_lateral_slow,
		(ParamFloat<px4::params::AE3_VERT_STOP>) _param_vertical_stop,
		(ParamFloat<px4::params::AE3_VERT_SLOW>) _param_vertical_slow,
		(ParamInt<px4::params::AE3_SEQ_MAX_GAP>) _param_seq_max_gap,
		(ParamBool<px4::params::AE3_PERCH_EN>) _param_perch_enable,
		(ParamBool<px4::params::AE3_PERCH_REQ>) _param_perch_request,
		(ParamBool<px4::params::AE3_POS_EN>) _param_position_enable,
		(ParamFloat<px4::params::AE3_POS_MAX_D>) _param_position_max_distance,
		(ParamFloat<px4::params::AE3_ECHO_MAX>) _param_echo_max,
		(ParamInt<px4::params::AE3_DEBUG>) _param_debug
	)
};

FlyAe3Bridge::FlyAe3Bridge() : ModuleParams(nullptr)
{
	const hrt_abstime now = hrt_absolute_time();
	_session_id = static_cast<uint32_t>(now) ^ static_cast<uint32_t>(now >> 32)
		      ^ static_cast<uint32_t>(reinterpret_cast<uintptr_t>(this));

	if (_session_id == 0) {
		_session_id = 1;
	}

	update_limiter_config();
}

void FlyAe3Bridge::update_limiter_config()
{
	ae3nav::LimiterConfig config{};
	config.vxy_max = _param_vxy_max.get();
	config.vz_max = _param_vz_max.get();
	config.yaw_rate_max = _param_yaw_rate_max.get();
	config.acceleration_max = _param_acceleration_max.get();
	config.yaw_acceleration_max = _param_yaw_acceleration_max.get();
	config.front_stop = _param_front_stop.get();
	config.front_slow = ae3nav::max_of(config.front_stop + 0.05f, _param_front_slow.get());
	config.rear_stop = _param_rear_stop.get();
	config.rear_slow = ae3nav::max_of(config.rear_stop + 0.05f, _param_rear_slow.get());
	config.lateral_stop = _param_lateral_stop.get();
	config.lateral_slow = ae3nav::max_of(config.lateral_stop + 0.05f, _param_lateral_slow.get());
	config.vertical_stop = _param_vertical_stop.get();
	config.vertical_slow = ae3nav::max_of(config.vertical_stop + 0.05f, _param_vertical_slow.get());
	_limiter.set_config(config);
	_validator.set_max_sequence_gap(static_cast<uint16_t>(_param_seq_max_gap.get()));
	_validator.set_trail_enabled(_param_trail_enable.get());
	_validator.set_retrace_enabled(_param_retrace_enable.get());
}

static speed_t baud_to_termios(int baud)
{
	switch (baud) {
	case 115200: return B115200;
#ifdef B230400

	case 230400: return B230400;
#endif
#ifdef B460800

	case 460800: return B460800;
#endif
#ifdef B921600

	case 921600: return B921600;
#endif

	default: return static_cast<speed_t>(0);
	}
}

void FlyAe3Bridge::open_transport()
{
	const hrt_abstime now = hrt_absolute_time();

	if (now - _last_open_attempt < 1_s) {
		return;
	}

	_last_open_attempt = now;
	_configured_udp = _param_udp_enable.get();
	_configured_port = _param_udp_port.get();
	_configured_tty = _param_ttys.get();
	_configured_baud = _param_baud.get();

#ifdef __PX4_POSIX

	if (_configured_udp) {
		_udp_fd = socket(AF_INET, SOCK_DGRAM, 0);

		if (_udp_fd < 0) {
			++_transport_errors;
			return;
		}

		const int flags = fcntl(_udp_fd, F_GETFL, 0);
		(void)fcntl(_udp_fd, F_SETFL, flags | O_NONBLOCK);
		const int reuse = 1;
		(void)setsockopt(_udp_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
		sockaddr_in local{};
		local.sin_family = AF_INET;
		local.sin_addr.s_addr = htonl(INADDR_ANY);
		local.sin_port = htons(static_cast<uint16_t>(_configured_port));

		if (bind(_udp_fd, reinterpret_cast<sockaddr *>(&local), sizeof(local)) != 0) {
			++_transport_errors;
			::close(_udp_fd);
			_udp_fd = -1;
			return;
		}

		_udp_peer_valid = false;
		PX4_INFO("AE3NAV UDP listening on %d", _configured_port);
		return;
	}

#endif

	if (_configured_tty < 0) {
		return;
	}

	char device[24] {};
	std::snprintf(device, sizeof(device), "/dev/ttyS%d", _configured_tty);
	_uart_fd = ::open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (_uart_fd < 0) {
		++_transport_errors;
		return;
	}

	const speed_t speed = baud_to_termios(_configured_baud);

	if (speed == static_cast<speed_t>(0)) {
		PX4_ERR("unsupported AE3 baud %d", _configured_baud);
		::close(_uart_fd);
		_uart_fd = -1;
		return;
	}

	termios config{};

	if (tcgetattr(_uart_fd, &config) != 0) {
		++_transport_errors;
		::close(_uart_fd);
		_uart_fd = -1;
		return;
	}

	cfmakeraw(&config);
	(void)cfsetispeed(&config, speed);
	(void)cfsetospeed(&config, speed);
	config.c_cflag |= CLOCAL | CREAD;
	config.c_cflag &= ~CSTOPB;
	config.c_cflag &= ~PARENB;
	config.c_cflag &= ~CSIZE;
	config.c_cflag |= CS8;

	if (tcsetattr(_uart_fd, TCSANOW, &config) != 0) {
		++_transport_errors;
		::close(_uart_fd);
		_uart_fd = -1;
		return;
	}

	PX4_INFO("AE3NAV UART %s at %d", device, _configured_baud);
}

void FlyAe3Bridge::close_transport()
{
	if (_uart_fd >= 0) {
		::close(_uart_fd);
		_uart_fd = -1;
	}

#ifdef __PX4_POSIX

	if (_udp_fd >= 0) {
		::close(_udp_fd);
		_udp_fd = -1;
	}

	_udp_peer_valid = false;
#endif
	_decoder.reset();
	_validator.reset_sequence();
}

bool FlyAe3Bridge::send_bytes(const uint8_t *data, size_t length)
{
#ifdef __PX4_POSIX

	if (_configured_udp) {
		if (_udp_fd < 0 || !_udp_peer_valid) {
			return false;
		}

		const ssize_t sent = sendto(_udp_fd, data, length, 0,
					    reinterpret_cast<const sockaddr *>(&_udp_peer), sizeof(_udp_peer));
		return sent == static_cast<ssize_t>(length);
	}

#endif

	if (_uart_fd < 0) {
		return false;
	}

	size_t offset = 0;
	const hrt_abstime deadline = hrt_absolute_time() + 5_ms;

	while (offset < length) {
		const ssize_t sent = ::write(_uart_fd, data + offset, length - offset);

		if (sent > 0) {
			offset += static_cast<size_t>(sent);
			continue;
		}

		if (sent < 0 && errno == EINTR) {
			continue;
		}

		if (sent < 0 && errno_would_block(errno)
		    && hrt_absolute_time() < deadline) {
			px4_usleep(200);
			continue;
		}

		return false;
	}

	return true;
}

void FlyAe3Bridge::process_frame(const ae3nav::DecodedFrame &frame, hrt_abstime now)
{
	++_rx_frames;

	if (frame.header.message_id == static_cast<uint8_t>(ae3nav::MessageId::ControlCommand)) {
		ae3nav::ControlCommandPayload command{};

		if (_validator.validate(frame, _session_id, command)) {
			// Staleness echo (v3): the command carries the bridge-clock
			// timestamp (mod 2^24) of the last FC_STATE the AE3's control
			// tick consumed. Age it in our own clock domain -- a live TX
			// path over a dead RX/consume path (frozen perception, broken
			// FC->AE3 line) shows up here and nowhere else. A rejected
			// command does not refresh _last_valid_command, so the
			// existing timeout + zero-grace machinery winds motion down
			// exactly as for a silent link.
			const float echo_max_ms = _param_echo_max.get();

			if (echo_max_ms > 0.f) {
				const uint32_t now_ms = static_cast<uint32_t>(now / 1000) & 0xFFFFFFu;
				const uint32_t echo_ms = static_cast<uint32_t>(command.fc_echo_ms) & 0xFFFFFFu;
				const uint32_t age_ms = (now_ms - echo_ms) & 0xFFFFFFu;

				if (echo_ms == 0u || age_ms > static_cast<uint32_t>(echo_max_ms)) {
					++_echo_stale_rejects;
					return;
				}
			}

			_latest_command = command;
			_have_command = true;
			_command_new = true;
			_last_valid_command = now;
		}

	} else if (frame.header.message_id == static_cast<uint8_t>(ae3nav::MessageId::Health)
		   && frame.header.session_id == _session_id
		   && frame.header.payload_length == sizeof(ae3nav::HealthPayload)) {
		std::memcpy(&_latest_health, frame.payload.data(), sizeof(_latest_health));
	}
}

void FlyAe3Bridge::read_transport(hrt_abstime now)
{
	uint8_t buffer[256] {};
	ssize_t count = -1;

#ifdef __PX4_POSIX

	if (_configured_udp && _udp_fd >= 0) {
		// Drain the whole socket queue, not one datagram per loop tick.
		// The AE3 streams control plus diagnostic and health messages at
		// more than the 50 Hz loop rate, so a single recvfrom per tick
		// falls behind by a few messages per second and every command is
		// processed with a delay that grows without bound -- measured on
		// the Gazebo corridor flight as a ~4 s command pipeline by the
		// egress phase, which turned the yaw hold into a limit cycle.
		// Bounded so a flooding peer cannot starve the rest of the loop.
		for (unsigned datagrams = 0; datagrams < 64; ++datagrams) {
			sockaddr_in peer{};
			socklen_t peer_length = sizeof(peer);
			count = recvfrom(_udp_fd, buffer, sizeof(buffer), 0,
					 reinterpret_cast<sockaddr *>(&peer), &peer_length);

			if (count <= 0) {
				return;
			}

			_udp_peer = peer;
			_udp_peer_valid = true;

			for (ssize_t index = 0; index < count; ++index) {
				ae3nav::DecodedFrame frame{};

				if (_decoder.ingest(buffer[index], frame)) {
					process_frame(frame, now);
				}
			}
		}

		return;
	}

#endif

	if (_uart_fd < 0) {
		return;
	}

	// Drain what the serial driver holds, as the UDP path does, rather than
	// one 256-byte read per 20 ms tick: a command then waits for at most
	// one tick, and a late tick cannot leave a backlog that overflows the
	// driver's receive buffer (600 bytes on the Kakute H7 Mini's UART2,
	// 100-175 ms of the AE3's traffic). Bounded so a flooding peer cannot
	// starve the loop: 16 reads is 4 KiB, 44 ms of a 921600 line.
	ae3nav::DecodedFrame frame{};

	for (unsigned reads = 0; reads < 16; ++reads) {
		count = ::read(_uart_fd, buffer, sizeof(buffer));

		if (count <= 0) {
			return;
		}

		for (ssize_t index = 0; index < count; ++index) {
			if (_decoder.ingest(buffer[index], frame)) {
				process_frame(frame, now);
			}
		}

		if (count < static_cast<ssize_t>(sizeof(buffer))) {
			return;		// short read: the driver is empty
		}
	}
}

void FlyAe3Bridge::update_subscriptions(hrt_abstime now)
{
	(void)_attitude_sub.update(&_attitude);
	(void)_local_position_sub.update(&_local_position);
	(void)_vehicle_status_sub.update(&_vehicle_status);
	(void)_land_detected_sub.update(&_land_detected);
	(void)_ceiling_perch_status_sub.update(&_ceiling_perch_status);

	// ceiling_perch publishes every 10 ms from a perch's first phase to its
	// last, and once more when it is done: a status older than 1 s is a
	// module that is gone. The status can be newer than now, which is read
	// before it: compared this way round, the unsigned difference does not
	// wrap and call a live perch stale.
	const uint8_t phase = _ceiling_perch_status.phase;
	_perch_active = _ceiling_perch_status.timestamp > 0 && now < _ceiling_perch_status.timestamp + 1_s
			&& phase != ceiling_perch_status_s::PHASE_IDLE && phase != ceiling_perch_status_s::PHASE_DONE;
	_perch_attached = _perch_active && _ceiling_perch_status.attached;
	_perch_hand_back = _perch_active && _ceiling_perch_status.hand_back;
	_perch_releasable = _perch_active && (phase == ceiling_perch_status_s::PHASE_ENGAGE
					      || phase == ceiling_perch_status_s::PHASE_TAKEOFF
					      || phase == ceiling_perch_status_s::PHASE_CLIMB
					      || phase == ceiling_perch_status_s::PHASE_CREEP
					      || phase == ceiling_perch_status_s::PHASE_PERCHED);

	for (auto &subscription : _distance_sensor_subs) {
		distance_sensor_s distance{};

		if (subscription.update(&distance)
		    && distance.orientation == distance_sensor_s::ROTATION_DOWNWARD_FACING
		    && std::isfinite(distance.current_distance)
		    && distance.current_distance >= distance.min_distance
		    && distance.current_distance <= distance.max_distance) {
			_down_range_m = distance.current_distance;
			_down_range_timestamp = distance.timestamp;
		}
	}

	if (_parameter_update_sub.updated()) {
		parameter_update_s update{};
		_parameter_update_sub.copy(&update);
		updateParams();
		update_limiter_config();
		const bool transport_changed = (
						       _configured_udp != _param_udp_enable.get()
						       || _configured_port != _param_udp_port.get()
						       || _configured_tty != _param_ttys.get()
						       || _configured_baud != _param_baud.get()
					       );

		if (transport_changed) {
			close_transport();
			_last_open_attempt = 0;
		}
	}

	(void)now;
}

void FlyAe3Bridge::update_attitude_cache(hrt_abstime now)
{
	const bool attitude_fresh = _attitude.timestamp > 0 && now - _attitude.timestamp < 200_ms;
	_attitude_normalized_valid = attitude_fresh
				     && ae3nav::normalize_quaternion(_attitude.q, _attitude_normalized_q);

	if (!_attitude_normalized_valid) {
		++_attitude_normalize_failures;
		_attitude_normalized_q[0] = 1.f;
		_attitude_normalized_q[1] = 0.f;
		_attitude_normalized_q[2] = 0.f;
		_attitude_normalized_q[3] = 0.f;
	}
}

void FlyAe3Bridge::send_fc_state(hrt_abstime now)
{
	if (now - _last_fc_state_send < 20_ms) {
		return;
	}

	_last_fc_state_send = now;
	ae3nav::FcStatePayload state{};
	uint32_t flags = 0;

	if (_attitude_normalized_valid) {
		flags |= ae3nav::FcAttitudeValid;
	}

	std::memcpy(state.q, _attitude_normalized_q, sizeof(state.q));
	const bool local_position_fresh = _local_position.timestamp > 0
					  && now - _local_position.timestamp < 500_ms;
	const bool position_valid = local_position_fresh
				    && _local_position.xy_valid && _local_position.z_valid
				    && std::isfinite(_local_position.x) && std::isfinite(_local_position.y)
				    && std::isfinite(_local_position.z);
	const bool velocity_valid = local_position_fresh
				    && _local_position.v_xy_valid && _local_position.v_z_valid
				    && std::isfinite(_local_position.vx) && std::isfinite(_local_position.vy)
				    && std::isfinite(_local_position.vz);

	if (position_valid) {
		flags |= ae3nav::FcPositionValid;
		state.position_ned[0] = _local_position.x;
		state.position_ned[1] = _local_position.y;
		state.position_ned[2] = _local_position.z;
	}

	if (velocity_valid) {
		flags |= ae3nav::FcVelocityValid;
		state.velocity_ned[0] = _local_position.vx;
		state.velocity_ned[1] = _local_position.vy;
		state.velocity_ned[2] = _local_position.vz;
	}

	if (_down_range_timestamp > 0 && now - _down_range_timestamp < 250_ms) {
		flags |= ae3nav::FcDownRangeValid;
		state.down_range_m = _down_range_m;
		state.height_agl_m = _down_range_m;
	}

	if (_vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		flags |= ae3nav::FcArmed;
	}

	if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD) {
		flags |= ae3nav::FcOffboard;
	}

	if (_land_detected.landed) {
		flags |= ae3nav::FcLanded;
	}

	if (_vehicle_status.failsafe) {
		flags |= ae3nav::FcFailsafe;
	}

	if (_param_enable.get()) {
		flags |= ae3nav::FcNavEnable;
	}

	if (_param_abort.get()) {
		flags |= ae3nav::FcAbortRequest;
	}

	if (_perch_active) {
		flags |= ae3nav::FcPerchActive;
	}

	if (_perch_attached) {
		flags |= ae3nav::FcPerchAttached;
	}

	if (_perch_request.refused()) {
		flags |= ae3nav::FcPerchRefused;
	}

	if (_perch_hand_back) {
		flags |= ae3nav::FcPerchHandBack;
	}

	// the ground's command for a perch: the AE3 asks for it from its hover, and lets go when this clears
	if (_ground_wish.update(_param_perch_enable.get(), _param_perch_request.get())) {
		flags |= ae3nav::FcPerchWanted;
	}

	state.status_flags = flags;
	uint8_t encoded[ae3nav::kMaxEncodedFrame] {};
	size_t encoded_length = 0;

	if (ae3nav::encode_frame(ae3nav::MessageId::FcState, _tx_sequence++,
				 static_cast<uint32_t>(now / 1000), _session_id,
				 &state, sizeof(state), encoded, sizeof(encoded), encoded_length)
	    && send_bytes(encoded, encoded_length)) {
		++_tx_frames;
	}
}

bool FlyAe3Bridge::publish_velocity(const ae3nav::ControlCommandPayload &command, hrt_abstime now)
{
	if (!_attitude_normalized_valid) {
		// Counted once per tick in update_attitude_cache(); this tick's
		// Offboard heartbeat is simply skipped rather than published stale.
		return false;
	}

	const ae3nav::Vector3f body{
		command.vx_body_m_s, command.vy_body_m_s, command.vz_body_m_s,
	};
	// Heading only: see body_velocity_to_ned. Rotating a velocity command
	// by roll and pitch asks the vehicle to fly where its tilt points.
	const ae3nav::Vector3f ned = ae3nav::body_velocity_to_ned(
					     _attitude_normalized_q, body);
	trajectory_setpoint_s setpoint{};
	setpoint.timestamp = now;

	for (unsigned i = 0; i < 3; ++i) {
		setpoint.position[i] = NAN;
		setpoint.acceleration[i] = NAN;
		setpoint.jerk[i] = NAN;
	}

	setpoint.velocity[0] = ned.x;
	setpoint.velocity[1] = ned.y;
	setpoint.velocity[2] = ned.z;
	// An absolute yaw setpoint lets PX4's attitude loop close the heading;
	// the rate-only interface closed it through the telemetry round-trip,
	// measured on Gazebo as a 20-25 deg turn overshoot. The rate stays as
	// feed-forward alongside the target.
	setpoint.yaw = (command.command_flags & ae3nav::YawTargetValid)
		       ? command.yaw_target_rad : NAN;
	setpoint.yawspeed = command.yaw_rate_rad_s;

	// Position-setpoint COMMIT. Honoured only when BOTH sides opted in: the
	// AE3 set PositionTargetValid (its ENABLE_POSITION_COMMIT), and this
	// module's AE3_POS_EN parameter is true. The target must also be finite
	// (validator-checked), the local position estimate fresh, and the target
	// within AE3_POS_MAX_D of the current position -- a wild target degrades
	// to today's velocity-only behaviour rather than being flown.
	bool position_used = false;
	const bool full_target = command.command_flags & ae3nav::PositionTargetValid;
	// AltTargetValid: the z axis alone is a position setpoint (altitude
	// anchor); x/y stay NaN and keep flying on velocity. PX4's offboard
	// task supports per-axis position/velocity mixing. n/e still carry the
	// current position, so the distance envelope collapses to |dz|.
	const bool alt_target = !full_target
				&& (command.command_flags & ae3nav::AltTargetValid);

	if (_param_position_enable.get() && (full_target || alt_target)
	    && _local_position.xy_valid && _local_position.z_valid) {
		const float delta_n = command.target_ned_n_m - _local_position.x;
		const float delta_e = command.target_ned_e_m - _local_position.y;
		const float delta_d = command.target_ned_d_m - _local_position.z;
		const float distance = sqrtf(delta_n * delta_n + delta_e * delta_e
					     + delta_d * delta_d);

		if (distance <= _param_position_max_distance.get()) {
			if (full_target) {
				setpoint.position[0] = command.target_ned_n_m;
				setpoint.position[1] = command.target_ned_e_m;
			}

			setpoint.position[2] = command.target_ned_d_m;
			position_used = true;
			++_position_setpoints;

		} else {
			++_position_rejects;
		}
	}

	// trajectory_setpoint has one subscriber that matters, the position
	// controller, and in every mode but Offboard PX4's own flight task
	// (takeoff, hold, land, the pilot's sticks in Position mode) is already
	// publishing to it. A second publisher does not lose to the first: the
	// controller takes whichever arrived last, so the two alternate. Flown
	// that way, PX4's takeoff climbed on a mixture of its own ramp and this
	// module's "zero velocity", slowly enough in one flight of ten to outlast
	// the estimator's dead-reckoning limit (docs/NANO_QUAD.md, nanorate05).
	// PX4's MAVLink receiver has the same rule for the same reason: "only
	// publish setpoint once in OFFBOARD". The heartbeat below is not gated;
	// commander needs it BEFORE the switch to accept Offboard at all.
	if (_vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD) {
		_trajectory_setpoint_pub.publish(setpoint);
		++_setpoints_published;

	} else {
		++_setpoints_withheld;
	}

	offboard_control_mode_s mode{};
	mode.timestamp = now;
	mode.position = position_used;
	mode.velocity = true;
	mode.acceleration = false;
	mode.attitude = false;
	mode.body_rate = false;
	_offboard_mode_pub.publish(mode);
	_publishing = true;
	_last_setpoint_publish = now;
	return true;
}

void FlyAe3Bridge::update_setpoint_output(hrt_abstime now)
{
	if (!_param_enable.get()) {
		_publishing = false;
		_have_command = false;
		_last_valid_command = 0;
		_validator.reset_sequence();
		_limiter.reset();
		return;
	}

	// ceiling_perch flies in Offboard on its own setpoints, and its attitude
	// setpoints hold the vehicle on the ceiling. A second source on
	// trajectory_setpoint and offboard_control_mode would switch the
	// controllers under it, so the bridge stands down, heartbeat included,
	// from the perch's first phase to its last. The one exception is the
	// end of a perch the AE3 asked for: ceiling_perch holds the vehicle
	// and offers it back, and it is this bridge's setpoints arriving again
	// that make it stop (the two overlap for a cycle or two, both holding
	// the vehicle still, so that no cycle goes without).
	const hrt_abstime timeout = static_cast<hrt_abstime>(_param_command_timeout.get() * 1e6f);
	const hrt_abstime grace = static_cast<hrt_abstime>(_param_zero_grace.get() * 1e6f);
	const hrt_abstime age = _last_valid_command > 0 ? now - _last_valid_command : UINT64_MAX;

	if (_perch_active && !_perch_hand_back) {
		if (_publishing) {
			++_perch_yields;
		}

		_publishing = false;
		_limiter.reset();

		// The AE3's commands go on being checked, sequence included: its
		// PerchRequested flag is read from them, and a replayed frame
		// must not let go of the ceiling. A link that has gone quiet
		// starts afresh, as it does below. None of them is flown: at the
		// hand-back only one within the command timeout is.
		if (age > timeout + grace) {
			_have_command = false;
			_last_valid_command = 0;
			_validator.reset_sequence();
		}

		return;
	}

	const bool estimator_ready = (
					     _attitude.timestamp > 0 && now - _attitude.timestamp < 200_ms
					     && _local_position.timestamp > 0 && now - _local_position.timestamp < 500_ms
					     && _local_position.xy_valid && _local_position.z_valid
					     && _local_position.v_xy_valid && _local_position.v_z_valid
					     && std::isfinite(_local_position.x) && std::isfinite(_local_position.y)
					     && std::isfinite(_local_position.z) && std::isfinite(_local_position.vx)
					     && std::isfinite(_local_position.vy) && std::isfinite(_local_position.vz)
					     && !_vehicle_status.failsafe
				     );

	if (!estimator_ready) {
		_publishing = false;
		_have_command = false;
		_last_valid_command = 0;
		_validator.reset_sequence();
		_limiter.reset();
		return;
	}

	const float dt = _last_setpoint_publish > 0 ? (now - _last_setpoint_publish) * 1e-6f : 0.02f;

	if (_have_command && age <= timeout) {
		const ae3nav::ControlCommandPayload limited = _limiter.apply(_latest_command, dt);
		publish_velocity(limited, now);

	} else if (_publishing && age <= timeout + grace) {
		// Route the zero-grace command through the same limiter as any
		// other command instead of publishing an unramped instant stop.
		// This also keeps _limiter's internal previous-velocity state
		// consistent, so a command that resumes before the grace period
		// expires ramps from the last actually-published velocity rather
		// than a stale pre-zero one.
		const ae3nav::ControlCommandPayload limited = _limiter.apply(ae3nav::ControlCommandPayload{}, dt);
		publish_velocity(limited, now);

	} else {
		// Intentionally stop offboard_control_mode as well as setpoints. PX4's
		// native Offboard-loss timeout and configured action now take authority.
		_publishing = false;
		_have_command = false;
		_last_valid_command = 0;
		_validator.reset_sequence();
		_limiter.reset();
	}
}

void FlyAe3Bridge::update_perch_request(hrt_abstime now)
{
	// The AE3 asking for a ceiling perch from its hover, and for the
	// release (PerchRequested; see perch_request.hpp). The bridge keeps
	// publishing until ceiling_perch reports the perch flying, so a perch
	// that is refused costs the AE3 nothing: it is still flying.
	const ae3nav::ControlCommandPayload &command = _latest_command;
	const float speed_xy = sqrtf(_local_position.vx * _local_position.vx + _local_position.vy * _local_position.vy);
	ae3nav::PerchRequest::Input in{};
	in.now_us = now;
	in.enabled = _param_enable.get() && _param_perch_enable.get();
	in.command_new = _command_new;
	in.requested = command.command_flags & ae3nav::PerchRequested;
	in.hover = std::fabs(command.vx_body_m_s) < 1e-4f && std::fabs(command.vy_body_m_s) < 1e-4f
		   && std::fabs(command.vz_body_m_s) < 1e-4f && std::fabs(command.yaw_rate_rad_s) < 1e-4f;
	in.flying = _publishing
		    && _vehicle_status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
		    && _vehicle_status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD
		    && !_land_detected.landed
		    && _local_position.v_xy_valid && _local_position.v_z_valid
		    && speed_xy < kPerchStillSpeedMps && std::fabs(_local_position.vz) < kPerchStillSpeedMps;
	in.perch_active = _perch_active;
	in.perch_releasable = _perch_releasable;

	const ae3nav::PerchRequest::Ask ask = _perch_request.update(in);

	if (ask == ae3nav::PerchRequest::Ask::None) {
		return;
	}

	ceiling_perch_command_s perch_command{};
	perch_command.timestamp = hrt_absolute_time();

	if (ask == ae3nav::PerchRequest::Ask::Perch) {
		perch_command.command = ceiling_perch_command_s::COMMAND_PERCH;
		perch_command.hand_back = true;
		++_perch_asked;

	} else {
		perch_command.command = ceiling_perch_command_s::COMMAND_RELEASE;
		++_perch_releases;
	}

	_ceiling_perch_command_pub.publish(perch_command);
}

void FlyAe3Bridge::run()
{
	PX4_INFO("fly_ae3_bridge v2.0.0 started; no arm/mode/actuator authority");
	_last_open_attempt = 0;

	if (_param_perch_request.get()) {
		PX4_WARN("AE3_PERCH_REQ is set from before this start: it asks for no perch until cleared and set again");
	}

	while (!should_exit()) {
		const hrt_abstime loop_start = hrt_absolute_time();
		update_subscriptions(loop_start);

#ifdef __PX4_POSIX
		const bool transport_open = _configured_udp ? (_udp_fd >= 0) : (_uart_fd >= 0);
#else
		const bool transport_open = _uart_fd >= 0;
#endif

		if (!transport_open) {
			open_transport();
		}

		_command_new = false;
		read_transport(loop_start);
		update_attitude_cache(loop_start);
		send_fc_state(loop_start);
		update_setpoint_output(loop_start);
		update_perch_request(loop_start);

		const hrt_abstime elapsed = hrt_absolute_time() - loop_start;

		if (elapsed < 20_ms) {
			px4_usleep(20_ms - elapsed);
		}
	}

	close_transport();
	PX4_INFO("fly_ae3_bridge stopped");
}

int FlyAe3Bridge::print_status()
{
	PX4_INFO("session=%" PRIu32 " enabled=%d publishing=%d", _session_id,
		 static_cast<int>(_param_enable.get()), static_cast<int>(_publishing));
	PX4_INFO("rx=%" PRIu32 " tx=%" PRIu32 " valid_cmd=%" PRIu32,
		 _rx_frames, _tx_frames, _validator.valid_commands);
	PX4_INFO("decode_err=%" PRIu32 " oversize=%" PRIu32 " transport_err=%" PRIu32,
		 _decoder.decode_errors(), _decoder.oversize_frames(), _transport_errors);
	PX4_INFO("session_fail=%" PRIu32 " seq_fail=%" PRIu32 " nonfinite=%" PRIu32,
		 _validator.session_failures, _validator.sequence_failures,
		 _validator.nonfinite_failures);
	PX4_INFO("physical=%" PRIu32 " flags=%" PRIu32 " semantic=%" PRIu32,
		 _validator.physical_limit_failures, _validator.invalid_flag_failures,
		 _validator.semantic_failures);
	PX4_INFO("AE3 state=%u conf=%.2f faults=0x%04x uptime=%" PRIu32 "ms",
		 _latest_command.nav_state, static_cast<double>(_latest_command.confidence),
		 _latest_command.fault_flags, _latest_health.uptime_ms);
	// The line above is the last ACCEPTED command. Before the AE3's
	// calibration is confirmed it marks no command valid, every one is
	// counted under flags= and refused, and that line stays at its zeros:
	// on the bench (2026-12-04) it read faults=0x0000 with the camera
	// uncalibrated. The health packet is taken whatever the commands are,
	// so its fault bits are what the AE3 says now.
	PX4_INFO("AE3 health: faults=0x%04" PRIx32 " camera=%" PRIu32 " depth=%" PRIu32
		 " rear=%" PRIu32 " frames, failures camera=%u depth=%u rear=%u",
		 _latest_health.fault_flags, _latest_health.camera_frames,
		 _latest_health.depth_frames, _latest_health.rear_frames,
		 static_cast<unsigned>(_latest_health.camera_failures),
		 static_cast<unsigned>(_latest_health.depth_failures),
		 static_cast<unsigned>(_latest_health.rear_failures));
	// What reset the AE3 last: machine.reset_cause() + 1 (0: not known).
	// The numbers are the OpenMV port's; on the AE3's console,
	// [(n, getattr(machine, n)) for n in dir(machine) if n.endswith("RESET")]
	// names them.
	PX4_INFO("AE3 last reset: cause %d (machine.reset_cause() + 1; 0 unknown)",
		 static_cast<int>(_latest_health.watchdog_resets));
	PX4_INFO("attitude_normalize_fail=%" PRIu32 " echo_stale=%" PRIu32,
		 _attitude_normalize_failures, _echo_stale_rejects);
	PX4_INFO("pos_en=%d pos_setpoints=%" PRIu32 " pos_rejects=%" PRIu32,
		 static_cast<int>(_param_position_enable.get()),
		 _position_setpoints, _position_rejects);
	PX4_INFO("setpoints: published=%" PRIu32 " withheld_outside_offboard=%" PRIu32
		 " stood_down_for_perch=%" PRIu32,
		 _setpoints_published, _setpoints_withheld, _perch_yields);
	PX4_INFO("perch_en=%d perch: asked=%" PRIu32 " released=%" PRIu32 " refused=%d flying=%d hand_back=%d",
		 static_cast<int>(_param_perch_enable.get()), _perch_asked, _perch_releases,
		 static_cast<int>(_perch_request.refused()), static_cast<int>(_perch_request.flying()),
		 static_cast<int>(_perch_hand_back));
	PX4_INFO("perch_req=%d%s", static_cast<int>(_param_perch_request.get()),
		 _ground_wish.stale(_param_perch_request.get()) ?
		 " (set from before this start: clear it and set it again to ask for a perch)" : "");
	// A trail refused for want of AE3_TRAIL_EN presents as a climbing
	// `semantic` count and nothing else, which cost three flights and a
	// wrong diagnosis. Print the switch next to the counter that moves.
	PX4_INFO("trail_en=%d", static_cast<int>(_param_trail_enable.get()));
	return 0;
}

int FlyAe3Bridge::print_usage(const char *reason)
{
	if (reason != nullptr) {
		PX4_WARN("%s", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Validates AE3NAV v1 commands, applies independent motion/range limits,
transforms body-FRD velocity to local NED, and publishes velocity Offboard
setpoints (position-setpoint COMMIT only when both AE3_POS_EN and the AE3-side
option are enabled). Native PX4 estimator, controller, commander, arming, and failsafe
tasks are not replaced.

While ceiling_perch flies a perch the bridge publishes nothing. Under
AE3_PERCH_EN the AE3 can ask for one itself: a hover command with the
perch-request flag makes the bridge ask ceiling_perch, which flies the perch
from that hover and offers the vehicle back after it; clearing the flag lets
go. FC_STATE tells the AE3 whether the perch is flying, attached, refused, or
handing the vehicle back.
)DESCR_STR");
	PRINT_MODULE_USAGE_NAME("fly_ae3_bridge", "external");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

ModuleBase::Descriptor FlyAe3Bridge::desc{task_spawn, custom_command, print_usage};

int FlyAe3Bridge::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return FlyAe3Bridge::instantiate(ac, av);
	}, argc, argv);
}

int FlyAe3Bridge::task_spawn(int argc, char *argv[])
{
	desc.task_id = px4_task_spawn_cmd(
			       "fly_ae3_bridge", SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT,
			       3500, reinterpret_cast<px4_main_t>(&FlyAe3Bridge::run_trampoline),
			       static_cast<char *const *>(argv));

	if (desc.task_id < 0) {
		desc.task_id = -1;
		return -errno;
	}

	return PX4_OK;
}

extern "C" __EXPORT int fly_ae3_bridge_main(int argc, char *argv[])
{
	return ModuleBase::main(FlyAe3Bridge::desc, argc, argv);
}
