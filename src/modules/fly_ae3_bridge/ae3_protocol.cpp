#include "ae3_protocol.hpp"

#include <cstring>

namespace ae3nav
{

uint16_t crc16_ccitt(const uint8_t *data, size_t length, uint16_t initial)
{
	uint16_t crc = initial;

	for (size_t i = 0; i < length; ++i) {
		crc ^= static_cast<uint16_t>(data[i]) << 8;

		for (unsigned bit = 0; bit < 8; ++bit) {
			crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
			      : static_cast<uint16_t>(crc << 1);
		}
	}

	return crc;
}

bool cobs_encode(const uint8_t *input, size_t input_length,
		 uint8_t *output, size_t output_capacity, size_t &output_length)
{
	if (output_capacity == 0) {
		return false;
	}

	size_t read_index = 0;
	size_t write_index = 1;
	size_t code_index = 0;
	uint8_t code = 1;

	while (read_index < input_length) {
		if (input[read_index] == 0) {
			output[code_index] = code;

			if (write_index >= output_capacity) {
				return false;
			}

			code_index = write_index++;
			code = 1;
			++read_index;

		} else {
			if (write_index >= output_capacity) {
				return false;
			}

			output[write_index++] = input[read_index++];
			++code;

			if (code == 0xFF) {
				output[code_index] = code;

				if (write_index >= output_capacity) {
					return false;
				}

				code_index = write_index++;
				code = 1;
			}
		}

		if (write_index > output_capacity) {
			return false;
		}
	}

	output[code_index] = code;
	output_length = write_index;
	return true;
}

bool cobs_decode(const uint8_t *input, size_t input_length,
		 uint8_t *output, size_t output_capacity, size_t &output_length)
{
	if (input_length == 0) {
		return false;
	}

	size_t read_index = 0;
	size_t write_index = 0;

	while (read_index < input_length) {
		const uint8_t code = input[read_index++];

		if (code == 0) {
			return false;
		}

		const size_t block_length = static_cast<size_t>(code) - 1;

		if (read_index + block_length > input_length || write_index + block_length > output_capacity) {
			return false;
		}

		std::memcpy(output + write_index, input + read_index, block_length);
		read_index += block_length;
		write_index += block_length;

		if (code != 0xFF && read_index < input_length) {
			if (write_index >= output_capacity) {
				return false;
			}

			output[write_index++] = 0;
		}
	}

	output_length = write_index;
	return true;
}

bool encode_frame(MessageId message_id, uint16_t sequence, uint32_t timestamp_ms,
		  uint32_t session_id, const void *payload, uint16_t payload_length,
		  uint8_t *output, size_t output_capacity, size_t &output_length)
{
	if (payload_length > kMaxPayload || output_capacity < 2) {
		return false;
	}

	FixedArray<uint8_t, kMaxRawFrame> raw{};
	Header header{};
	header.magic = kMagic;
	header.version = kVersion;
	header.message_id = static_cast<uint8_t>(message_id);
	header.payload_length = payload_length;
	header.sequence = sequence;
	header.timestamp_ms = timestamp_ms;
	header.session_id = session_id;
	std::memcpy(raw.data(), &header, sizeof(header));

	if (payload_length > 0 && payload != nullptr) {
		std::memcpy(raw.data() + sizeof(header), payload, payload_length);
	}

	const size_t without_crc = sizeof(header) + payload_length;
	const uint16_t crc = crc16_ccitt(raw.data(), without_crc);
	std::memcpy(raw.data() + without_crc, &crc, sizeof(crc));
	size_t encoded_length = 0;

	if (!cobs_encode(raw.data(), without_crc + sizeof(crc), output,
			 output_capacity - 1, encoded_length)) {
		return false;
	}

	output[encoded_length] = 0;
	output_length = encoded_length + 1;
	return true;
}

bool decode_frame(const uint8_t *encoded, size_t encoded_length, DecodedFrame &frame)
{
	FixedArray<uint8_t, kMaxRawFrame> raw{};
	size_t raw_length = 0;

	if (!cobs_decode(encoded, encoded_length, raw.data(), raw.size(), raw_length)) {
		return false;
	}

	if (raw_length < sizeof(Header) + sizeof(uint16_t)) {
		return false;
	}

	Header header{};
	std::memcpy(&header, raw.data(), sizeof(header));

	if (header.magic != kMagic || header.version != kVersion || header.payload_length > kMaxPayload) {
		return false;
	}

	const size_t expected = sizeof(Header) + header.payload_length + sizeof(uint16_t);

	if (raw_length != expected) {
		return false;
	}

	uint16_t received_crc = 0;
	std::memcpy(&received_crc, raw.data() + expected - sizeof(received_crc), sizeof(received_crc));

	if (received_crc != crc16_ccitt(raw.data(), expected - sizeof(received_crc))) {
		return false;
	}

	frame.header = header;

	if (header.payload_length > 0) {
		std::memcpy(frame.payload.data(), raw.data() + sizeof(Header), header.payload_length);
	}

	return true;
}

bool StreamDecoder::ingest(uint8_t value, DecodedFrame &frame)
{
	if (value == 0) {
		if (_discard_until_delimiter) {
			_discard_until_delimiter = false;
			_length = 0;
			return false;
		}

		if (_length == 0) {
			return false;
		}

		const bool valid = decode_frame(_encoded.data(), _length, frame);
		_length = 0;

		if (valid) {
			++_valid_frames;
			return true;
		}

		++_decode_errors;
		return false;
	}

	if (_discard_until_delimiter) {
		return false;
	}

	if (_length >= _encoded.size()) {
		_length = 0;
		_discard_until_delimiter = true;
		++_oversize_frames;
		return false;
	}

	_encoded[_length++] = value;
	return false;
}

void StreamDecoder::reset()
{
	_length = 0;
	_discard_until_delimiter = false;
}

} // namespace ae3nav
