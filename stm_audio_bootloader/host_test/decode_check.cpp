/*
 * decode_check.cpp -- host-side round-trip check for the FSK audio
 * bootloader encoding, using the REAL device-side Demodulator and
 * PacketDecoder classes (both pure portable C++, no HAL dependency).
 *
 * Reads a mono 16-bit WAV produced by stm_audio_bootloader/fsk/encoder.py,
 * demodulates it exactly the way bootloader.cc's
 * process_audio_block_codec_bootloader() does (same hysteresis threshold,
 * same per-page Reset()/Sync() sequencing), reconstructs the flash image,
 * and diffs it against the source .bin. This validates the encoding/
 * framing logic is unchanged after editing encoder.py's per-page blank
 * duration -- it does NOT and CANNOT validate real on-device flash-erase
 * timing margins, which need actual hardware.
 *
 * Usage: decode_check <firmware.bin> <firmware.wav>
 */
#include "stm_audio_bootloader/fsk/demodulator.h"
#include "stm_audio_bootloader/fsk/packet_decoder.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace stm_audio_bootloader;

namespace {

const int kBlockSize = 16384;
const int kHostPacketSize = 256;
const int kPacketsPerBlock = kBlockSize / kHostPacketSize;

std::vector<int16_t> read_wav_mono16(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f) { perror(path); exit(1); }

	uint8_t header[44];
	if (fread(header, 1, 44, f) != 44) { fprintf(stderr, "short wav header\n"); exit(1); }
	// Assume canonical 44-byte PCM header (matches audio_stream_writer.py's writer).
	uint32_t data_size = header[40] | (header[41] << 8) | (header[42] << 16) | ((uint32_t)header[43] << 24);

	std::vector<int16_t> samples(data_size / 2);
	size_t n = fread(samples.data(), 2, samples.size(), f);
	samples.resize(n);
	fclose(f);
	return samples;
}

std::vector<uint8_t> read_bin(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f) { perror(path); exit(1); }
	fseek(f, 0, SEEK_END);
	long size = ftell(f);
	fseek(f, 0, SEEK_SET);
	std::vector<uint8_t> data(size);
	size_t n = fread(data.data(), 1, size, f);
	data.resize(n);
	fclose(f);
	return data;
}

} // namespace

int main(int argc, char **argv)
{
	if (argc != 3) {
		fprintf(stderr, "usage: %s <firmware.bin> <firmware.wav>\n", argv[0]);
		return 2;
	}

	std::vector<uint8_t> original = read_bin(argv[1]);
	std::vector<int16_t> samples = read_wav_mono16(argv[2]);
	printf("original: %zu bytes, wav: %zu samples\n", original.size(), samples.size());

	Demodulator demodulator;
	PacketDecoder decoder;
	demodulator.Init(16, 8, 4);
	decoder.Init();
	decoder.Reset();
	demodulator.Sync();

	std::vector<uint8_t> reconstructed;
	reconstructed.reserve(original.size() + kBlockSize);

	int packet_index = 0;
	int sync_errors = 0, crc_errors = 0, eot_count = 0;

	bool last_sample = false;
	for (size_t i = 0; i < samples.size() && reconstructed.size() < original.size(); i++) {
		int32_t in_check = samples[i];
		bool sample;
		if (last_sample) {
			sample = !(in_check < -300);
		} else {
			sample = (in_check > 400);
		}
		last_sample = sample;
		demodulator.PushSample(sample);

		while (demodulator.available()) {
			uint8_t symbol = demodulator.NextSymbol();
			PacketDecoderState state = decoder.ProcessSymbol(symbol);
			switch (state) {
				case PACKET_DECODER_STATE_OK: {
					reconstructed.insert(reconstructed.end(), decoder.packet_data(), decoder.packet_data() + kHostPacketSize);
					++packet_index;
					if ((packet_index % kPacketsPerBlock) == 0) {
						decoder.Reset();
						demodulator.Sync();
					} else {
						decoder.Reset();
					}
					break;
				}
				case PACKET_DECODER_STATE_ERROR_SYNC:
					++sync_errors;
					decoder.Reset();
					demodulator.Sync();
					break;
				case PACKET_DECODER_STATE_ERROR_CRC:
					++crc_errors;
					decoder.Reset();
					demodulator.Sync();
					break;
				case PACKET_DECODER_STATE_END_OF_TRANSMISSION:
					++eot_count;
					decoder.Reset();
					demodulator.Sync();
					break;
				default:
					break;
			}
		}
	}

	printf("decoded %zu bytes (%d packets), sync_errors=%d crc_errors=%d eot=%d\n",
	       reconstructed.size(), packet_index, sync_errors, crc_errors, eot_count);

	if (reconstructed.size() < original.size()) {
		printf("FAIL: decoded fewer bytes than the original binary\n");
		return 1;
	}

	bool match = std::memcmp(reconstructed.data(), original.data(), original.size()) == 0;
	printf(match ? "PASS: reconstructed image matches original byte-for-byte\n"
	             : "FAIL: reconstructed image does NOT match original\n");

	if (!match) {
		for (size_t i = 0; i < original.size(); i++) {
			if (reconstructed[i] != original[i]) {
				printf("first mismatch at byte %zu: got 0x%02x expected 0x%02x\n",
				       i, reconstructed[i], original[i]);
				break;
			}
		}
	}

	return match ? 0 : 1;
}
