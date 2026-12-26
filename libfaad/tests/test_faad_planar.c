/* SPDX-License-Identifier: LGPL-2.1-or-later */
/* Borrowed PCM, output scale, packet boundaries and interleaved compatibility. */
#include "faad_internal.h"
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

_Static_assert(offsetof(faad_planar_frame, planes) == 16, "planar pointer alignment");
_Static_assert(FAAD_PLANAR_FRAME_BASELINE == 16 + 8 * sizeof(float *), "planar baseline");

static void empty_frame(const faad_planar_frame *frame)
{
    assert(frame->struct_size == sizeof(*frame));
    assert(!frame->channels && !frame->frame_samples && !frame->sample_rate);
    for (unsigned c = 0; c < FAAD_PLANAR_MAX_CHANNELS; c++) assert(!frame->planes[c]);
}

static void invalid_arguments(faad_decoder *dec, const uint8_t *packet, uint32_t size)
{
    faad_planar_frame frame = {.struct_size = sizeof(frame)};
    uint32_t used = 99, flags = UINT32_MAX;
    assert(faad_decode_frame_planar(dec, packet, size, &used, NULL, &flags)
           == FAAD_ERR_INVALID_ARGUMENT);
    assert(!used && !flags);
    memset(&frame, 0xa5, sizeof(frame));
    frame.struct_size = FAAD_PLANAR_FRAME_BASELINE - 1;
    faad_planar_frame before = frame;
    assert(faad_decode_frame_planar(dec, packet, size, &used, &frame, &flags)
           == FAAD_ERR_INVALID_ARGUMENT);
    assert(!memcmp(&frame, &before, sizeof(frame)));
    frame.struct_size = sizeof(frame);
    assert(faad_decode_frame_planar(NULL, packet, size, &used, &frame, &flags)
           == FAAD_ERR_INVALID_ARGUMENT);
    empty_frame(&frame);
    frame.struct_size = sizeof(frame);
    assert(faad_decode_frame_planar(dec, NULL, size, &used, &frame, &flags)
           == FAAD_ERR_INVALID_ARGUMENT);
    empty_frame(&frame);
    frame.struct_size = sizeof(frame);
    assert(faad_decode_frame_planar(dec, packet, size, NULL, &frame, &flags)
           == FAAD_ERR_INVALID_ARGUMENT);
    empty_frame(&frame);
    frame.struct_size = sizeof(frame);
    assert(faad_decode_frame_planar(dec, packet, 0, &used, &frame, NULL)
           == FAAD_ERR_NEED_MORE_DATA);
    empty_frame(&frame);
}

/* Reuse deeper stack frames after each decode. Borrowed PCM must remain
 * unchanged and later frames must retain overlap/concealment state. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void clobber_stack(void)
{
    volatile uint8_t bytes[16384];
    for (size_t i = 0; i < sizeof(bytes); i++) bytes[i] = (uint8_t)i;
}

static void test_stream(const char *directory, unsigned rate, unsigned input_channels,
                        bool raw, bool mono, bool alternate, bool normalize)
{
    char path[1024];
    snprintf(path, sizeof(path), "%s/lc-%s-%u.aac", directory,
             input_channels == 1 ? "mono" : "stereo", rate);
    FILE *input = fopen(path, "rb");
    assert(input);
    faad_config cfg;
    assert(faad_config_init(&cfg, sizeof(cfg)) == FAAD_OK);
    cfg.stream_format = raw ? FAAD_STREAM_RAW : FAAD_STREAM_ADTS;
    cfg.output_format = FAAD_OUTPUT_FLOAT;
    cfg.downmix_mode = mono ? FAAD_DOWNMIX_MONO : FAAD_DOWNMIX_NONE;
    if (normalize) cfg.drc_target_level = -10.0f;
    uint16_t asc = (FAAD_OBJ_LC << 11) | ((rate == 44100 ? 4u : 3u) << 7)
                   | (input_channels << 3);
    uint8_t asc_bytes[] = {(uint8_t)(asc >> 8), (uint8_t)asc};
    faad_decoder *reference = NULL, *planar = NULL;
    assert(faad_decoder_open(&cfg, raw ? asc_bytes : NULL, raw ? 2 : 0, &reference) == FAAD_OK);
    /* The planar API has float behavior independently of this setting. */
    if (!alternate) cfg.output_format = FAAD_OUTPUT_16BIT;
    assert(faad_decoder_open(&cfg, raw ? asc_bytes : NULL, raw ? 2 : 0, &planar) == FAAD_OK);
    faad_stream_info info = {.struct_size = sizeof(info)};
    assert(faad_decoder_get_info(reference, &info) == FAAD_OK);
    float *pcm = malloc(info.max_output_bytes);
    float *interleaved = alternate ? malloc(info.max_output_bytes) : NULL;
    assert(pcm && (!alternate || interleaved));
    uint32_t capacity = info.max_output_bytes;
    size_t allocated = planar->allocated_bytes;
    unsigned packets = 0, expected_channels = mono ? 1 : input_channels;
    double energy = 0.0;
    float peak = 0.0f;
    uint8_t packet[2048];
    while (fread(packet, 1, 7, input) == 7) {
        assert(packet[0] == 255 && (packet[1] & 1));
        uint32_t length = ((packet[3] & 3u) << 11) | ((unsigned)packet[4] << 3) | (packet[5] >> 5);
        assert(length > 7 && length <= sizeof(packet));
        assert(fread(packet + 7, 1, length - 7, input) == length - 7);
        const uint8_t *data = packet + (raw ? 7 : 0);
        uint32_t size = length - (raw ? 7 : 0);
        if (!packets) invalid_arguments(planar, data, size);
        if (packets == 2) {
            assert(faad_decoder_flush(reference) == FAAD_OK);
            assert(faad_decoder_flush(planar) == FAAD_OK);
        }
#ifndef FAAD_DISABLE_DRC
        if (normalize) {
            /* Exercise output normalization without needing an encoder to
             * write DRC metadata into the tone fixtures. */
            reference->drc.ref_present = planar->drc.ref_present = true;
            reference->drc.ref = planar->drc.ref = 127;
        }
#else
        assert(!normalize);
#endif
        uint32_t used, written, flags, reference_used, reference_flags;
        assert(faad_decode_frame(reference, data, size, &reference_used, pcm,
                                 capacity, &written, &reference_flags) == FAAD_OK);
        assert(reference_used == size);
        if (alternate && (packets & 1)) {
            uint32_t actual_written;
            assert(faad_decode_frame(planar, data, size, &used, interleaved,
                                      capacity, &actual_written, &flags) == FAAD_OK);
            assert(used == size && actual_written == written && flags == reference_flags);
            assert(!memcmp(pcm, interleaved, written));
        } else {
            struct { faad_planar_frame frame; uint8_t tail[16]; } output;
            memset(&output, 0xa5, sizeof(output));
            output.frame.struct_size = sizeof(output);
            if (!raw) {
                assert(faad_decode_frame_planar(planar, data, size - 1, &used,
                                                &output.frame, &flags) == FAAD_ERR_NEED_MORE_DATA);
                empty_frame(&output.frame);
                assert(!used && !flags);
                output.frame.struct_size = sizeof(output);
            }
            assert(faad_decode_frame_planar(planar, data, size, &used, &output.frame, &flags) == FAAD_OK);
            clobber_stack();
            const faad_planar_frame *frame = &output.frame;
            assert(frame->struct_size == sizeof(*frame));
            for (unsigned i = 0; i < sizeof(output.tail); i++) assert(output.tail[i] == 0xa5);
            assert(used == size && flags == reference_flags);
            assert(frame->channels == expected_channels && frame->sample_rate == rate);
            assert(frame->frame_samples == 1024);
            assert(written == frame->channels * frame->frame_samples * sizeof(float));
            assert(frame->planes[0] == planar->pcm); /* borrowed storage, no PCM copy */
            for (unsigned c = 0; c < expected_channels; c++) {
                assert(frame->planes[c] == planar->pcm + c * FRAME_LEN_LONG);
                for (unsigned i = 0; i < frame->frame_samples; i++) {
                    float value = frame->planes[c][i] / FAAD_PLANAR_FULL_SCALE;
                    assert(isfinite(value));
                    assert(value == pcm[i * expected_channels + c]);
                    if (fabsf(value) > peak) peak = fabsf(value);
                    energy += (double)value * value;
                }
            }
            for (unsigned c = expected_channels; c < FAAD_PLANAR_MAX_CHANNELS; c++)
                assert(frame->planes[c] == NULL);
            info.struct_size = sizeof(info);
            float first = frame->planes[0][0];
            assert(faad_decoder_get_info(planar, &info) == FAAD_OK);
            assert(frame->planes[0][0] == first);
            assert(info.channels == frame->channels && info.frame_samples == frame->frame_samples);
        }
        assert(planar->allocated_bytes == allocated); /* LC decode needs no new state */
        packets++;
    }
    assert(feof(input) && !ferror(input) && packets >= 4 && energy > 0.01);
    if (normalize) assert(peak > 1.0f); /* float headroom survives a 16-bit config */
    assert(fclose(input) == 0);
    free(interleaved);
    free(pcm);
    assert(faad_decoder_close(&planar) == FAAD_OK && !planar);
    assert(faad_decoder_close(&reference) == FAAD_OK && !reference);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    for (unsigned rate = 44100; rate <= 48000; rate += 3900) {
        for (unsigned channels = 1; channels <= (MAX_CHANNELS < 2 ? 1u : 2u); channels++) {
            test_stream(argv[1], rate, channels, false, false, false, false);
            test_stream(argv[1], rate, channels, true, false, false, false);
            test_stream(argv[1], rate, channels, true, false, true, false);
        }
        if (MAX_CHANNELS >= 2) test_stream(argv[1], rate, 2, true, true, false, false);
#ifndef FAAD_DISABLE_DRC
        test_stream(argv[1], rate, 1, true, false, false, true);
#endif
    }
    puts("Borrowed planar PCM, scale, mono/stereo, downmix, errors, flush and mixed APIs passed");
    return 0;
}
