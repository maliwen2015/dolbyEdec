/*
 * test_dolby_e.c - Dolby E decoder test program.
 *
 * This program is both the unit-test suite for the decoder and a small
 * command-line decoder tool. It contains a synthetic Dolby E encoder
 * (using the same bitstream layout documented in dolby_e_format.h) so the
 * tests can verify end-to-end round-trip behavior without requiring
 * external test vectors.
 *
 * Build:
 *   make            # builds libdolbye.a and test_dolby_e
 *   ./test_dolby_e  # runs the test suite, exits 0 on success
 *
 * CLI usage:
 *   ./test_dolby_e --decode <infile.dbe> <outfile.raw>
 *      Reads a Dolby E bitstream from <infile.dbe>, decodes the first
 *      frame, and writes interleaved 24-bit PCM (big-endian, 3 bytes per
 *      sample) to <outfile.raw>.
 */
#include "dolby_e.h"
#include "dolby_e_format.h"
#include "bitstream.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

/* M_PI is not part of strict ISO C99; define it ourselves. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ================================================================== */
/* Test framework                                                     */
/* ================================================================== */

static int s_tests_run    = 0;
static int s_tests_failed = 0;

#define CHECK(cond, msg)                                                  \
    do {                                                                  \
        if (!(cond)) {                                                    \
            fprintf(stderr, "  FAIL: %s (%s:%d)\n",                       \
                    (msg), __FILE__, __LINE__);                           \
            s_tests_failed++;                                             \
        }                                                                 \
    } while (0)

#define CHECK_INT(actual, expected, msg)                                  \
    do {                                                                  \
        long a_ = (long)(actual);                                         \
        long e_ = (long)(expected);                                       \
        if (a_ != e_) {                                                   \
            fprintf(stderr,                                               \
                    "  FAIL: %s (got %ld, expected %ld) (%s:%d)\n",       \
                    (msg), a_, e_, __FILE__, __LINE__);                   \
            s_tests_failed++;                                             \
        }                                                                 \
    } while (0)

#define BEGIN_TEST(name)                                                  \
    do {                                                                  \
        printf("[test] %s\n", name);                                      \
        s_tests_run++;                                                    \
    } while (0)

/* ================================================================== */
/* Synthetic encoder                                                  */
/* ================================================================== */

typedef struct {
    uint32_t sample_rate;     /* 48000 / 44100 / 32000          */
    uint32_t frame_samples;   /* 960 or 1920                    */
    uint8_t  bit_depth;       /* 16 or 20                        */
    uint8_t  nb_programs;
    uint8_t  nb_sub_blocks;   /* 1..8, must divide frame_samples */
    uint8_t  chan_alloc[DOLBY_E_MAX_PROGRAMS];
    uint8_t  metadata_size[DOLBY_E_MAX_PROGRAMS];  /* 0..63        */
    uint8_t  word_length_code;  /* 0=8b, 1=12b, 2=16b, 3=20b     */
} de_encoder_config_t;

/* Compute bit_length(x) for x >= 0 (0 -> 0, 1 -> 1, 7 -> 3, 8 -> 4). */
static int bit_length_u32(uint32_t x) {
    int n = 0;
    while (x) { x >>= 1; n++; }
    return n;
}

/* Compute the scale_factor needed so that |sample| >> scale_factor fits
 * in a signed mantissa of `mant_bits` bits. Returns 0..31. */
static uint32_t compute_scale_factor(int32_t max_abs_sample, int mant_bits) {
    if (max_abs_sample == 0) return 0;
    uint32_t a = (uint32_t)(max_abs_sample < 0 ? -(int64_t)max_abs_sample
                                               : max_abs_sample);
    int L = bit_length_u32(a);
    int sf = L - (mant_bits - 1);
    if (sf < 0) sf = 0;
    if (sf > DE_SCALE_FACTOR_MAX) sf = DE_SCALE_FACTOR_MAX;
    return (uint32_t)sf;
}

/* Encode one Dolby E frame.
 *
 *   cfg       - encoder configuration
 *   pcm       - interleaved int32_t PCM, 24-bit left-justified,
 *               length = frame_samples * nb_channels_total
 *   out       - output buffer (must be large enough; use at least
 *               frame_samples * total_channels * 3 bytes as a safe upper bound)
 *   out_cap   - capacity of `out` in bytes
 *   out_used  - on return, number of bytes written
 *
 * Returns 0 on success, non-zero on error.
 */
static int de_encode_frame(const de_encoder_config_t *cfg,
                           const int32_t *pcm,
                           uint8_t *out, size_t out_cap,
                           size_t *out_used) {
    bitwriter_t bw;
    bw_init(&bw, out, out_cap);

    /* Validate config. */
    int sr_code = de_code_from_sample_rate(cfg->sample_rate);
    int fs_code = de_code_from_frame_samples(cfg->frame_samples);
    if (sr_code < 0 || fs_code < 0) return -1;
    if (cfg->nb_programs == 0 || cfg->nb_programs > DOLBY_E_MAX_PROGRAMS) return -1;
    if (cfg->nb_sub_blocks == 0 || cfg->nb_sub_blocks > DOLBY_E_MAX_SUB_BLOCKS) return -1;
    if (cfg->frame_samples % cfg->nb_sub_blocks != 0) return -1;
    if (cfg->bit_depth != 16 && cfg->bit_depth != 20) return -1;
    if (cfg->word_length_code > 3) return -1;

    int mant_bits = de_mant_bits_from_code(cfg->word_length_code);
    if (mant_bits == 0) return -1;

    /* Compute total channel count and per-program base offset. */
    uint8_t total_ch = 0;
    uint8_t prog_base[DOLBY_E_MAX_PROGRAMS];
    for (uint8_t p = 0; p < cfg->nb_programs; p++) {
        uint8_t nch = 0;
        if (!dolby_e_chan_alloc_info(cfg->chan_alloc[p], &nch, NULL)) return -1;
        prog_base[p] = total_ch;
        total_ch += nch;
    }
    if (total_ch > DOLBY_E_MAX_CHANNELS) return -1;

    /* Sync word. */
    bw_write(&bw, DE_SYNC_WORD, 32);

    /* Header. */
    bw_write(&bw, (uint32_t)fs_code,                       DE_W_FRAME_SIZE_CODE);
    bw_write(&bw, (uint32_t)sr_code,                       DE_W_SAMPLE_RATE_CODE);
    bw_write(&bw, cfg->bit_depth == 20 ? 1u : 0u,          DE_W_BIT_DEPTH_CODE);
    bw_write(&bw, (uint32_t)cfg->nb_programs - 1u,         DE_W_NB_PROGRAMS_M1);
    bw_write(&bw, (uint32_t)cfg->nb_sub_blocks - 1u,       DE_W_NB_SUB_BLOCKS_M1);
    bw_write(&bw, 0,                                       DE_W_HEADER_RESERVED);
    /* Pad to byte boundary (4 bits of zero). */
    bw_align_byte(&bw);

    /* Program table. */
    for (uint8_t p = 0; p < cfg->nb_programs; p++) {
        bw_write(&bw, cfg->chan_alloc[p],            DE_W_CHAN_ALLOC);
        bw_write(&bw, cfg->metadata_size[p],         DE_W_METADATA_SIZE);
        bw_write(&bw, 0,                              DE_W_PROG_RESERVED);
        /* 16 bits total -> byte aligned. */
        for (uint8_t i = 0; i < cfg->metadata_size[p]; i++) {
            bw_write(&bw, (uint32_t)(0xA5 ^ (i + p)), 8);  /* recognizable filler */
        }
    }

    /* Audio data: for each sub-block, for each program, for each channel. */
    uint32_t sub_block_size = cfg->frame_samples / cfg->nb_sub_blocks;

    for (uint8_t sb = 0; sb < cfg->nb_sub_blocks; sb++) {
        uint32_t sample_base = (uint32_t)sb * sub_block_size;

        for (uint8_t p = 0; p < cfg->nb_programs; p++) {
            uint8_t nch = 0;
            (void)dolby_e_chan_alloc_info(cfg->chan_alloc[p], &nch, NULL);
            uint8_t base = prog_base[p];

            for (uint8_t c = 0; c < nch; c++) {
                /* Find max abs in this sub-block for this channel. */
                int32_t max_abs = 0;
                for (uint32_t s = 0; s < sub_block_size; s++) {
                    uint32_t idx = (sample_base + s) * total_ch + base + c;
                    int32_t v = pcm[idx];
                    int32_t a = v < 0 ? -v : v;
                    if (a > max_abs) max_abs = a;
                }
                uint32_t sf = compute_scale_factor(max_abs, mant_bits);

                bw_write(&bw, sf,                       DE_W_SCALE_FACTOR);
                bw_write(&bw, cfg->word_length_code,    DE_W_WORD_LENGTH_CODE);

                for (uint32_t s = 0; s < sub_block_size; s++) {
                    uint32_t idx = (sample_base + s) * total_ch + base + c;
                    int32_t v = pcm[idx];
                    int32_t mant = v >> sf;  /* arithmetic shift, sign-preserving */
                    /* Mask to mant_bits signed. */
                    if (mant_bits < 32) {
                        uint32_t mask = (1u << mant_bits) - 1u;
                        mant = (int32_t)((uint32_t)mant & mask);
                    }
                    bw_write(&bw, (uint32_t)mant, mant_bits);
                }
            }
        }
        bw_align_byte(&bw);
    }

    if (bw.error) return -1;
    *out_used = bw_bytes_used(&bw);
    return 0;
}

/* ================================================================== */
/* Test helpers                                                       */
/* ================================================================== */

/* Generate a sine wave into an interleaved PCM buffer.
 *   pcm         - output buffer
 *   total_ch    - interleaved channel count
 *   nb_samples  - per channel
 *   freq_hz     - tone frequency
 *   sample_rate - Hz
 *   amplitude   - peak amplitude (int32 units, 24-bit PCM left-justified)
 */
static void gen_sine(int32_t *pcm, uint8_t total_ch, uint32_t nb_samples,
                     double freq_hz, uint32_t sample_rate, int32_t amplitude) {
    for (uint32_t s = 0; s < nb_samples; s++) {
        double t = (double)s / sample_rate;
        double v = sin(2.0 * M_PI * freq_hz * t);
        int32_t sample = (int32_t)(v * amplitude);
        for (uint8_t c = 0; c < total_ch; c++) {
            pcm[s * total_ch + c] = sample;
        }
    }
}

/* Generate a small-amplitude sine that fits losslessly in mant_bits with
 * scale_factor == 0. */
static void gen_sine_lossless(int32_t *pcm, uint8_t total_ch,
                              uint32_t nb_samples, double freq_hz,
                              uint32_t sample_rate, int mant_bits) {
    int32_t amp = (1 << (mant_bits - 1)) - 1;  /* fits signed */
    gen_sine(pcm, total_ch, nb_samples, freq_hz, sample_rate, amp);
}

/* ================================================================== */
/* Tests                                                              */
/* ================================================================== */

/* A simple mono 960-sample frame with 20-bit mantissa, lossless. */
static void test_basic_mono_960(void) {
    BEGIN_TEST("basic mono 960 samples, 20-bit mantissa, lossless");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_MONO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;  /* 20-bit */

    uint8_t total_ch = 1;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 20);

    uint8_t *buf = calloc(1, 4096);
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, 4096, &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    /* Decode. */
    dolby_e_decoder_t *dec = NULL;
    dolby_e_error_t err = dolby_e_decoder_create(&dec);
    CHECK_INT(err, DOLBY_E_OK, "decoder_create");
    CHECK(dec != NULL, "decoder handle is NULL");

    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    err = dolby_e_decoder_decode(dec, buf, used, out, &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(out_samples, cfg.frame_samples, "decoded sample count");
    CHECK_INT(info.nb_programs, 1, "nb_programs");
    CHECK_INT(info.nb_channels_total, 1, "nb_channels_total");
    CHECK_INT(info.frame_samples, 960, "frame_samples");
    CHECK_INT(info.sample_rate, 48000, "sample_rate");
    CHECK_INT(info.bit_depth, 20, "bit_depth");
    CHECK_INT(info.programs[0].chan_alloc, DOLBY_E_CHAN_MONO, "chan_alloc");

    /* Lossless round-trip: samples must match exactly. */
    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples; i++) {
        if (out[i] != pcm[i]) {
            if (mismatches < 5) {
                fprintf(stderr, "  sample[%u]: got %d, expected %d\n",
                        i, out[i], pcm[i]);
            }
            mismatches++;
        }
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    free(pcm); free(buf); free(out);
    dolby_e_decoder_destroy(dec);
}

/* 5.1 config, 1920 samples, 4 sub-blocks, 16-bit mantissa. */
static void test_5_1_1920(void) {
    BEGIN_TEST("5.1 config, 1920 samples, 4 sub-blocks, 16-bit");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 1920;
    cfg.bit_depth        = 16;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 4;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_5_1;
    cfg.metadata_size[0] = 4;  /* 4 bytes of metadata */
    cfg.word_length_code = 2;  /* 16-bit */

    uint8_t total_ch = 6;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 440.0,
                      cfg.sample_rate, 16);

    uint8_t *buf = calloc(1, 1 << 16);
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, 1 << 16, &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);

    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(out_samples, 1920, "decoded sample count");
    CHECK_INT(info.nb_channels_total, 6, "5.1 has 6 channels");
    CHECK_INT(info.programs[0].nb_channels, 6, "program channels");
    CHECK_INT(info.programs[0].chan_alloc, DOLBY_E_CHAN_5_1, "chan_alloc");
    CHECK_INT(info.programs[0].metadata_size, 4, "metadata_size");

    /* Verify lossless round-trip (16-bit mantissa with small amplitude). */
    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples * total_ch; i++) {
        if (out[i] != pcm[i]) {
            if (mismatches < 5) {
                fprintf(stderr, "  sample[%u]: got %d, expected %d\n",
                        i, out[i], pcm[i]);
            }
            mismatches++;
        }
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    /* Check channel map: L,R,C,LFE,Ls,Rs. */
    CHECK_INT(info.programs[0].chan_map[0], DOLBY_E_CH_L,   "ch0=L");
    CHECK_INT(info.programs[0].chan_map[1], DOLBY_E_CH_R,   "ch1=R");
    CHECK_INT(info.programs[0].chan_map[2], DOLBY_E_CH_C,   "ch2=C");
    CHECK_INT(info.programs[0].chan_map[3], DOLBY_E_CH_LFE, "ch3=LFE");
    CHECK_INT(info.programs[0].chan_map[4], DOLBY_E_CH_Ls,  "ch4=Ls");
    CHECK_INT(info.programs[0].chan_map[5], DOLBY_E_CH_Rs,  "ch5=Rs");

    free(pcm); free(buf); free(out);
    dolby_e_decoder_destroy(dec);
}

/* 7.1 config, 960 samples, 8 sub-blocks, 20-bit mantissa. */
static void test_7_1_960(void) {
    BEGIN_TEST("7.1 config, 960 samples, 8 sub-blocks, 20-bit");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 8;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_7_1;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;  /* 20-bit */

    uint8_t total_ch = 8;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 20);

    uint8_t *buf = calloc(1, 1 << 16);
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, 1 << 16, &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);

    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(out_samples, 960, "decoded sample count");
    CHECK_INT(info.nb_channels_total, 8, "7.1 has 8 channels");
    CHECK_INT(info.programs[0].chan_map[7], DOLBY_E_CH_Rb, "ch7=Rb");

    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples * total_ch; i++) {
        if (out[i] != pcm[i]) {
            if (mismatches < 5) {
                fprintf(stderr, "  sample[%u]: got %d, expected %d\n",
                        i, out[i], pcm[i]);
            }
            mismatches++;
        }
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    free(pcm); free(buf); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Loud signal: scale_factor > 0, expect bounded quantization error. */
static void test_loud_signal_with_quantization(void) {
    BEGIN_TEST("loud signal, scale_factor > 0, bounded error");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 0;  /* 8-bit mantissa -> heavy quantization */

    uint8_t total_ch = 2;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    /* Full-scale sine at 24-bit PCM left-justified (int32 units). */
    gen_sine(pcm, total_ch, cfg.frame_samples, 1000.0, cfg.sample_rate,
             0x7FFFFF00);

    uint8_t *buf = calloc(1, 1 << 16);
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, 1 << 16, &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);

    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");

    /* With 8-bit mantissa and full-scale input, scale_factor will be
     * ~24 (bit_length(2^31) - 7 = 31 - 7 = 24). Error per sample <= 2^24. */
    int32_t max_err = 0;
    double sum_sq_err = 0.0;
    double sum_sq_orig = 0.0;
    size_t N = (size_t)cfg.frame_samples * total_ch;
    for (size_t i = 0; i < N; i++) {
        double d = (double)out[i] - (double)pcm[i];
        double ad = d < 0 ? -d : d;
        if (ad > (double)max_err) max_err = (int32_t)ad;
        sum_sq_err  += d * d;
        double v = (double)pcm[i];
        sum_sq_orig += v * v;
    }
    /* The quantization step is 2^scale_factor. For 8-bit and full-scale,
     * scale_factor = 31 - 7 = 24, so error <= 2^24 = 16777216. */
    CHECK(max_err <= (1 << 24), "max error exceeds 2^24");
    /* SNR should be at least ~30 dB (8-bit PCM has ~48 dB SNR; we are
     * generous because block-floating-point adds no extra noise here). */
    double rms_orig = sqrt(sum_sq_orig / (double)N);
    double rms_err  = sqrt(sum_sq_err  / (double)N);
    double snr_db = (rms_err > 0.0) ? 20.0 * log10(rms_orig / rms_err)
                                    : 999.0;
    fprintf(stderr, "  info: max_err=%d snr=%.1f dB\n", max_err, snr_db);
    CHECK(snr_db > 30.0, "SNR too low");

    free(pcm); free(buf); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Multi-program frame: stereo + mono (3 channels total). */
static void test_multi_program(void) {
    BEGIN_TEST("multi-program (stereo + mono)");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 2;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;   /* 2 ch */
    cfg.chan_alloc[1]    = DOLBY_E_CHAN_MONO;     /* 1 ch  */
    cfg.metadata_size[0] = 0;
    cfg.metadata_size[1] = 0;
    cfg.word_length_code = 3;

    uint8_t total_ch = 3;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    /* Different amplitude per channel. */
    for (uint32_t s = 0; s < cfg.frame_samples; s++) {
        double t = (double)s / cfg.sample_rate;
        pcm[s * 3 + 0] = (int32_t)(sin(2 * M_PI * 1000 * t) * 100000);
        pcm[s * 3 + 1] = (int32_t)(sin(2 * M_PI * 1500 * t) * 200000);
        pcm[s * 3 + 2] = (int32_t)(sin(2 * M_PI *  500 * t) *  50000);
    }

    uint8_t *buf = calloc(1, 1 << 16);
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, 1 << 16, &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);

    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(info.nb_programs, 2, "nb_programs");
    CHECK_INT(info.nb_channels_total, 3, "total channels");
    CHECK_INT(info.programs[0].nb_channels, 2, "prog0 channels");
    CHECK_INT(info.programs[1].nb_channels, 1, "prog1 channels");

    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples * total_ch; i++) {
        if (out[i] != pcm[i]) {
            if (mismatches < 5) {
                fprintf(stderr, "  sample[%u]: got %d, expected %d\n",
                        i, out[i], pcm[i]);
            }
            mismatches++;
        }
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    free(pcm); free(buf); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Sync word embedded in garbage; verify find_sync + decode. */
static void test_sync_finding(void) {
    BEGIN_TEST("sync word finding with leading garbage");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 16;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 2;

    uint8_t total_ch = 2;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 16);

    uint8_t buf[8192];
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    /* Build a larger buffer with leading garbage. */
    uint8_t big[16384];
    /* Fill with random-ish garbage that doesn't contain sync. */
    for (size_t i = 0; i < 64; i++) big[i] = (uint8_t)(i * 7 + 1);
    memcpy(big + 64, buf, used);
    size_t big_size = 64 + used;

    int64_t pos = dolby_e_find_sync(big, big_size);
    CHECK_INT(pos, 64, "find_sync returned wrong offset");

    /* Decode from the big buffer; decoder should locate sync internally. */
    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, big, big_size, out,
                                                 &out_samples, &info);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(out_samples, cfg.frame_samples, "decoded sample count");
    CHECK_INT(info.payload_bytes, 64 + used, "payload_bytes includes offset");

    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples * total_ch; i++) {
        if (out[i] != pcm[i]) mismatches++;
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    free(pcm); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Error path: no sync word anywhere. */
static void test_error_no_sync(void) {
    BEGIN_TEST("error: no sync word");

    uint8_t buf[64];
    memset(buf, 0x55, sizeof(buf));

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    int32_t out[16];
    uint32_t out_samples = 0;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, sizeof(buf), out,
                                                 &out_samples, NULL);
    CHECK_INT(err, DOLBY_E_ERR_NO_SYNC, "expected NO_SYNC");
    dolby_e_decoder_destroy(dec);
}

/* Error path: truncated input (sync + partial header). */
static void test_error_truncated(void) {
    BEGIN_TEST("error: truncated input");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;

    uint8_t total_ch = 2;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 20);

    uint8_t buf[8192];
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    /* Truncate to first 8 bytes (sync + a couple header bits). */
    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, 8, out,
                                                 &out_samples, NULL);
    CHECK(err == DOLBY_E_ERR_TRUNCATED || err == DOLBY_E_ERR_BAD_HEADER,
          "expected TRUNCATED or BAD_HEADER");

    /* Truncate mid-audio: header is intact but mantissa data is cut off. */
    size_t mid = used / 2;
    err = dolby_e_decoder_decode(dec, buf, mid, out, &out_samples, NULL);
    CHECK(err == DOLBY_E_ERR_TRUNCATED || err == DOLBY_E_ERR_BAD_DATA,
          "expected TRUNCATED or BAD_DATA for mid-stream cut");

    free(pcm); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Error path: corrupted program-table reserved bits in the header. */
static void test_error_bad_chan_alloc(void) {
    BEGIN_TEST("error: corrupted program-table reserved bits");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;

    uint8_t total_ch = 2;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 20);

    uint8_t buf[8192];
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    /* The program-table entry starts at byte 6 (4-byte sync + 2-byte
     * header) and is 16 bits: chan_alloc[3] | metadata_size[6] |
     * reserved[7]. Setting byte 7 to 0xFF turns the reserved field
     * non-zero, which the decoder must reject. */
    buf[7] = 0xFF;

    /* Worst-case output buffer (8 channels * 1920 samples) so that even
     * if the decoder accepted the corrupted header it would not overflow
     * the test's own buffer. */
    int32_t *out = calloc(1920 * DOLBY_E_MAX_CHANNELS, sizeof(int32_t));

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    uint32_t out_samples = 0;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, NULL);
    CHECK_INT(err, DOLBY_E_ERR_BAD_HEADER, "expected BAD_HEADER");

    free(pcm); free(out);
    dolby_e_decoder_destroy(dec);
}

/* Pinned configuration: decoder rejects frames that don't match. */
static void test_pinned_config_mismatch(void) {
    BEGIN_TEST("pinned config rejects mismatched frame");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_MONO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;

    int32_t pcm[960] = {0};
    uint8_t buf[4096];
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    /* Pin a 1920-sample config; the frame is 960 samples -> mismatch. */
    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    dolby_e_config_t pinned = { .sample_rate = 48000,
                                .frame_samples = 1920,
                                .bit_depth = 20 };
    (void)dolby_e_decoder_configure(dec, &pinned);

    int32_t out[1920];
    uint32_t out_samples = 0;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, NULL);
    CHECK_INT(err, DOLBY_E_ERR_BAD_HEADER, "expected BAD_HEADER for mismatch");

    dolby_e_decoder_destroy(dec);
}

/* Multiple frames concatenated: decode each in turn. */
static void test_multi_frame(void) {
    BEGIN_TEST("multi-frame sequential decode");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 960;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 2;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 3;

    uint8_t total_ch = 2;
    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);

    uint8_t stream[1 << 16];
    size_t stream_used = 0;

    /* Encode 4 frames with different frequencies, concatenate. */
    double freqs[4] = { 440.0, 880.0, 220.0, 1100.0 };
    int32_t pcm[960 * 2];
    for (int f = 0; f < 4; f++) {
        gen_sine_lossless(pcm, total_ch, 960, freqs[f], 48000, 20);
        size_t used = 0;
        int rc = de_encode_frame(&cfg, pcm,
                                 stream + stream_used,
                                 sizeof(stream) - stream_used, &used);
        CHECK_INT(rc, 0, "encode_frame returned non-zero");
        stream_used += used;
    }

    /* Decode each frame sequentially. */
    size_t pos = 0;
    for (int f = 0; f < 4; f++) {
        /* Re-encode this frame to compare. */
        gen_sine_lossless(pcm, total_ch, 960, freqs[f], 48000, 20);

        /* Find next sync. */
        int64_t spos = dolby_e_find_sync(stream + pos, stream_used - pos);
        CHECK_INT(spos, 0, "sync should be at start of remaining stream");

        int32_t out[960 * 2];
        uint32_t out_samples = 0;
        dolby_e_frame_info_t info;
        dolby_e_error_t err = dolby_e_decoder_decode(dec,
                                                     stream + pos,
                                                     stream_used - pos,
                                                     out, &out_samples, &info);
        CHECK_INT(err, DOLBY_E_OK, "decode returned error");
        CHECK_INT(out_samples, 960, "sample count");

        int mismatches = 0;
        for (uint32_t i = 0; i < 960 * 2; i++) {
            if (out[i] != pcm[i]) mismatches++;
        }
        CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

        pos += info.payload_bytes;
    }
    CHECK_INT(pos, stream_used, "consumed all stream bytes");

    dolby_e_decoder_destroy(dec);
}

/* Sanity check on dolby_e_chan_alloc_info public helper. */
static void test_chan_alloc_info_helper(void) {
    BEGIN_TEST("chan_alloc_info helper");

    uint8_t nch = 0;
    uint8_t cmap[DOLBY_E_MAX_CHANNELS];

    int rc = dolby_e_chan_alloc_info(DOLBY_E_CHAN_MONO, &nch, cmap);
    CHECK_INT(rc, 1, "mono valid");
    CHECK_INT(nch, 1, "mono has 1 ch");
    CHECK_INT(cmap[0], DOLBY_E_CH_C, "mono is C");

    rc = dolby_e_chan_alloc_info(DOLBY_E_CHAN_7_1, &nch, cmap);
    CHECK_INT(rc, 1, "7.1 valid");
    CHECK_INT(nch, 8, "7.1 has 8 ch");
    CHECK_INT(cmap[6], DOLBY_E_CH_Lb, "ch6=Lb");
    CHECK_INT(cmap[7], DOLBY_E_CH_Rb, "ch7=Rb");

    rc = dolby_e_chan_alloc_info(8, &nch, cmap);
    CHECK_INT(rc, 0, "code 8 invalid");
    CHECK_INT(nch, 0, "invalid returns 0 channels");
}

/* Sanity check on dolby_e_strerror. */
static void test_strerror(void) {
    BEGIN_TEST("strerror");
    CHECK(strcmp(dolby_e_strerror(DOLBY_E_OK), "ok") == 0, "ok string");
    CHECK(strcmp(dolby_e_strerror(DOLBY_E_ERR_NO_SYNC),
                 "sync word not found") == 0, "no_sync string");
    CHECK(dolby_e_strerror((dolby_e_error_t)-999) != NULL,
          "unknown error returns non-NULL");
}

/* 32-bit sanity: 1920-sample stereo, 1 sub-block, 8-bit mantissa. */
static void test_8bit_mantissa_small_signal(void) {
    BEGIN_TEST("8-bit mantissa, small signal, lossless");

    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 1920;
    cfg.bit_depth        = 16;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 1;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_STEREO;
    cfg.metadata_size[0] = 0;
    cfg.word_length_code = 0;  /* 8-bit */

    uint8_t total_ch = 2;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    gen_sine_lossless(pcm, total_ch, cfg.frame_samples, 1000.0,
                      cfg.sample_rate, 8);

    uint8_t buf[8192];
    size_t used = 0;
    int rc = de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used);
    CHECK_INT(rc, 0, "encode_frame returned non-zero");

    dolby_e_decoder_t *dec = NULL;
    (void)dolby_e_decoder_create(&dec);
    int32_t *out = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    uint32_t out_samples = 0;
    dolby_e_error_t err = dolby_e_decoder_decode(dec, buf, used, out,
                                                 &out_samples, NULL);
    CHECK_INT(err, DOLBY_E_OK, "decode returned error");
    CHECK_INT(out_samples, 1920, "sample count");

    int mismatches = 0;
    for (uint32_t i = 0; i < cfg.frame_samples * total_ch; i++) {
        if (out[i] != pcm[i]) mismatches++;
    }
    CHECK_INT(mismatches, 0, "lossless round-trip mismatch");

    free(pcm); free(out);
    dolby_e_decoder_destroy(dec);
}

/* ================================================================== */
/* Test runner                                                        */
/* ================================================================== */

typedef void (*test_fn)(void);

static const test_fn s_tests[] = {
    test_basic_mono_960,
    test_5_1_1920,
    test_7_1_960,
    test_loud_signal_with_quantization,
    test_multi_program,
    test_sync_finding,
    test_error_no_sync,
    test_error_truncated,
    test_error_bad_chan_alloc,
    test_pinned_config_mismatch,
    test_multi_frame,
    test_chan_alloc_info_helper,
    test_strerror,
    test_8bit_mantissa_small_signal,
};

#define NB_TESTS (sizeof(s_tests) / sizeof(s_tests[0]))

/* ================================================================== */
/* CLI: --decode <infile> <outfile>                                   */
/* ================================================================== */

static int cli_decode(const char *infile, const char *outfile) {
    FILE *f = fopen(infile, "rb");
    if (!f) { perror("open input"); return 1; }
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz <= 0) { fprintf(stderr, "empty input\n"); fclose(f); return 1; }
    uint8_t *buf = malloc((size_t)sz);
    if (!buf) { fclose(f); return 1; }
    if (fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        fprintf(stderr, "short read\n"); free(buf); fclose(f); return 1;
    }
    fclose(f);

    /* Locate the first sync word. */
    int64_t pos = dolby_e_find_sync(buf, (size_t)sz);
    if (pos < 0) {
        fprintf(stderr, "no Dolby E sync word found in %s\n", infile);
        free(buf);
        return 1;
    }

    dolby_e_decoder_t *dec = NULL;
    if (dolby_e_decoder_create(&dec) != DOLBY_E_OK) {
        free(buf); return 1;
    }

    /* Worst-case output: 1920 samples * 8 channels. */
    int32_t out[1920 * DOLBY_E_MAX_CHANNELS];
    uint32_t out_samples = 0;
    dolby_e_frame_info_t info;
    dolby_e_error_t err = dolby_e_decoder_decode(dec,
                                                 buf + pos,
                                                 (size_t)sz - pos,
                                                 out, &out_samples, &info);
    if (err != DOLBY_E_OK) {
        fprintf(stderr, "decode failed: %s\n", dolby_e_strerror(err));
        dolby_e_decoder_destroy(dec);
        free(buf);
        return 1;
    }

    fprintf(stderr,
            "decoded: %u samples, %u channels, %u Hz, %u-bit, %u program(s), "
            "%u bytes consumed\n",
            info.frame_samples, info.nb_channels_total, info.sample_rate,
            info.bit_depth, info.nb_programs, info.payload_bytes);

    FILE *of = fopen(outfile, "wb");
    if (!of) { perror("open output"); dolby_e_decoder_destroy(dec); free(buf); return 1; }
    /* Write interleaved 24-bit PCM (big-endian, 3 bytes per sample). */
    for (uint32_t i = 0; i < out_samples * info.nb_channels_total; i++) {
        int32_t v = out[i] >> 8;   /* reduce from int32 to 24-bit signed */
        uint8_t b[3] = {
            (uint8_t)((v >> 16) & 0xFF),
            (uint8_t)((v >>  8) & 0xFF),
            (uint8_t)( v        & 0xFF),
        };
        fwrite(b, 1, 3, of);
    }
    fclose(of);

    dolby_e_decoder_destroy(dec);
    free(buf);
    fprintf(stderr, "wrote %s\n", outfile);
    return 0;
}

/* ================================================================== */
/* CLI: --gen <outfile.dbe>                                            */
/* Generate a sample 5.1 Dolby E frame (1920 samples, 48 kHz, 20-bit) */
/* containing a 1 kHz tone on each channel, so the --decode mode can  */
/* be exercised end-to-end.                                            */
/* ================================================================== */
static int cli_gen(const char *outfile) {
    de_encoder_config_t cfg = {0};
    cfg.sample_rate      = 48000;
    cfg.frame_samples    = 1920;
    cfg.bit_depth        = 20;
    cfg.nb_programs      = 1;
    cfg.nb_sub_blocks    = 4;
    cfg.chan_alloc[0]    = DOLBY_E_CHAN_5_1;
    cfg.metadata_size[0] = 8;
    cfg.word_length_code = 3;  /* 20-bit */

    uint8_t total_ch = 6;
    int32_t *pcm = calloc((size_t)cfg.frame_samples * total_ch, sizeof(int32_t));
    /* Distinct tone per channel so the decoded output is easy to spot. */
    double freqs[6] = { 440.0, 550.0, 660.0, 110.0, 880.0, 990.0 };
    for (uint32_t s = 0; s < cfg.frame_samples; s++) {
        double t = (double)s / cfg.sample_rate;
        for (uint8_t c = 0; c < total_ch; c++) {
            /* Keep amplitude small enough for lossless 20-bit round-trip. */
            pcm[s * total_ch + c] =
                (int32_t)(sin(2.0 * M_PI * freqs[c] * t) * 200000.0);
        }
    }

    uint8_t buf[1 << 16];
    size_t used = 0;
    if (de_encode_frame(&cfg, pcm, buf, sizeof(buf), &used) != 0) {
        fprintf(stderr, "encode failed\n");
        free(pcm);
        return 1;
    }

    FILE *of = fopen(outfile, "wb");
    if (!of) { perror("open output"); free(pcm); return 1; }
    if (fwrite(buf, 1, used, of) != used) {
        fprintf(stderr, "short write\n");
        fclose(of); free(pcm);
        return 1;
    }
    fclose(of);
    free(pcm);
    fprintf(stderr, "wrote %zu bytes of Dolby E to %s\n", used, outfile);
    return 0;
}

/* ================================================================== */
/* main                                                               */
/* ================================================================== */

int main(int argc, char **argv) {
    if (argc == 3 && strcmp(argv[1], "--gen") == 0) {
        return cli_gen(argv[2]);
    }
    if (argc == 4 && strcmp(argv[1], "--decode") == 0) {
        return cli_decode(argv[2], argv[3]);
    }
    if (argc > 1) {
        fprintf(stderr,
            "usage: %s                          # run test suite\n"
            "       %s --gen out.dbe            # generate a sample frame\n"
            "       %s --decode in.dbe out.raw  # decode one frame to 24-bit PCM\n",
            argv[0], argv[0], argv[0]);
        return 2;
    }

    printf("=== Dolby E decoder test suite ===\n");
    for (size_t i = 0; i < NB_TESTS; i++) {
        s_tests[i]();
    }
    printf("=== %d tests run, %d failed ===\n",
           s_tests_run, s_tests_failed);

    return s_tests_failed == 0 ? 0 : 1;
}
