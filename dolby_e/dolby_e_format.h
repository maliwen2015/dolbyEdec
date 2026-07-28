/*
 * dolby_e_format.h - Internal bitstream layout for the Dolby E decoder.
 *
 * This header documents the bit-level format of one Dolby E frame as
 * implemented by this codec. The layout is a clean-room reconstruction
 * of the publicly described Dolby E structure (sync word + program config
 * + channel assignment + block-floating-point audio with scale factors
 * and mantissas). It is shared by the decoder (dolby_e.c) and the
 * synthetic encoder used by the test program (test_dolby_e.c).
 *
 * All multi-bit fields are big-endian (MSB first).
 *
 * -------------------------------------------------------------------
 * Frame layout:
 *
 *   [Sync word]                  32 bits   0x0B770B77
 *   [Header]                     12 bits   (see below), then byte-align
 *   [Program table]              per program (see below), byte-aligned
 *   [Audio data]                 per sub-block, per channel (see below)
 *
 * Header (12 bits, then byte-align to 16 bits):
 *   frame_size_code    1 bit   0 = 960 samples, 1 = 1920 samples / ch
 *   sample_rate_code   2 bits  0=48000, 1=44100, 2=32000, 3=reserved
 *   bit_depth_code     1 bit   0 = 16-bit source, 1 = 20-bit source
 *   nb_programs_m1     3 bits  (number of programs) - 1, range 0..7
 *   nb_sub_blocks_m1   3 bits  (number of sub-blocks) - 1, range 0..7
 *   reserved           2 bits  must be 0
 *
 * Program table entry (per program, byte-aligned after each entry):
 *   chan_alloc         3 bits  0..7 (see dolby_e_chan_alloc_t)
 *   metadata_size      6 bits  size of opaque metadata in bytes (0..63)
 *   reserved           7 bits  must be 0 (pad to 16 bits)
 *   metadata           metadata_size * 8 bits  (skipped by decoder)
 *
 * Audio data (for each sub-block, in program order then channel order):
 *   For each channel in the program:
 *     scale_factor     6 bits  block-floating-point exponent (0..63)
 *     word_length_code 2 bits  mantissa width: 0=8, 1=12, 2=16, 3=20 bits
 *     For each of (frame_samples / nb_sub_blocks) samples:
 *       mantissa       word_length bits, signed two's-complement
 *   byte-align after each sub-block.
 *
 * Dequantization (per sample):
 *   The mantissa is a signed value with `word_length` bits. The scale_factor
 *   is the literal left-shift applied to the mantissa to recover the sample
 *   as a left-justified 24-bit PCM value in an int32_t (i.e. 24-bit PCM in
 *   the upper 24 bits, with the low 8 bits zero). The encoder must pick
 *   scale_factor such that mantissa << scale_factor does not overflow the
 *   24-bit PCM range; the decoder clamps to int32_t range for safety.
 *
 *       output_int32 = clamp( mantissa << scale_factor )
 *
 *   Typical full-scale scale_factor values per mantissa width (chosen so
 *   that the largest possible mantissa just reaches 24-bit full scale):
 *       8-bit  mantissa -> scale_factor = 16
 *       12-bit mantissa -> scale_factor = 12
 *       16-bit mantissa -> scale_factor = 8
 *       20-bit mantissa -> scale_factor = 4
 *
 *   Larger scale_factor values are valid (used when the block is quiet and
 *   the encoder wants to preserve more mantissa precision). Smaller values
 *   than the "full-scale" reference would clip on full-scale blocks, so the
 *   encoder avoids them.
 * -------------------------------------------------------------------
 */
#ifndef DOLBY_E_FORMAT_H
#define DOLBY_E_FORMAT_H

#include <stdint.h>

/* Sync word as a single 32-bit big-endian value. */
#define DE_SYNC_WORD            0x0B770B77u

/* Header field widths (bits). */
#define DE_W_FRAME_SIZE_CODE    1
#define DE_W_SAMPLE_RATE_CODE   2
#define DE_W_BIT_DEPTH_CODE     1
#define DE_W_NB_PROGRAMS_M1     3
#define DE_W_NB_SUB_BLOCKS_M1   3
#define DE_W_HEADER_RESERVED    2
/* Header = 1+2+1+3+3+2 = 12 bits, then 4 bits pad to byte boundary. */

/* Program-table entry field widths (bits). */
#define DE_W_CHAN_ALLOC         3
#define DE_W_METADATA_SIZE      6
#define DE_W_PROG_RESERVED      7
/* Entry = 3+6+7 = 16 bits (already byte-aligned). */

/* Per-channel audio field widths (bits). */
#define DE_W_SCALE_FACTOR       6
#define DE_W_WORD_LENGTH_CODE   2

/* Mantissa widths indexed by word_length_code. */
#define DE_MANT_BITS_8          8
#define DE_MANT_BITS_12         12
#define DE_MANT_BITS_16         16
#define DE_MANT_BITS_20         20

/* Maximum scale_factor value (6-bit field). The decoder clamps the
 * effective shift to <= 31 to avoid undefined behavior on int32. */
#define DE_SCALE_FACTOR_MAX     31

/* Sample rate lookup. */
static inline uint32_t de_sample_rate_from_code(uint32_t code) {
    switch (code) {
        case 0: return 48000;
        case 1: return 44100;
        case 2: return 32000;
        default: return 0;  /* reserved */
    }
}

static inline int de_code_from_sample_rate(uint32_t sr) {
    switch (sr) {
        case 48000: return 0;
        case 44100: return 1;
        case 32000: return 2;
        default:   return -1;
    }
}

/* Frame size lookup. */
static inline uint32_t de_frame_samples_from_code(uint32_t code) {
    return code ? 1920u : 960u;
}

static inline int de_code_from_frame_samples(uint32_t n) {
    if (n == 960)  return 0;
    if (n == 1920) return 1;
    return -1;
}

/* Map word_length_code -> mantissa bit width. Returns 0 if invalid. */
static inline int de_mant_bits_from_code(uint32_t code) {
    switch (code) {
        case 0: return DE_MANT_BITS_8;
        case 1: return DE_MANT_BITS_12;
        case 2: return DE_MANT_BITS_16;
        case 3: return DE_MANT_BITS_20;
        default: return 0;
    }
}

/* Choose the smallest word_length_code that can represent a mantissa
 * needing at most `bits` bits (signed). Used by the test encoder. */
static inline int de_mant_code_from_bits(int bits) {
    if (bits <= 8)  return 0;
    if (bits <= 12) return 1;
    if (bits <= 16) return 2;
    return 3;
}

#endif /* DOLBY_E_FORMAT_H */
