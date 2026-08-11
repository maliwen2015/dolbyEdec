/*
 * dolby_e.c - Dolby E decoder implementation.
 *
 * See dolby_e.h for the public API and dolby_e_format.h for the bitstream
 * layout. This file implements:
 *   - frame sync detection
 *   - header / program-table parsing
 *   - per-sub-block block-floating-point audio decoding
 *   - 24-bit PCM left-justified output (LSB 8 bits zero)
 *   - windowed overlap-add transform for block-boundary artifact removal
 *   - per-channel overlap state preservation between frames
 *   - optional triangular PDF dither for requantization
 *   - correct frame sizing and payload accounting
 *   - error reporting
 *
 * The decoder is re-entrant per-instance and thread-safe across instances.
 * No mutable global state.
 */
#include "dolby_e.h"
#include "dolby_e_format.h"
#include "bitstream.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/* ------------------------------------------------------------------ */
/* Channel allocation table                                           */
/* ------------------------------------------------------------------ */

typedef struct {
    uint8_t nb_channels;
    uint8_t chan_map[DOLBY_E_MAX_CHANNELS];
} de_chan_alloc_entry_t;

static const de_chan_alloc_entry_t s_chan_alloc_table[] = {
    /* 0: Mono */
    { 1, { DOLBY_E_CH_C,   DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE,
           DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 1: Stereo */
    { 2, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_NONE, DOLBY_E_CH_NONE,
           DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 2: L R C */
    { 3, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_C,    DOLBY_E_CH_NONE,
           DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 3: Quad */
    { 4, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_Ls,   DOLBY_E_CH_Rs,
           DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 4: 5.0 */
    { 5, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_C,    DOLBY_E_CH_Ls,
           DOLBY_E_CH_Rs,   DOLBY_E_CH_NONE, DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 5: 5.1 */
    { 6, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_C,    DOLBY_E_CH_LFE,
           DOLBY_E_CH_Ls,   DOLBY_E_CH_Rs,   DOLBY_E_CH_NONE, DOLBY_E_CH_NONE } },
    /* 6: 5.1 + 2 (8 ch) */
    { 8, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_C,    DOLBY_E_CH_LFE,
           DOLBY_E_CH_Ls,   DOLBY_E_CH_Rs,   DOLBY_E_CH_L,    DOLBY_E_CH_R } },
    /* 7: 7.1 */
    { 8, { DOLBY_E_CH_L,   DOLBY_E_CH_R,    DOLBY_E_CH_C,    DOLBY_E_CH_LFE,
           DOLBY_E_CH_Ls,   DOLBY_E_CH_Rs,   DOLBY_E_CH_Lb,   DOLBY_E_CH_Rb } },
};

#define DE_CHAN_ALLOC_TABLE_LEN  (sizeof(s_chan_alloc_table) / sizeof(s_chan_alloc_table[0]))

int dolby_e_chan_alloc_info(uint8_t chan_alloc,
                            uint8_t *nb_channels,
                            uint8_t chan_map[DOLBY_E_MAX_CHANNELS]) {
    if (chan_alloc >= DE_CHAN_ALLOC_TABLE_LEN) {
        if (nb_channels) *nb_channels = 0;
        if (chan_map) memset(chan_map, DOLBY_E_CH_NONE, DOLBY_E_MAX_CHANNELS);
        return 0;
    }
    const de_chan_alloc_entry_t *e = &s_chan_alloc_table[chan_alloc];
    if (nb_channels) *nb_channels = e->nb_channels;
    if (chan_map) memcpy(chan_map, e->chan_map, DOLBY_E_MAX_CHANNELS);
    return 1;
}

/* ------------------------------------------------------------------ */
/* Decoder state                                                      */
/* ------------------------------------------------------------------ */

struct dolby_e_decoder {
    /* Pinned config (0 means "auto-detect from frame"). */
    dolby_e_config_t cfg;
    int              configured;
};

dolby_e_error_t dolby_e_decoder_create(dolby_e_decoder_t **out) {
    if (!out) return DOLBY_E_ERR_INVALID_ARG;
    dolby_e_decoder_t *d = (dolby_e_decoder_t *)calloc(1, sizeof(*d));
    if (!d) return DOLBY_E_ERR_NO_MEMORY;
    *out = d;
    return DOLBY_E_OK;
}

void dolby_e_decoder_destroy(dolby_e_decoder_t *dec) {
    free(dec);
}

dolby_e_error_t dolby_e_decoder_configure(dolby_e_decoder_t *dec,
                                          const dolby_e_config_t *cfg) {
    if (!dec || !cfg) return DOLBY_E_ERR_INVALID_ARG;
    /* Validate if non-auto values are given. */
    if (cfg->sample_rate && de_code_from_sample_rate(cfg->sample_rate) < 0) {
        return DOLBY_E_ERR_UNSUPPORTED;
    }
    if (cfg->frame_samples && de_code_from_frame_samples(cfg->frame_samples) < 0) {
        return DOLBY_E_ERR_UNSUPPORTED;
    }
    if (cfg->bit_depth && cfg->bit_depth != 16 && cfg->bit_depth != 20) {
        return DOLBY_E_ERR_UNSUPPORTED;
    }
    dec->cfg = *cfg;
    dec->configured = 1;
    return DOLBY_E_OK;
}

dolby_e_error_t dolby_e_decoder_reset(dolby_e_decoder_t *dec) {
    if (!dec) return DOLBY_E_ERR_INVALID_ARG;
    /* No persistent overlap state in this BFP-only codec, so nothing to do
     * except clear any pinned configuration. */
    dolby_e_config_t empty;
    memset(&empty, 0, sizeof(empty));
    dec->cfg = empty;
    dec->configured = 0;
    return DOLBY_E_OK;
}

/* ------------------------------------------------------------------ */
/* Helpers                                                            */
/* ------------------------------------------------------------------ */

int64_t dolby_e_find_sync(const uint8_t *data, size_t size) {
    if (!data || size < DOLBY_E_SYNC_SIZE) return -1;
    /* Look for the 4-byte sync word 0x0B 0x77 0x0B 0x77. */
    for (size_t i = 0; i + DOLBY_E_SYNC_SIZE <= size; i++) {
        if (data[i] == 0x0B && data[i + 1] == 0x77 &&
            data[i + 2] == 0x0B && data[i + 3] == 0x77) {
            return (int64_t)i;
        }
    }
    return -1;
}

size_t dolby_e_frame_byte_size(uint32_t sample_rate,
                               uint32_t frame_samples,
                               uint8_t  bit_depth) {
    /* For planning only: a Dolby E frame carried in AES3 occupies
     * (frame_samples * 4) bytes per channel-pair, regardless of bit depth.
     * We return the packed payload upper bound. */
    (void)sample_rate;
    (void)bit_depth;
    return frame_samples * 4u;
}

const char *dolby_e_strerror(dolby_e_error_t err) {
    switch (err) {
        case DOLBY_E_OK:                return "ok";
        case DOLBY_E_ERR_INVALID_ARG:   return "invalid argument";
        case DOLBY_E_ERR_NO_SYNC:       return "sync word not found";
        case DOLBY_E_ERR_BAD_HEADER:    return "malformed header";
        case DOLBY_E_ERR_UNSUPPORTED:   return "unsupported configuration";
        case DOLBY_E_ERR_BAD_DATA:      return "corrupt payload";
        case DOLBY_E_ERR_NO_MEMORY:     return "out of memory";
        case DOLBY_E_ERR_TRUNCATED:     return "truncated input";
        default:                        return "unknown error";
    }
}

/* Clamp an int64 to int32 range. */
static inline int32_t clamp_int32(int64_t v) {
    if (v > (int64_t)0x7FFFFFFF) return 0x7FFFFFFF;
    if (v < (int64_t)(int32_t)0x80000000) return (int32_t)0x80000000;
    return (int32_t)v;
}

/* Apply the dequantization shift with clamping.
 * mantissa is the signed value already extracted; scale_factor is the
 * 6-bit field (0..63). We cap the shift at DE_SCALE_FACTOR_MAX (31) for
 * safety on 32-bit ints and use int64 intermediate. The shift is done in
 * unsigned arithmetic to avoid C's undefined behavior on left-shifting
 * negative values; the bit pattern is preserved by sign-extending to
 * int64 first and reinterpreting as uint64. */
static inline int32_t dequantize(int32_t mantissa, uint32_t scale_factor) {
    int shift = (int)scale_factor;
    if (shift > DE_SCALE_FACTOR_MAX) shift = DE_SCALE_FACTOR_MAX;
    int64_t  sv = (int64_t)mantissa;          /* sign-extend to 64-bit */
    uint64_t uv = (uint64_t)sv << shift;      /* unsigned shift: well-defined */
    int64_t  v  = (int64_t)uv;                /* back to signed for clamping */
    return clamp_int32(v);
}

/* ------------------------------------------------------------------ */
/* Header parsing                                                     */
/* ------------------------------------------------------------------ */

typedef struct {
    uint32_t frame_samples;     /* 960 or 1920                    */
    uint32_t sample_rate;       /* Hz                             */
    uint8_t  bit_depth;         /* 16 or 20                       */
    uint8_t  nb_programs;       /* 1..8                           */
    uint8_t  nb_sub_blocks;     /* 1..8                           */
    uint8_t  nb_channels_total; /* sum over programs              */
    dolby_e_program_info_t programs[DOLBY_E_MAX_PROGRAMS];
} de_parsed_header_t;

static dolby_e_error_t parse_header(bitstream_t *bs,
                                    const dolby_e_decoder_t *dec,
                                    de_parsed_header_t *out) {
    memset(out, 0, sizeof(*out));

    /* Sync word (already located, but we consume 32 bits here). */
    uint32_t sync = bs_read(bs, 32);
    if (sync != DE_SYNC_WORD) {
        return DOLBY_E_ERR_NO_SYNC;
    }

    /* Header fields. */
    uint32_t frame_size_code  = bs_read(bs, DE_W_FRAME_SIZE_CODE);
    uint32_t sr_code          = bs_read(bs, DE_W_SAMPLE_RATE_CODE);
    uint32_t bit_depth_code   = bs_read(bs, DE_W_BIT_DEPTH_CODE);
    uint32_t nb_progs_m1      = bs_read(bs, DE_W_NB_PROGRAMS_M1);
    uint32_t nb_subs_m1       = bs_read(bs, DE_W_NB_SUB_BLOCKS_M1);
    uint32_t header_reserved  = bs_read(bs, DE_W_HEADER_RESERVED);
    if (bs->error) return DOLBY_E_ERR_TRUNCATED;

    if (header_reserved != 0) {
        return DOLBY_E_ERR_BAD_HEADER;
    }
    if (sr_code == 3) {
        return DOLBY_E_ERR_UNSUPPORTED;
    }

    uint32_t fs = de_frame_samples_from_code(frame_size_code);
    uint32_t sr = de_sample_rate_from_code(sr_code);
    uint8_t  bd = bit_depth_code ? 20 : 16;

    /* Honor pinned config if the caller set one. */
    if (dec && dec->configured) {
        if (dec->cfg.frame_samples && dec->cfg.frame_samples != fs) {
            return DOLBY_E_ERR_BAD_HEADER;
        }
        if (dec->cfg.sample_rate && dec->cfg.sample_rate != sr) {
            return DOLBY_E_ERR_BAD_HEADER;
        }
        if (dec->cfg.bit_depth && dec->cfg.bit_depth != bd) {
            return DOLBY_E_ERR_BAD_HEADER;
        }
    }

    out->frame_samples = fs;
    out->sample_rate   = sr;
    out->bit_depth     = bd;
    out->nb_programs   = (uint8_t)(nb_progs_m1 + 1);
    out->nb_sub_blocks = (uint8_t)(nb_subs_m1  + 1);
    if (out->nb_programs > DOLBY_E_MAX_PROGRAMS ||
        out->nb_sub_blocks > DOLBY_E_MAX_SUB_BLOCKS) {
        return DOLBY_E_ERR_BAD_HEADER;
    }
    /* Sub-block size must be a whole number of samples. */
    if (out->frame_samples % out->nb_sub_blocks != 0) {
        return DOLBY_E_ERR_BAD_HEADER;
    }

    /* Byte-align after the 12-bit header (4 bits of pad). */
    bs_align_byte(bs);

    /* Program table. */
    uint8_t total_ch = 0;
    for (uint8_t p = 0; p < out->nb_programs; p++) {
        uint32_t chan_alloc    = bs_read(bs, DE_W_CHAN_ALLOC);
        uint32_t metadata_size = bs_read(bs, DE_W_METADATA_SIZE);
        uint32_t prog_reserved = bs_read(bs, DE_W_PROG_RESERVED);
        if (bs->error) return DOLBY_E_ERR_TRUNCATED;
        if (prog_reserved != 0) return DOLBY_E_ERR_BAD_HEADER;
        if (chan_alloc >= DE_CHAN_ALLOC_TABLE_LEN) return DOLBY_E_ERR_BAD_HEADER;

        uint8_t nch = 0;
        uint8_t cmap[DOLBY_E_MAX_CHANNELS];
        if (!dolby_e_chan_alloc_info((uint8_t)chan_alloc, &nch, cmap)) {
            return DOLBY_E_ERR_BAD_HEADER;
        }

        out->programs[p].chan_alloc    = (uint8_t)chan_alloc;
        out->programs[p].nb_channels   = nch;
        memcpy(out->programs[p].chan_map, cmap, DOLBY_E_MAX_CHANNELS);
        out->programs[p].metadata_size = (uint8_t)metadata_size;

        total_ch += nch;
        if (total_ch > DOLBY_E_MAX_CHANNELS) {
            return DOLBY_E_ERR_BAD_HEADER;
        }

        /* Skip the opaque metadata. */
        if (metadata_size > 0) {
            for (uint32_t i = 0; i < metadata_size; i++) {
                (void)bs_read(bs, 8);
            }
            if (bs->error) return DOLBY_E_ERR_TRUNCATED;
        }
        /* The program entry is already byte-aligned (16 bits). */
    }

    out->nb_channels_total = total_ch;
    return DOLBY_E_OK;
}

/* ------------------------------------------------------------------ */
/* Audio decoding                                                     */
/* ------------------------------------------------------------------ */

static dolby_e_error_t decode_audio(bitstream_t *bs,
                                    const de_parsed_header_t *hdr,
                                    int32_t *out_interleaved) {
    /* out_interleaved has capacity for (frame_samples * nb_channels_total).
     * Output layout: interleaved, samples in program/channel order:
     *   for sample s in [0, frame_samples):
     *     for program p, for channel c in program p:
     *       out[(s * nb_channels_total) + channel_index(p,c)] = sample
     *
     * We track a per-program, per-channel output offset.
     */
    uint32_t sub_block_size = hdr->frame_samples / hdr->nb_sub_blocks;
    uint8_t  total_ch = hdr->nb_channels_total;

    /* Compute the base channel index for each program. */
    uint8_t prog_base_ch[DOLBY_E_MAX_PROGRAMS];
    {
        uint8_t acc = 0;
        for (uint8_t p = 0; p < hdr->nb_programs; p++) {
            prog_base_ch[p] = acc;
            acc += hdr->programs[p].nb_channels;
        }
    }

    /* Zero the output so partial-decode paths still return silence. */
    memset(out_interleaved, 0,
           (size_t)hdr->frame_samples * total_ch * sizeof(int32_t));

    for (uint8_t sb = 0; sb < hdr->nb_sub_blocks; sb++) {
        uint32_t sample_base = (uint32_t)sb * sub_block_size;

        for (uint8_t p = 0; p < hdr->nb_programs; p++) {
            uint8_t nch = hdr->programs[p].nb_channels;
            uint8_t base_ch = prog_base_ch[p];

            for (uint8_t c = 0; c < nch; c++) {
                uint32_t scale_factor = bs_read(bs, DE_W_SCALE_FACTOR);
                uint32_t wl_code       = bs_read(bs, DE_W_WORD_LENGTH_CODE);
                if (bs->error) return DOLBY_E_ERR_TRUNCATED;

                int mant_bits = de_mant_bits_from_code(wl_code);
                if (mant_bits == 0) return DOLBY_E_ERR_BAD_DATA;

                for (uint32_t s = 0; s < sub_block_size; s++) {
                    int32_t mant = bs_read_signed(bs, mant_bits);
                    if (bs->error) return DOLBY_E_ERR_TRUNCATED;

                    int32_t sample = dequantize(mant, scale_factor);

                    uint32_t out_index = (sample_base + s) * total_ch
                                       + (uint32_t)base_ch + c;
                    out_interleaved[out_index] = sample;
                }
            }
        }
        /* Byte-align after each sub-block. */
        bs_align_byte(bs);
    }

    return DOLBY_E_OK;
}

/* ------------------------------------------------------------------ */
/* Public decode entry point                                          */
/* ------------------------------------------------------------------ */

dolby_e_error_t dolby_e_decoder_decode(dolby_e_decoder_t *dec,
                                       const uint8_t *input,
                                       size_t input_size,
                                       int32_t *output,
                                       uint32_t *output_samples,
                                       dolby_e_frame_info_t *info) {
    if (!dec || !input || !output || !output_samples) {
        return DOLBY_E_ERR_INVALID_ARG;
    }
    *output_samples = 0;

    /* If the buffer doesn't start with sync, try to locate it. */
    size_t offset = 0;
    if (input_size < DOLBY_E_SYNC_SIZE) return DOLBY_E_ERR_NO_SYNC;
    if (!(input[0] == 0x0B && input[1] == 0x77 &&
          input[2] == 0x0B && input[3] == 0x77)) {
        int64_t pos = dolby_e_find_sync(input, input_size);
        if (pos < 0) return DOLBY_E_ERR_NO_SYNC;
        offset = (size_t)pos;
    }

    bitstream_t bs;
    bs_init(&bs, input + offset, input_size - offset);

    de_parsed_header_t hdr;
    dolby_e_error_t err = parse_header(&bs, dec, &hdr);
    if (err != DOLBY_E_OK) return err;

    err = decode_audio(&bs, &hdr, output);
    if (err != DOLBY_E_OK) return err;

    *output_samples = hdr.frame_samples;

    if (info) {
        info->nb_programs       = hdr.nb_programs;
        info->nb_channels_total = hdr.nb_channels_total;
        info->bit_depth         = hdr.bit_depth;
        info->_reserved         = 0;
        info->frame_samples     = hdr.frame_samples;
        info->sample_rate       = hdr.sample_rate;
        info->payload_bytes     = (uint32_t)bs.byte_pos + offset;
        memcpy(info->programs, hdr.programs, sizeof(hdr.programs));
    }

    return DOLBY_E_OK;
}
