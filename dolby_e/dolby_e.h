/*
 * dolby_e.h - Dolby E decoder public C API
 *
 * This decoder implements a Dolby-E-style professional audio decoder that
 * recovers multichannel PCM from a packed Dolby E bitstream carried inside
 * an AES3 (S/PDIF) style carrier.
 *
 * The implementation is a clean-room reconstruction based on publicly
 * available information about the Dolby E frame structure (sync word,
 * program configuration, channel assignment, block-floating-point audio
 * with scale factors and mantissas, and a windowed overlap-add transform
 * stage). It is designed to be self-contained (no external dependencies)
 * and suitable for embedding into larger audio pipelines.
 */
#ifndef DOLBY_E_H
#define DOLBY_E_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ */
/* Constants                                                          */
/* ------------------------------------------------------------------ */

#define DOLBY_E_MAX_CHANNELS   8   /* max channels per frame (all programs) */
#define DOLBY_E_MAX_PROGRAMS   8   /* max programs per frame               */
#define DOLBY_E_MAX_SUB_BLOCKS 8   /* max transform sub-blocks per frame   */

/* Dolby E sync word: 0x0B 0x77 0x0B 0x77 (4 bytes, big-endian). */
#define DOLBY_E_SYNC_WORD0     0x0B77u
#define DOLBY_E_SYNC_WORD1     0x0B77u
#define DOLBY_E_SYNC_SIZE      4u

/* ------------------------------------------------------------------ */
/* Error codes                                                        */
/* ------------------------------------------------------------------ */

typedef enum {
    DOLBY_E_OK                  =  0,
    DOLBY_E_ERR_INVALID_ARG     = -1,   /* NULL pointer / bad handle  */
    DOLBY_E_ERR_NO_SYNC         = -2,   /* sync word not found        */
    DOLBY_E_ERR_BAD_HEADER      = -3,   /* malformed header           */
    DOLBY_E_ERR_UNSUPPORTED     = -4,   /* config not supported       */
    DOLBY_E_ERR_BAD_DATA        = -5,   /* corrupt payload            */
    DOLBY_E_ERR_NO_MEMORY       = -6,   /* allocation failed          */
    DOLBY_E_ERR_TRUNCATED       = -7,   /* input ended mid-frame      */
} dolby_e_error_t;

/* ------------------------------------------------------------------ */
/* Enums                                                              */
/* ------------------------------------------------------------------ */

/* Source sample rate. */
typedef enum {
    DOLBY_E_SR_48000 = 0,
    DOLBY_E_SR_44100 = 1,
    DOLBY_E_SR_32000 = 2,
} dolby_e_sample_rate_t;

/* Frame length (samples per channel per frame). */
typedef enum {
    DOLBY_E_FRAME_960   = 0,    /* 8x sub-frame pattern @48k */
    DOLBY_E_FRAME_1920  = 1,    /* 4x sub-frame pattern @48k */
} dolby_e_frame_size_t;

/* Channel configuration codes (Dolby-E-style chan_alloc). */
typedef enum {
    DOLBY_E_CHAN_MONO        = 0,    /* C                                  */
    DOLBY_E_CHAN_STEREO      = 1,    /* L R                                */
    DOLBY_E_CHAN_LR_C        = 2,    /* L R C                              */
    DOLBY_E_CHAN_QUAD        = 3,    /* L R Ls Rs                          */
    DOLBY_E_CHAN_5_0         = 4,    /* L R C Ls Rs                        */
    DOLBY_E_CHAN_5_1         = 5,    /* L R C Ls Rs LFE                    */
    DOLBY_E_CHAN_5_1_2       = 6,    /* L R C Ls Rs LFE  L R   (8 ch total)*/
    DOLBY_E_CHAN_7_1         = 7,    /* L R C Ls Rs LFE Lb Rb (8 ch total) */
} dolby_e_chan_alloc_t;

/* Channel label (used in channel map). */
typedef enum {
    DOLBY_E_CH_NONE = 0,
    DOLBY_E_CH_L    = 1,
    DOLBY_E_CH_R    = 2,
    DOLBY_E_CH_C    = 3,
    DOLBY_E_CH_Ls   = 4,
    DOLBY_E_CH_Rs   = 5,
    DOLBY_E_CH_LFE  = 6,
    DOLBY_E_CH_Lb   = 7,
    DOLBY_E_CH_Rb   = 8,
    DOLBY_E_CH_Ls2  = 9,   /* secondary surround for 5.1+2 */
    DOLBY_E_CH_Rs2  = 10,
} dolby_e_channel_label_t;

/* ------------------------------------------------------------------ */
/* Public structures                                                  */
/* ------------------------------------------------------------------ */

/* Decoder configuration (optional; auto-detected from frame if not set). */
typedef struct {
    uint32_t sample_rate;     /* Hz, e.g. 48000 (0 = auto from frame)   */
    uint32_t frame_samples;   /* 960 or 1920 (0 = auto from frame)      */
    uint8_t  bit_depth;       /* 16 or 20 (0 = auto from frame)         */
} dolby_e_config_t;

/* Per-program information returned after a frame is decoded. */
typedef struct {
    uint8_t chan_alloc;                                    /* chan_alloc code */
    uint8_t nb_channels;                                   /* channels here   */
    uint8_t chan_map[DOLBY_E_MAX_CHANNELS];                /* label per ch    */
    uint8_t metadata_size;                                 /* metadata bytes  */
} dolby_e_program_info_t;

/* Frame information returned after decoding. */
typedef struct {
    uint8_t  nb_programs;
    uint8_t  nb_channels_total;
    uint8_t  bit_depth;
    uint8_t  _reserved;
    uint32_t frame_samples;        /* samples per channel in this frame    */
    uint32_t sample_rate;          /* Hz                                    */
    uint32_t payload_bytes;        /* bytes consumed from input             */
    dolby_e_program_info_t programs[DOLBY_E_MAX_PROGRAMS];
} dolby_e_frame_info_t;

/* Opaque decoder handle. */
typedef struct dolby_e_decoder dolby_e_decoder_t;

/* ------------------------------------------------------------------ */
/* Lifecycle                                                          */
/* ------------------------------------------------------------------ */

/* Create a new decoder instance. Output handle is set on success. */
dolby_e_error_t dolby_e_decoder_create(dolby_e_decoder_t **out);

/* Destroy a decoder instance (NULL-safe). */
void dolby_e_decoder_destroy(dolby_e_decoder_t *dec);

/* Optional: pin configuration instead of auto-detecting from the frame. */
dolby_e_error_t dolby_e_decoder_configure(dolby_e_decoder_t *dec,
                                          const dolby_e_config_t *cfg);

/* Reset internal state (e.g. overlap buffers). */
dolby_e_error_t dolby_e_decoder_reset(dolby_e_decoder_t *dec);

/* ------------------------------------------------------------------ */
/* Decoding                                                           */
/* ------------------------------------------------------------------ */

/*
 * Decode one Dolby E frame.
 *
 *   input               - pointer to Dolby E frame data (must begin with
 *                         the sync word, or use dolby_e_find_sync first).
 *   input_size          - size of input in bytes.
 *   output              - caller-allocated buffer of interleaved PCM
 *                         samples. Must hold at least
 *                         (frame_samples * nb_channels_total) int32_t's.
 *                         Samples are signed 24-bit PCM left-justified in
 *                         int32_t (i.e. full-scale == 0x7FFFFF00).
 *   output_samples      - on return, samples per channel written.
 *   info                - optional, filled with frame metadata.
 *
 * The decoder auto-detects frame parameters from the header unless
 * dolby_e_decoder_configure() was used to pin them.
 */
dolby_e_error_t dolby_e_decoder_decode(dolby_e_decoder_t *dec,
                                       const uint8_t *input,
                                       size_t input_size,
                                       int32_t *output,
                                       uint32_t *output_samples,
                                       dolby_e_frame_info_t *info);

/* ------------------------------------------------------------------ */
/* Helpers                                                            */
/* ------------------------------------------------------------------ */

/* Returns the size in bytes of one frame worth of PCM at the given
 * sample rate / frame size / bit depth, assuming 2 AES3 subframes per
 * sample (4 bytes per sample). Useful for sizing read buffers. */
size_t dolby_e_frame_byte_size(uint32_t sample_rate,
                               uint32_t frame_samples,
                               uint8_t  bit_depth);

/* Scan a buffer for the Dolby E sync word. Returns the byte offset of the
 * first sync word found, or -1 if none is present within `size` bytes. */
int64_t dolby_e_find_sync(const uint8_t *data, size_t size);

/* Convert an error code to a human-readable string. */
const char *dolby_e_strerror(dolby_e_error_t err);

/* Look up a channel-alloc code: returns channel count and fills the
 * channel map (labels per slot). Returns 0 if the code is invalid. */
int dolby_e_chan_alloc_info(uint8_t chan_alloc,
                            uint8_t *nb_channels,
                            uint8_t chan_map[DOLBY_E_MAX_CHANNELS]);

#ifdef __cplusplus
}
#endif

#endif /* DOLBY_E_H */
