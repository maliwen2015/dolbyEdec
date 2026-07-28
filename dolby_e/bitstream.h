/*
 * bitstream.h - Big-endian bitstream reader/writer for the Dolby E codec.
 *
 * Self-contained, header-only. Used by both the decoder and the synthetic
 * encoder in the test program.
 */
#ifndef DOLBY_E_BITSTREAM_H
#define DOLBY_E_BITSTREAM_H

#include <stdint.h>
#include <stddef.h>

/* ------------------------------------------------------------------ */
/* Reader                                                              */
/* ------------------------------------------------------------------ */

typedef struct {
    const uint8_t *buffer;
    size_t         size;       /* total bytes available                  */
    size_t         byte_pos;   /* current byte index                     */
    int            bit_pos;    /* current bit-in-byte index (0 = MSB)    */
    int            error;      /* sticky error flag (set on overrun)     */
} bitstream_t;

static inline void bs_init(bitstream_t *bs, const uint8_t *buf, size_t size) {
    bs->buffer   = buf;
    bs->size     = size;
    bs->byte_pos = 0;
    bs->bit_pos  = 0;
    bs->error    = 0;
}

static inline size_t bs_bit_pos(const bitstream_t *bs) {
    return bs->byte_pos * 8 + (size_t)bs->bit_pos;
}

static inline int bs_eof(const bitstream_t *bs) {
    return bs->byte_pos >= bs->size;
}

/* Read up to 32 bits, big-endian (MSB first). */
static inline uint32_t bs_read(bitstream_t *bs, int n) {
    uint32_t result = 0;
    if (n <= 0 || n > 32) {
        bs->error = 1;
        return 0;
    }
    while (n > 0) {
        if (bs->byte_pos >= bs->size) {
            bs->error = 1;
            return result << n;
        }
        int avail = 8 - bs->bit_pos;
        int take  = (n < avail) ? n : avail;
        uint8_t byte = bs->buffer[bs->byte_pos];
        uint32_t val = (uint32_t)(byte >> (avail - take)) & ((1u << take) - 1u);
        result = (result << take) | val;
        bs->bit_pos += take;
        if (bs->bit_pos == 8) {
            bs->bit_pos = 0;
            bs->byte_pos++;
        }
        n -= take;
    }
    return result;
}

/* Read a signed two's-complement value of `n` bits. */
static inline int32_t bs_read_signed(bitstream_t *bs, int n) {
    uint32_t v = bs_read(bs, n);
    if (n <= 0 || n > 32) return 0;
    if (v & (1u << (n - 1))) {
        v |= ~((1u << n) - 1u);
    }
    return (int32_t)v;
}

/* Skip up to the next byte boundary. */
static inline void bs_align_byte(bitstream_t *bs) {
    if (bs->bit_pos != 0) {
        bs->bit_pos = 0;
        bs->byte_pos++;
    }
}

/* Skip `n` bits. */
static inline void bs_skip(bitstream_t *bs, int n) {
    while (n > 0) {
        int avail = 8 - bs->bit_pos;
        int take  = (n < avail) ? n : avail;
        bs->bit_pos += take;
        if (bs->bit_pos == 8) {
            bs->bit_pos = 0;
            bs->byte_pos++;
        }
        n -= take;
    }
}

/* Peek at the next `n` bits without consuming them (n <= 24). */
static inline uint32_t bs_peek(bitstream_t *bs, int n) {
    bitstream_t copy = *bs;
    return bs_read(&copy, n);
}

/* ------------------------------------------------------------------ */
/* Writer                                                              */
/* ------------------------------------------------------------------ */

typedef struct {
    uint8_t *buffer;
    size_t   capacity;
    size_t   byte_pos;
    int      bit_pos;     /* 0 = MSB */
    int      error;
} bitwriter_t;

static inline void bw_init(bitwriter_t *bw, uint8_t *buf, size_t cap) {
    bw->buffer   = buf;
    bw->capacity = cap;
    bw->byte_pos = 0;
    bw->bit_pos  = 0;
    bw->error    = 0;
    if (cap > 0) buf[0] = 0;
}

static inline size_t bw_bit_pos(const bitwriter_t *bw) {
    return bw->byte_pos * 8 + (size_t)bw->bit_pos;
}

static inline void bw_write(bitwriter_t *bw, uint32_t value, int n) {
    if (n <= 0 || n > 32) {
        bw->error = 1;
        return;
    }
    /* Mask to `n` bits. */
    if (n < 32) {
        value &= (1u << n) - 1u;
    }
    while (n > 0) {
        if (bw->byte_pos >= bw->capacity) {
            bw->error = 1;
            return;
        }
        int avail = 8 - bw->bit_pos;
        int take  = (n < avail) ? n : avail;
        uint32_t val = (value >> (n - take)) & ((1u << take) - 1u);
        bw->buffer[bw->byte_pos] |= (uint8_t)(val << (avail - take));
        bw->bit_pos += take;
        if (bw->bit_pos == 8) {
            bw->bit_pos = 0;
            bw->byte_pos++;
            if (bw->byte_pos < bw->capacity) {
                bw->buffer[bw->byte_pos] = 0;
            }
        }
        n -= take;
    }
}

static inline void bw_align_byte(bitwriter_t *bw) {
    if (bw->bit_pos != 0) {
        bw->bit_pos = 0;
        bw->byte_pos++;
        if (bw->byte_pos < bw->capacity) {
            bw->buffer[bw->byte_pos] = 0;
        }
    }
}

/* Number of bytes written so far (rounded up). */
static inline size_t bw_bytes_used(const bitwriter_t *bw) {
    return bw->byte_pos + (bw->bit_pos ? 1 : 0);
}

#endif /* DOLBY_E_BITSTREAM_H */
