#include "ip3y_unpack.h"

static uint16_t load_u16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/*
 * ip3y layout: 640x480, stride 832, 26 blocks of 32 bytes per row.
 * Each 32-byte little-endian block holds 25 pixels as a 10-bit bitstream:
 * pixel j (0..24) is bits [10*j, 10*j+9] of the block. The final block of
 * each row contains 15 valid pixels (640 - 25*25), with padding bits after
 * the last pixel. This is a direct scalar translation of the documented
 * formula in surface_ir_led.py:unpacked_y10_mean().
 */
uint64_t ip3y_unpack_to_bgr(const uint8_t *src, uint8_t *bgr,
                            uint64_t *y10_sum_out)
{
    uint64_t y10_sum = 0;
    uint64_t y8_sum = 0;
    size_t dst = 0;

    for (int row = 0; row < IP3Y_HEIGHT; row++) {
        const uint8_t *rowp = src + (size_t)row * IP3Y_STRIDE;
        for (int group = 0; group < IP3Y_BLOCKS_PER_ROW; group++) {
            const uint8_t *blk = rowp + (size_t)group * IP3Y_BLOCK_BYTES;
            int first = group * IP3Y_BLOCK_PIXELS;
            int count = IP3Y_WIDTH - first;
            if (count > IP3Y_BLOCK_PIXELS) {
                count = IP3Y_BLOCK_PIXELS;
            }
            for (int j = 0; j < count; j++) {
                int bit = 10 * j;
                uint32_t v = (uint32_t)((load_u16le(blk + (bit >> 3)) >>
                                         (bit & 7)) &
                                        0x3FFu);
                uint8_t y8 = (uint8_t)(v >> 2);
                y10_sum += v;
                y8_sum += y8;
                bgr[dst++] = y8;
                bgr[dst++] = y8;
                bgr[dst++] = y8;
            }
        }
    }

    if (y10_sum_out != NULL) {
        *y10_sum_out = y10_sum;
    }
    return y8_sum;
}
