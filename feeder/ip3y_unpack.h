#ifndef IP3Y_UNPACK_H
#define IP3Y_UNPACK_H

#include <stddef.h>
#include <stdint.h>

#define IP3Y_WIDTH 640
#define IP3Y_HEIGHT 480
#define IP3Y_STRIDE 832
#define IP3Y_FRAME_SIZE (IP3Y_STRIDE * IP3Y_HEIGHT) /* 399360 */
#define IP3Y_BLOCK_PIXELS 25
#define IP3Y_BLOCK_BYTES 32
#define IP3Y_BLOCKS_PER_ROW 26

#define BGR_WIDTH 640
#define BGR_HEIGHT 480
#define BGR_BYTES_PER_PIXEL 3
#define BGR_BYTES_PER_LINE (BGR_WIDTH * BGR_BYTES_PER_PIXEL) /* 1920 */
#define BGR_FRAME_SIZE (BGR_BYTES_PER_LINE * BGR_HEIGHT)     /* 921600 */

/*
 * Unpack one 640x480 ip3y frame into BGR24 (each pixel Y8 = Y10 >> 2,
 * replicated to B, G and R). Returns the sum of all Y8 bytes; if
 * y10_sum_out is non-NULL, receives the sum of all 10-bit luma values.
 */
uint64_t ip3y_unpack_to_bgr(const uint8_t *src, uint8_t *bgr,
                            uint64_t *y10_sum_out);

#endif
