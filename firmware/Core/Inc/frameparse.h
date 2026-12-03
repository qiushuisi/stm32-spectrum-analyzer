#ifndef __FRAMEPARSE_H
#define __FRAMEPARSE_H

#include <stdint.h>
#include <stdbool.h>

#define FRAME_N     512
#define FRAME_LEN   (2 + 2 + FRAME_N * 2 + 2)   /* 1030 */

typedef struct {
    uint8_t  head0;              /* 0xAA */
    uint8_t  head1;              /* 0x55 */
    uint16_t seq;                /* 小端 */
    uint16_t samples[FRAME_N];   /* 小端 */
    uint16_t crc;                /* 小端，前 1028 字节的 CRC */
} __attribute__((packed)) frame_t;

bool frame_parse(const uint8_t *raw, frame_t *out);

#endif
