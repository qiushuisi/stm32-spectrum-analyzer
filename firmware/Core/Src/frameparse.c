#include "frameparse.h"

extern uint16_t crc16_table(const uint8_t *data, uint16_t len);

bool frame_parse(const uint8_t *raw, frame_t *out)
{
    /* ===== 第 1 步：验帧头 ===== */
    if (raw[0] != 0xAA || raw[1] != 0x55) {
        return false;
    }

    /* ===== 第 2 步：验 CRC ===== */
    /* TODO 2.1: 算前 1028 字节的 CRC（想想为什么不是 1030） */
    uint16_t calc = crc16_table(raw, 4+FRAME_N*2);

    /* TODO 2.2: 从帧尾两字节拼出帧里带的 CRC（小端：低字节在前） */
    uint16_t got = raw[1028] | ((uint16_t)raw[1029] << 8);

    /* TODO 2.3: 比较，不一样就返回失败 */
    if (calc != got) {
        return false;
    }

    /* ===== 第 3 步：都过了才拷给调用者 ===== */
    /* TODO 3.1: 把 raw 指向的 1030 字节，按 frame_t 的布局复制给 out */
    *out = *(const frame_t *)raw;
    return true;
}
