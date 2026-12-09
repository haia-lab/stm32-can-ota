/**
 * @file    modbus_slave.c
 * @brief   Modbus RTU 从站协议核心实现（纯 C，可在 PC 上用 gcc 单元测试）
 *
 * 不包含任何 HAL / FreeRTOS 头文件，时间由调用方注入。
 */
#include "modbus_slave.h"

#include <string.h>

/* ============================ 内部工具 ============================ */

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

/** 在 buf[len] 后面追加 CRC16（低字节先发），返回新长度 */
static uint16_t append_crc(uint8_t *buf, uint16_t len)
{
    uint16_t crc = mb_crc16(buf, len);
    buf[len++] = (uint8_t)(crc & 0xFFu);
    buf[len++] = (uint8_t)(crc >> 8);
    return len;
}

/** 组异常响应，返回长度 */
static uint16_t build_exception(uint8_t addr, uint8_t func, uint8_t code,
                                uint8_t *out, uint16_t out_size)
{
    if (out_size < 5u)
    {
        return 0u;
    }
    out[0] = addr;
    out[1] = (uint8_t)(func | 0x80u);
    out[2] = code;
    return append_crc(out, 3u);
}

/* ============================ 对外 API ============================ */

void mb_init(mb_slave_t *s, uint8_t slave_addr, mb_reg_t *regs, uint16_t reg_count)
{
    if (s == 0)
    {
        return;
    }
    s->slave_addr = slave_addr;
    s->regs = regs;
    s->reg_count = reg_count;
    mb_reset(s);
}

void mb_reset(mb_slave_t *s)
{
    if (s == 0)
    {
        return;
    }
    s->rx_len = 0u;
    s->rx_overflow = 0u;
    s->frame_pending = 0u;
    s->last_byte_us = 0u;
    s->stats.rx_bytes = 0u;
    s->stats.frames = 0u;
    s->stats.crc_err = 0u;
    s->stats.short_err = 0u;
}

uint16_t mb_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t  b;

    for (i = 0u; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (b = 0u; b < 8u; b++)
        {
            if ((crc & 1u) != 0u)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            }
            else
            {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

int16_t mb_find_reg(const mb_slave_t *s, uint16_t addr)
{
    uint16_t i;
    if ((s == 0) || (s->regs == 0))
    {
        return -1;
    }
    for (i = 0u; i < s->reg_count; i++)
    {
        if (s->regs[i].addr == addr)
        {
            return (int16_t)i;
        }
    }
    return -1;
}

void mb_rx_byte(mb_slave_t *s, uint8_t byte, uint32_t now_us)
{
    if (s == 0)
    {
        return;
    }

    /* 上一帧还没被取走、但间隔已超过 3.5 字符：说明任务没来得及处理，
     * 丢弃旧帧，用新字节重新开始，避免把两帧拼在一起。 */
    if ((s->frame_pending != 0u) &&
        ((uint32_t)(now_us - s->last_byte_us) >= (uint32_t)MB_T35_US))
    {
        s->rx_len = 0u;
        s->rx_overflow = 0u;
    }

    s->last_byte_us = now_us;
    s->frame_pending = 1u;
    s->stats.rx_bytes++;

    if (s->rx_overflow != 0u)
    {
        return; /* 已经超长，丢弃后续字节直到断帧 */
    }

    if (s->rx_len < MB_MAX_ADU)
    {
        s->rx_buf[s->rx_len++] = byte;
    }
    else
    {
        s->rx_overflow = 1u; /* 超过 256 字节，整帧作废 */
    }
}

/* ---------------- 各功能码处理 ---------------- */

static uint16_t handle_read_holding(const mb_slave_t *s, const uint8_t *rx,
                                    uint8_t *out, uint16_t out_size)
{
    uint16_t start = get_u16(&rx[2]);
    uint16_t qty   = get_u16(&rx[4]);
    uint16_t i;
    uint16_t pos;

    if ((qty == 0u) || (qty > MB_MAX_READ_REGS))
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_VALUE, out, out_size);
    }

    if (out_size < (uint16_t)(5u + qty * 2u))
    {
        return 0u;
    }

    /* 先校验整段地址都存在且连续，避免发到一半才发现越界 */
    for (i = 0u; i < qty; i++)
    {
        if (mb_find_reg(s, (uint16_t)(start + i)) < 0)
        {
            return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_ADDRESS, out, out_size);
        }
    }

    out[0] = rx[0];
    out[1] = MB_FUNC_READ_HOLDING;
    out[2] = (uint8_t)(qty * 2u);
    pos = 3u;
    for (i = 0u; i < qty; i++)
    {
        int16_t idx = mb_find_reg(s, (uint16_t)(start + i));
        put_u16(&out[pos], s->regs[idx].value);
        pos = (uint16_t)(pos + 2u);
    }
    return append_crc(out, pos);
}

static uint16_t handle_write_single(const mb_slave_t *s, const uint8_t *rx,
                                    uint8_t *out, uint16_t out_size)
{
    uint16_t addr = get_u16(&rx[2]);
    uint16_t val  = get_u16(&rx[4]);
    int16_t  idx  = mb_find_reg(s, addr);

    if (idx < 0)
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_ADDRESS, out, out_size);
    }
    if (s->regs[idx].rw != MB_REG_RW)
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_ADDRESS, out, out_size);
    }

    s->regs[idx].value = val;

    /* 0x06 的正常响应 = 原样回显请求（8 字节） */
    if (out_size < 8u)
    {
        return 0u;
    }
    memcpy(out, rx, 8u);
    return 8u;
}

static uint16_t handle_write_multiple(mb_slave_t *s, const uint8_t *rx, uint16_t rx_len,
                                      uint8_t *out, uint16_t out_size)
{
    uint16_t start = get_u16(&rx[2]);
    uint16_t qty   = get_u16(&rx[4]);
    uint8_t  bytes = rx[6];
    uint16_t i;

    if ((qty == 0u) || (qty > MB_MAX_WRITE_REGS))
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_VALUE, out, out_size);
    }
    if (bytes != (uint8_t)(qty * 2u))
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_VALUE, out, out_size);
    }
    /* 帧长必须正好 = 地址1 + 功能1 + 起始2 + 数量2 + 字节数1 + 数据 + CRC2 */
    if (rx_len != (uint16_t)(9u + bytes))
    {
        return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_VALUE, out, out_size);
    }

    for (i = 0u; i < qty; i++)
    {
        int16_t idx = mb_find_reg(s, (uint16_t)(start + i));
        if ((idx < 0) || (s->regs[idx].rw != MB_REG_RW))
        {
            return build_exception(rx[0], rx[1], MB_EX_ILLEGAL_ADDRESS, out, out_size);
        }
    }

    for (i = 0u; i < qty; i++)
    {
        int16_t idx = mb_find_reg(s, (uint16_t)(start + i));
        s->regs[idx].value = get_u16(&rx[7u + i * 2u]);
    }

    if (out_size < 8u)
    {
        return 0u;
    }
    out[0] = rx[0];
    out[1] = MB_FUNC_WRITE_MULTIPLE;
    put_u16(&out[2], start);
    put_u16(&out[4], qty);
    return append_crc(out, 6u);
}

/**
 * 解析一帧并生成响应。
 * 返回 0 表示不响应（广播、地址不匹配、CRC 错、帧太短等）。
 */
static uint16_t mb_process(mb_slave_t *s, uint8_t *out, uint16_t out_size)
{
    uint8_t  addr;
    uint8_t  func;
    uint16_t crc_calc;
    uint16_t crc_recv;
    uint16_t resp = 0u;
    uint8_t  broadcast;

    if (s->rx_overflow != 0u)
    {
        return 0u; /* 超长帧直接丢弃 */
    }
    if (s->rx_len < 4u)
    {
        s->stats.short_err++;
        return 0u; /* 最短帧：地址 + 功能 + CRC16 */
    }

    /* 先校验 CRC，错帧静默丢弃（不能回异常，否则干扰会引发雪崩） */
    crc_calc = mb_crc16(s->rx_buf, (uint16_t)(s->rx_len - 2u));
    crc_recv = (uint16_t)((uint16_t)s->rx_buf[s->rx_len - 2u] |
                          ((uint16_t)s->rx_buf[s->rx_len - 1u] << 8));
    if (crc_calc != crc_recv)
    {
        s->stats.crc_err++;
        return 0u;
    }

    addr = s->rx_buf[0];
    func = s->rx_buf[1];

    /* 地址过滤：0 为广播，其余必须与本机地址一致 */
    if (addr == 0u)
    {
        broadcast = 1u;
    }
    else if (addr != s->slave_addr)
    {
        return 0u;
    }
    else
    {
        broadcast = 0u;
    }

    switch (func)
    {
        case MB_FUNC_READ_HOLDING:
            /* 广播读没有意义，规范也不允许，直接不响应 */
            if (broadcast != 0u)
            {
                return 0u;
            }
            resp = handle_read_holding(s, s->rx_buf, out, out_size);
            break;

        case MB_FUNC_WRITE_SINGLE:
            resp = handle_write_single(s, s->rx_buf, out, out_size);
            break;

        case MB_FUNC_WRITE_MULTIPLE:
            resp = handle_write_multiple(s, s->rx_buf, s->rx_len, out, out_size);
            break;

        default:
            if (broadcast != 0u)
            {
                return 0u;
            }
            resp = build_exception(addr, func, MB_EX_ILLEGAL_FUNCTION, out, out_size);
            break;
    }

    /* 广播：执行但不响应 */
    if (broadcast != 0u)
    {
        return 0u;
    }

    return resp;
}

uint16_t mb_poll(mb_slave_t *s, uint32_t now_us, uint8_t *out, uint16_t out_size)
{
    uint16_t resp;

    if ((s == 0) || (out == 0))
    {
        return 0u;
    }
    if (s->frame_pending == 0u)
    {
        return 0u;
    }
    /* 还没到 3.5 字符，说明可能还有后续字节 */
    if ((uint32_t)(now_us - s->last_byte_us) < (uint32_t)MB_T35_US)
    {
        return 0u;
    }

    s->frame_pending = 0u;
    resp = mb_process(s, out, out_size);
    if (resp != 0u)
    {
        s->stats.frames++;
    }
    s->rx_len = 0u;
    s->rx_overflow = 0u;
    return resp;
}
