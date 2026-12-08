/**
 * @file    test_main.c
 * @brief   Modbus RTU 从站协议核心的 PC 单元测试（不依赖硬件）
 *
 * 编译（Windows / MinGW）：
 *   gcc -std=c99 -Wall -Wextra -I..\APP\Core\Inc test_main.c ..\APP\Core\Src\modbus_slave.c -o modbus_test.exe
 * 运行：
 *   modbus_test.exe
 */
#include <stdio.h>
#include <string.h>

#include "modbus_slave.h"

/* ============================ 测试框架 ============================ */

static int g_pass = 0;
static int g_fail = 0;

static void print_hex(const char *tag, const uint8_t *d, int n)
{
    int i;
    printf("  %s (%d):", tag, n);
    for (i = 0; i < n; i++)
    {
        printf(" %02X", d[i]);
    }
    printf("\n");
}

#define CHECK(cond, ...)                                  \
    do                                                    \
    {                                                     \
        if (cond)                                         \
        {                                                 \
            g_pass++;                                     \
        }                                                 \
        else                                              \
        {                                                 \
            g_fail++;                                     \
            printf("  [FAIL] ");                          \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
        }                                                 \
    } while (0)

/* ============================ 被测对象 ============================ */

static mb_reg_t g_regs[] = {
    {0x0000u, 0x0001u, MB_REG_RO}, /* 设备状态 */
    {0x0001u, 0x0103u, MB_REG_RO}, /* 固件版本 v1.3 */
    {0x0002u, 0x5555u, MB_REG_RO}, /* OTA 标志 */
    {0x0010u, 0x0000u, MB_REG_RW}, /* 测试区 */
    {0x0011u, 0x0000u, MB_REG_RW},
    {0x0012u, 0x0000u, MB_REG_RW},
};

static mb_slave_t g_slave;
static uint32_t   g_now_us = 1000000u;

static void slave_fresh(void)
{
    int i;
    mb_init(&g_slave, 1u, g_regs, (uint16_t)(sizeof(g_regs) / sizeof(g_regs[0])));
    /* 恢复默认值 */
    g_regs[0].value = 0x0001u;
    g_regs[1].value = 0x0103u;
    g_regs[2].value = 0x5555u;
    for (i = 3; i < (int)(sizeof(g_regs) / sizeof(g_regs[0])); i++)
    {
        g_regs[i].value = 0x0000u;
    }
    g_now_us += 100000u;
}

static void feed(const uint8_t *d, int n, uint32_t gap_us)
{
    int i;
    for (i = 0; i < n; i++)
    {
        g_now_us += gap_us;
        mb_rx_byte(&g_slave, d[i], g_now_us);
    }
}

static uint16_t poll_after(uint32_t gap_us, uint8_t *out)
{
    g_now_us += gap_us;
    return mb_poll(&g_slave, g_now_us, out, 300u);
}

/* 构造请求：正文 + CRC（低字节先发） */
static int mk(uint8_t *buf, const uint8_t *body, int n)
{
    uint16_t crc;
    memcpy(buf, body, (size_t)n);
    crc = mb_crc16(body, (uint16_t)n);
    buf[n]     = (uint8_t)(crc & 0xFFu);
    buf[n + 1] = (uint8_t)(crc >> 8);
    return n + 2;
}

/* 发一帧、等断帧、比对响应 */
static void expect_frame(const char *name, const uint8_t *req, int req_n,
                         const uint8_t *exp, int exp_n)
{
    uint8_t  out[300];
    uint16_t n;

    slave_fresh();
    feed(req, req_n, 1042u);          /* 9600 8N1：1 字符 ≈ 1042 us */
    n = poll_after(3700u, out);       /* 超过 3.5 字符 */

    printf("[%s]\n", name);
    if (n != (uint16_t)exp_n)
    {
        print_hex("期望", exp, exp_n);
        print_hex("实际", out, n);
    }
    CHECK(n == (uint16_t)exp_n, "%s: 响应长度 %u != %d", name, n, exp_n);
    if (n == (uint16_t)exp_n)
    {
        CHECK(memcmp(out, exp, (size_t)exp_n) == 0, "%s: 响应内容不一致", name);
    }
}

/* ============================ 测试用例 ============================ */

static void test_crc_vectors(void)
{
    /* 已知向量：01 03 00 00 00 01 -> CRC 84 0A（低字节先发） */
    static const uint8_t req[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
    uint16_t crc = mb_crc16(req, (uint16_t)sizeof(req));

    printf("[CRC 已知向量]\n");
    CHECK(crc == 0x0A84u, "CRC = 0x%04X，期望 0x0A84", crc);
}

static void test_read_holding(void)
{
    uint8_t req[16];
    int     n;

    /* 读 1 个：0x0000 = 0x0001 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
        static const uint8_t exp[]  = {0x01, 0x03, 0x02, 0x00, 0x01, 0x79, 0x84};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 读 1 个", req, n, exp, (int)sizeof(exp));
    }
    /* 读 2 个：0x0001、0x0002 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x02};
        static const uint8_t exp[]  = {0x01, 0x03, 0x04, 0x00, 0x01, 0x01, 0x03, 0xEA, 0x62};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 读 2 个", req, n, exp, (int)sizeof(exp));
    }
    /* 数量 0 -> 0x03 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x00};
        static const uint8_t exp[]  = {0x01, 0x83, 0x03, 0x01, 0x31};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 数量 0 -> 异常 03", req, n, exp, (int)sizeof(exp));
    }
    /* 数量 126 -> 0x03 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x7E};
        static const uint8_t exp[]  = {0x01, 0x83, 0x03, 0x01, 0x31};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 数量 126 -> 异常 03", req, n, exp, (int)sizeof(exp));
    }
    /* 起始地址不存在 -> 0x02 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x50, 0x00, 0x01};
        static const uint8_t exp[]  = {0x01, 0x83, 0x02, 0xC0, 0xF1};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 地址越界 -> 异常 02", req, n, exp, (int)sizeof(exp));
    }
    /* 起始 0x0002、数量 2 -> 0x0003 不存在，整段拒绝 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x02, 0x00, 0x02};
        static const uint8_t exp[]  = {0x01, 0x83, 0x02, 0xC0, 0xF1};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x03 跨空地址 -> 异常 02", req, n, exp, (int)sizeof(exp));
    }
}

static void test_write_single(void)
{
    uint8_t req[16];
    uint8_t out[300];
    int     n;
    uint16_t r;

    /* 写 0x0010 = 0x1234，回显 */
    {
        static const uint8_t body[] = {0x01, 0x06, 0x00, 0x10, 0x12, 0x34};
        static const uint8_t exp[]  = {0x01, 0x06, 0x00, 0x10, 0x12, 0x34, 0x85, 0x78};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x06 写单个（回显）", req, n, exp, (int)sizeof(exp));
    }
    /* 写只读寄存器 -> 0x02 */
    {
        static const uint8_t body[] = {0x01, 0x06, 0x00, 0x00, 0x00, 0x09};
        static const uint8_t exp[]  = {0x01, 0x86, 0x02, 0xC3, 0xA1};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x06 写只读 -> 异常 02", req, n, exp, (int)sizeof(exp));
    }
    /* 写不存在的地址 -> 0x02 */
    {
        static const uint8_t body[] = {0x01, 0x06, 0x00, 0x99, 0x00, 0x01};
        static const uint8_t exp[]  = {0x01, 0x86, 0x02, 0xC3, 0xA1};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x06 地址越界 -> 异常 02", req, n, exp, (int)sizeof(exp));
    }
    /* 写入后读回，确认真的写进去了 */
    {
        static const uint8_t wbody[] = {0x01, 0x06, 0x00, 0x10, 0xAB, 0xCD};
        static const uint8_t rbody[] = {0x01, 0x03, 0x00, 0x10, 0x00, 0x01};
        slave_fresh();
        n = mk(req, wbody, (int)sizeof(wbody));
        feed(req, n, 1042u);
        r = poll_after(3700u, out);
        CHECK(r == 8u, "写单个后回显长度 %u", r);
        n = mk(req, rbody, (int)sizeof(rbody));
        feed(req, n, 1042u);
        r = poll_after(3700u, out);
        /* 这里只校验数值，CRC 由前面的用例覆盖 */
        printf("[0x06 写入后读回]\n");
        CHECK(r == 7u, "读回长度 %u", r);
        CHECK(r == 7u && out[3] == 0xAB && out[4] == 0xCD, "读回值不是 0xABCD");
    }
}

static void test_write_multiple(void)
{
    uint8_t req[300];   /* 要容纳 255 字节的越界测试帧 */
    int     n;

    /* 写 2 个：0x0010=0x1234, 0x0011=0xABCD */
    {
        static const uint8_t body[] = {0x01, 0x10, 0x00, 0x10, 0x00, 0x02, 0x04,
                                       0x12, 0x34, 0xAB, 0xCD};
        static const uint8_t exp[]  = {0x01, 0x10, 0x00, 0x10, 0x00, 0x02, 0x40, 0x0D};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x10 写 2 个（回显头）", req, n, exp, (int)sizeof(exp));
    }
    /* 数量 124 -> 异常 03（注：真正的 124 个寄存器帧需 257 字节，
     * 超过 ADU 上限 256，物理上无法合法发送；这里用短帧验证数量检查分支） */
    {
        static const uint8_t body[] = {0x01, 0x10, 0x00, 0x10, 0x00, 0x7C, 0x02, 0x12, 0x34};
        static const uint8_t exp[]  = {0x01, 0x90, 0x03, 0x0C, 0x01};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x10 数量 124 -> 异常 03", req, n, exp, (int)sizeof(exp));
    }
    /* 字节数与数量不匹配 -> 0x03 */
    {
        static const uint8_t body[] = {0x01, 0x10, 0x00, 0x10, 0x00, 0x02, 0x03,
                                       0x12, 0x34, 0xAB};
        static const uint8_t exp[]  = {0x01, 0x90, 0x03, 0x0C, 0x01};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x10 字节数不匹配 -> 异常 03", req, n, exp, (int)sizeof(exp));
    }
    /* 数量 0 -> 0x03 */
    {
        static const uint8_t body[] = {0x01, 0x10, 0x00, 0x10, 0x00, 0x00, 0x00};
        static const uint8_t exp[]  = {0x01, 0x90, 0x03, 0x0C, 0x01};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x10 数量 0 -> 异常 03", req, n, exp, (int)sizeof(exp));
    }
    /* 写只读寄存器 -> 0x02 */
    {
        static const uint8_t body[] = {0x01, 0x10, 0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02};
        static const uint8_t exp[]  = {0x01, 0x90, 0x02, 0xCD, 0xC1};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("0x10 写只读 -> 异常 02", req, n, exp, (int)sizeof(exp));
    }
}

static void test_exceptions_and_filtering(void)
{
    uint8_t  req[16];
    uint8_t  out[300];
    uint16_t r;
    int      n;

    /* 非法功能码 0x04 -> 0x84 0x01 */
    {
        static const uint8_t body[] = {0x01, 0x04, 0x00, 0x00, 0x00, 0x01};
        static const uint8_t exp[]  = {0x01, 0x84, 0x01, 0x82, 0xC0};
        n = mk(req, body, (int)sizeof(body));
        expect_frame("非法功能码 -> 异常 01", req, n, exp, (int)sizeof(exp));
    }

    /* 地址不匹配：完全静默 */
    {
        static const uint8_t body[] = {0x02, 0x03, 0x00, 0x00, 0x00, 0x01};
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);
        r = poll_after(3700u, out);
        printf("[地址不匹配]\n");
        CHECK(r == 0u, "地址 2 不该有响应，实际 %u 字节", r);
    }

    /* 广播写：执行但不响应 */
    {
        static const uint8_t body[] = {0x00, 0x06, 0x00, 0x12, 0xBE, 0xEF};
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);
        r = poll_after(3700u, out);
        printf("[广播 0x06]\n");
        CHECK(r == 0u, "广播不该响应，实际 %u 字节", r);
        CHECK(g_regs[5].value == 0xBEEFu, "广播写未执行，值=0x%04X", g_regs[5].value);
    }

    /* 广播读：不响应 */
    {
        static const uint8_t body[] = {0x00, 0x03, 0x00, 0x00, 0x00, 0x01};
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);
        r = poll_after(3700u, out);
        printf("[广播 0x03]\n");
        CHECK(r == 0u, "广播读不该响应，实际 %u 字节", r);
    }
}

static void test_crc_and_length_errors(void)
{
    uint8_t  buf[300];
    uint8_t  out[300];
    uint16_t r;
    int      n;

    /* CRC 错：静默丢弃，且不影响下一帧 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
        static const uint8_t ok[]   = {0x01, 0x03, 0x02, 0x00, 0x01, 0x79, 0x84};
        slave_fresh();
        n = mk(buf, body, (int)sizeof(body));
        buf[n - 1] ^= 0xFFu;   /* 破坏 CRC */
        feed(buf, n, 1042u);
        r = poll_after(3700u, out);
        printf("[CRC 错]\n");
        CHECK(r == 0u, "CRC 错帧不该响应，实际 %u 字节", r);

        /* 紧接着一帧正确的，必须正常响应（验证没有错位） */
        n = mk(buf, body, (int)sizeof(body));
        feed(buf, n, 1042u);
        r = poll_after(3700u, out);
        CHECK(r == (uint16_t)sizeof(ok) && memcmp(out, ok, sizeof(ok)) == 0,
              "CRC 错之后的有效帧未能正确处理");
    }

    /* 超长帧 257 字节：丢弃，之后有效帧仍正常 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
        static const uint8_t ok[]   = {0x01, 0x03, 0x02, 0x00, 0x01, 0x79, 0x84};
        slave_fresh();
        memset(buf, 0xAA, 257);
        feed(buf, 257, 1042u);
        r = poll_after(3700u, out);
        printf("[超长帧 257 字节]\n");
        CHECK(r == 0u, "超长帧不该响应，实际 %u 字节", r);

        n = mk(buf, body, (int)sizeof(body));
        feed(buf, n, 1042u);
        r = poll_after(3700u, out);
        CHECK(r == (uint16_t)sizeof(ok) && memcmp(out, ok, sizeof(ok)) == 0,
              "超长帧之后的有效帧未能正确处理");
    }

    /* 3 字节短帧（地址+功能+CRC）不响应 */
    {
        uint8_t shortf[3];
        shortf[0] = 0x01u;
        shortf[1] = 0x03u;
        {
            uint16_t c = mb_crc16(shortf, 2u);
            shortf[2] = (uint8_t)(c & 0xFFu); /* 故意只放 1 字节 CRC，帧长 3 */
        }
        slave_fresh();
        feed(shortf, 3, 1042u);
        r = poll_after(3700u, out);
        printf("[3 字节短帧]\n");
        CHECK(r == 0u, "短帧不该响应，实际 %u 字节", r);
    }
}

static void test_frame_timing(void)
{
    uint8_t  req[16];
    uint8_t  out[300];
    uint16_t r;
    int      n;

    static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x01};
    static const uint8_t exp[]  = {0x01, 0x03, 0x02, 0x00, 0x01, 0x79, 0x84};

    /* 帧内间隔 1.5 字符（1562 us）不能拆帧 */
    {
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, 4, 1042u);          /* 前 4 字节 */
        feed(&req[4], n - 4, 1562u);  /* 停 1.5 字符再发 4 字节 */
        r = poll_after(3700u, out);
        printf("[帧内间隔 1.5 字符]\n");
        CHECK(r == (uint16_t)sizeof(exp) && memcmp(out, exp, sizeof(exp)) == 0,
              "1.5 字符间隔被误判为断帧（长度 %u）", r);
    }

    /* 帧间间隔 3.0 字符（3125 us）不足以断帧：两帧粘连 -> CRC 错 -> 静默 */
    {
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);
        feed(req, n, 3125u);          /* 第二帧紧贴（< 3.5 字符） */
        r = poll_after(3700u, out);
        printf("[帧间间隔 3.0 字符]\n");
        CHECK(r == 0u, "3.0 字符间隔应粘连成一帧并因 CRC 错丢弃，实际 %u 字节", r);
    }

    /* 帧间间隔 3.7 字符（3850 us）应正确断帧，两次请求各得一次响应 */
    {
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);
        r = poll_after(3850u, out);
        CHECK(r == (uint16_t)sizeof(exp) && memcmp(out, exp, sizeof(exp)) == 0,
              "第一帧未能断帧（长度 %u）", r);
        feed(req, n, 1042u);
        r = poll_after(3850u, out);
        CHECK(r == (uint16_t)sizeof(exp) && memcmp(out, exp, sizeof(exp)) == 0,
              "第二帧未能断帧（长度 %u）", r);
        printf("[帧间间隔 3.7 字符: 两帧独立]\n");
    }

    /* 未轮询时又来新帧：旧帧应被丢弃，新帧正常处理（防止拼接） */
    {
        slave_fresh();
        n = mk(req, body, (int)sizeof(body));
        feed(req, n, 1042u);          /* 第一帧，不 poll */
        feed(req, 1, 4000u);          /* 超过 3.5 字符后，第二帧第一个字节到达 */
        feed(&req[1], n - 1, 1042u);  /* 其余字节按正常字符间隔 */
        r = poll_after(3700u, out);
        CHECK(r == (uint16_t)sizeof(exp) && memcmp(out, exp, sizeof(exp)) == 0,
              "未轮询场景下第二帧未正确处理（长度 %u）", r);
        printf("[未轮询又来新帧]\n");
    }
}

static void test_max_registers(void)
{
    /* 独立的大寄存器表：130 个寄存器，验证 125 上限与 126 拒绝 */
    static mb_reg_t big[130];
    static mb_slave_t s;
    static uint8_t req[16];
    static uint8_t out[300];
    uint16_t r;
    int      n;
    int      i;

    for (i = 0; i < 130; i++)
    {
        big[i].addr = (uint16_t)i;
        big[i].value = (uint16_t)(0x1000 + i);
        big[i].rw = MB_REG_RO;
    }

    mb_init(&s, 1u, big, 130u);
    g_now_us += 100000u;

    /* 读 125 个：响应长度 = 3 + 250 + 2 = 255 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x7D};
        n = mk(req, body, (int)sizeof(body));
        for (i = 0; i < n; i++) { g_now_us += 1042u; mb_rx_byte(&s, req[i], g_now_us); }
        g_now_us += 3700u;
        r = mb_poll(&s, g_now_us, out, 300u);
        printf("[0x03 读 125 个（上限）]\n");
        CHECK(r == 255u, "长度 %u，期望 255", r);
        CHECK(r >= 5u && out[2] == 250u, "字节数字段错误");
        CHECK(r >= 7u && out[3] == 0x10u && out[4] == 0x00u, "首值错误");
    }

    /* 读 126 个 -> 异常 0x03 */
    {
        static const uint8_t body[] = {0x01, 0x03, 0x00, 0x00, 0x00, 0x7E};
        static const uint8_t exp[]  = {0x01, 0x83, 0x03, 0x01, 0x31};
        n = mk(req, body, (int)sizeof(body));
        for (i = 0; i < n; i++) { g_now_us += 1042u; mb_rx_byte(&s, req[i], g_now_us); }
        g_now_us += 3700u;
        r = mb_poll(&s, g_now_us, out, 300u);
        printf("[0x03 读 126 个]\n");
        CHECK(r == (uint16_t)sizeof(exp) && memcmp(out, exp, sizeof(exp)) == 0,
              "126 个未被拒绝（长度 %u）", r);
    }
}

/* ============================ 入口 ============================ */

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    printf("==== Modbus RTU 从站协议核心 单元测试 ====\n\n");

    test_crc_vectors();
    test_read_holding();
    test_write_single();
    test_write_multiple();
    test_exceptions_and_filtering();
    test_crc_and_length_errors();
    test_frame_timing();
    test_max_registers();

    printf("\n==== 结果: %d 通过, %d 失败 ====\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
