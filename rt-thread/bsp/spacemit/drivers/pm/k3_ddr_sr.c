/**
 *  ***************************************************************************
 *  Copyright (c) 2021-2026 SpacemiT. All rights reserved.
 *
 *  \file       lpddr5_io_retention.c
 *  \brief      K3 LPDDR5 IO retention enter / exit
 *  \author     zhouxl
 *  \version    1.00
 *  \date       2026-11-13
 *  ***************************************************************************
 *
 *  基线料号：MT62F4G32D8DV（LPDDR5-6400, x8, 2 rank, 16 Gbit die, 单控制器 16 GB,
 *  1 个 PState）. 寄存器值全部按该料号写死；其他料号的差异见
 *  lpddr5_io_retention_entry_exit_registers.md 第七章.
 *
 *  地址约定：
 *    DDRC —— 偏移量. ddrc_reg 指向控制器基址（0xCB000000 / 0xCC000000）,
 *            下标是 偏移 / 4.
 *    PHY  —— 16 位 CSR 字号. byte 地址 = ddrc_base + 0x800000 + (字号 << 2),
 *            即 phy_reg[字号]（uint32_t*）, 只读写低 16 位.
 *
 *  进入：先做 PHY 快照, 再走 33 笔 DDRC 写（停流量 → 停自动更新 → 停 ZQ →
 *        进自刷新 → DFI 握手）. DFI 握手之外进入流程不写 PHY.
 *        快照放在这里补做, 是因为本实现不依赖训练末尾的保存钩子；快照必须
 *        在 DFI 握手把 PHY 切入 retention *之前* 完成, 那时 PHY 还在 mission
 *        mode, 内部时钟在跑, APB 读才能返回有效值.
 *  退出：193 笔 DDRC 写（3 笔停 DRAM 初始化 + 153 笔静态重编 + 37 笔控制序列）
 *        + PHY 前导 7 笔 + 重放 5675 笔快照 + 收尾 1 笔.
 */

#include <rthw.h>
#include <rtthread.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <register_defination.h>

#include "k3_ddr_sr.h"

#define DDR_CTRL_REG_BASE   DDRC0_REG_BASE
#define DDR_CTRL1_REG_BASE  DDRC1_REG_BASE

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif

#define pr_err(...)  rt_kprintf(__VA_ARGS__)
#define pr_info(...) rt_kprintf(__VA_ARGS__)
#define udelay(us)   rt_hw_us_delay(us)

/* PHY 相对 DDRC 基址的偏移 */
#define LPDDR5_PHY_BASE_OFFSET (0x00800000U)

/* 需要保存 / 重放的 PHY CSR 笔数 */
#define LPDDR5_RET_CSR_COUNT (5675)

static uint16_t phy_csr_saved[2][LPDDR5_RET_CSR_COUNT];

static uint16_t zqcal_pu_saved[2];
static uint16_t zqcal_pd_saved[2];

/*
 * 关端口之后等它们排空.
 *
 * PSTAT 只有一个, 在端口 0 的寄存器组: REGB_ARB_PORT_OFFSET(0) = 0x20000,
 * PSTAT = +0x114 => 绝对偏移 0x20114. 低 5 位 bit[4:0] 是各端口 busy, 所以
 * 判据是 "(word & 0x1f) == 0", 不是整个字为 0 —— 按整字写会让开机都起不来.
 * 仓库里 lpddr_suspend_resume.c 早有正确写法, 这里照它.
 */
#define LPDDR5_PSTAT_OFFSET (0x00020114U)
#define LPDDR5_PSTAT_BUSY_MASK (0x0000001FU)
#define LPDDR5_PORT_IDLE_MAX (0x1000000U)

static void ddrc_poll_ports_idle(volatile uint32_t* ddrc_reg)
{
    uint32_t count = LPDDR5_PORT_IDLE_MAX;

    while ((ddrc_reg[LPDDR5_PSTAT_OFFSET / 4] & LPDDR5_PSTAT_BUSY_MASK) != 0) {
        if (0 == --count) {
            pr_err("lp3: timeout waiting ports idle, PSTAT=0x%08x\n",
                ddrc_reg[LPDDR5_PSTAT_OFFSET / 4]);
            return;
        }
    }
}
/* 每个控制器一份"快照可用"标记: 快照在训练结束时采集, 不是 suspend 时 */
static uint8_t phy_csr_valid[2];

/* 静态地址配置快照 (SAR/ADDRMAP) */
#define LPDDR5_STATIC_CFG_COUNT (19)

/* DFIMISC 进入前的真值 */
static uint32_t dfimisc_saved[2];

/* 进入前的 PWRCTL, 用于退出时按训练态决定 selfref_en 的期望值 */
static uint32_t pwrctl_saved[2];

/*
 * BP_PWROK = GPIO 0xd4019048 bit19.  默认不驱动.
 *
 * 实测: 驱动该位后, suspend 打印成功并给出提示符, 但随后 shell 对
 * ddr size / echo / 对 SRAM 地址的 md 三条命令 3/3 无响应 —— 核心本身
 * 停了. 所以此前所有"resume 挂死"都是这一个原因, 不是 resume 函数.
 * standalone 线完全不实现 BP_PWROK, 而那条线 70 轮全过.
 */

static uint16_t zqcal_pu_saved[2];
static uint16_t zqcal_pd_saved[2];

/* Group type enumeration */
typedef enum {
    DDRPHY_GROUP_SCATTERED = 0, /* Explicit offset list */
    DDRPHY_GROUP_SEQUENTIAL = 1 /* Contiguous offsets: start, start+1, ..., start+count-1 */
} ddrphy_group_type_t;

/* Unified register group descriptor */
typedef struct {
    uint32_t base_addr; /* Base address */
    uint16_t count; /* Number of registers */
    uint8_t type; /* SCATTERED or SEQUENTIAL */
    union {
        const uint16_t* offsets; /* SCATTERED: pointer to offset array */
        uint32_t start_offset; /* SEQUENTIAL: first offset (step=1) */
    };
} ddrphy_reg_group_t;

/*
 * Offset arrays for each group of consecutive same-base addresses
 * Groups are in order of appearance in source file
 * Runs cheaper as start+count use ddrphy_seq_group_t
 */

/* Group 0: base 0x20000 - 1 registers */
/* Group 0 seg 0: sequential 1 offsets from 0xA5 (step=1) - encoded as start+count */

/* Group 1: base 0xD0000 - 1 registers */
/* Group 1 seg 0: sequential 1 offsets from 0x36 (step=1) - encoded as start+count */

/* Group 2: base 0x20000 - 7 registers */
static const uint16_t ddrphy_offsets_group_2[] = {
    0xBD, /* 32'h200bd */
    0x300, /* 32'h20300 */
    0x303, /* 32'h20303 */
    0x302, /* 32'h20302 */
    0x328, /* 32'h20328 */
    0x301, /* 32'h20301 */
    0x30B /* 32'h2030b */
};

/* Group 3: base 0x30000 - 3 registers */
static const uint16_t ddrphy_offsets_group_3[] = {
    0xAE, /* 32'h300ae */
    0xAD, /* 32'h300ad */
    0xAC /* 32'h300ac */
};

/* Group 4: base 0x31000 - 3 registers (reuses ddrphy_offsets_group_3) */

/* Group 5: base 0xC0000 - 1 registers */
/* Group 5 seg 0: sequential 1 offsets from 0x86 (step=1) - encoded as start+count */

/* Group 6: base 0x20000 - 1 registers */
/* Group 6 seg 0: sequential 1 offsets from 0x11B (step=1) - encoded as start+count */

/* Group 7: base 0x10000 - 1 registers */
/* Group 7 seg 0: sequential 1 offsets from 0xA3 (step=1) - encoded as start+count */

/* Group 8: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_7) */

/* Group 9: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_7) */

/* Group 10: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_7) */

/* Group 11: base 0xC0000 - 12 registers */
static const uint16_t ddrphy_offsets_group_11[] = {
    0xF1, /* 32'hc00f1 */
    0xF2, /* 32'hc00f2 */
    0xF3, /* 32'hc00f3 */
    0xF4, /* 32'hc00f4 */
    0xF5, /* 32'hc00f5 */
    0xF6, /* 32'hc00f6 */
    0xF7, /* 32'hc00f7 */
    0xF9, /* 32'hc00f9 */
    0xFA, /* 32'hc00fa */
    0xFB, /* 32'hc00fb */
    0xFD, /* 32'hc00fd */
    0xFF /* 32'hc00ff */
};

/* Group 12: base 0x90000 - 1 registers */
/* Group 12 seg 0: sequential 1 offsets from 0x8FF (step=1) - encoded as start+count */

/* Group 13: base 0x10000 - 1 registers */
/* Group 13 seg 0: sequential 1 offsets from 0x93 (step=1) - encoded as start+count */

/* Group 14: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_13) */

/* Group 15: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_13) */

/* Group 16: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_13) */

/* Group 17: base 0x20000 - 1 registers */
/* Group 17 seg 0: sequential 1 offsets from 0x51 (step=1) - encoded as start+count */

/* Group 18: base 0x90000 - 1 registers */
/* Group 18 seg 0: sequential 1 offsets from 0x802 (step=1) - encoded as start+count */

/* Group 19: base 0x20000 - 2 registers */
static const uint16_t ddrphy_offsets_group_19[] = {
    0x2, /* 32'h20002 */
    0x0 /* 32'h20000 */
};

/* Group 20: base 0x90000 - 2 registers */
static const uint16_t ddrphy_offsets_group_20[] = {
    0x801, /* 32'h90801 */
    0x809 /* 32'h90809 */
};

/* Group 21: base 0x10000 - 8 registers */
static const uint16_t ddrphy_offsets_group_21[] = {
    0x5E, /* 32'h1005e */
    0x60, /* 32'h10060 */
    0x62, /* 32'h10062 */
    0x64, /* 32'h10064 */
    0x5F, /* 32'h1005f */
    0x61, /* 32'h10061 */
    0x63, /* 32'h10063 */
    0x65 /* 32'h10065 */
};

/* Group 22: base 0x11000 - 8 registers (reuses ddrphy_offsets_group_21) */

/* Group 23: base 0x12000 - 8 registers (reuses ddrphy_offsets_group_21) */

/* Group 24: base 0x13000 - 8 registers (reuses ddrphy_offsets_group_21) */

/* Group 25: base 0x10000 - 2 registers */
static const uint16_t ddrphy_offsets_group_25[] = {
    0x5, /* 32'h10005 */
    0xB /* 32'h1000b */
};

/* Group 26: base 0x11000 - 2 registers (reuses ddrphy_offsets_group_25) */

/* Group 27: base 0x12000 - 2 registers (reuses ddrphy_offsets_group_25) */

/* Group 28: base 0x13000 - 2 registers (reuses ddrphy_offsets_group_25) */

/* Group 29: base 0x20000 - 2 registers */
static const uint16_t ddrphy_offsets_group_29[] = {
    0x7, /* 32'h20007 */
    0x13 /* 32'h20013 */
};

/* Group 30: base 0x30000 - 3 registers */
/* Group 30 seg 0: sequential 3 offsets from 0x38 (step=1) - encoded as start+count */

/* Group 31: base 0x31000 - 3 registers (reuses ddrphy_offsets_group_30) */

/* Group 32: base 0x10000 - 2 registers */
static const uint16_t ddrphy_offsets_group_32[] = {
    0x38, /* 32'h10038 */
    0x3A /* 32'h1003a */
};

/* Group 33: base 0x11000 - 2 registers (reuses ddrphy_offsets_group_32) */

/* Group 34: base 0x12000 - 2 registers (reuses ddrphy_offsets_group_32) */

/* Group 35: base 0x13000 - 2 registers (reuses ddrphy_offsets_group_32) */

/* Group 36: base 0x10000 - 1 registers */
/* Group 36 seg 0: sequential 1 offsets from 0x3B (step=1) - encoded as start+count */

/* Group 37: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_36) */

/* Group 38: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_36) */

/* Group 39: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_36) */

/* Group 40: base 0x10000 - 2 registers */
static const uint16_t ddrphy_offsets_group_40[] = {
    0x9, /* 32'h10009 */
    0x37 /* 32'h10037 */
};

/* Group 41: base 0x11000 - 2 registers (reuses ddrphy_offsets_group_40) */

/* Group 42: base 0x12000 - 2 registers (reuses ddrphy_offsets_group_40) */

/* Group 43: base 0x13000 - 2 registers (reuses ddrphy_offsets_group_40) */

/* Group 44: base 0x10000 - 2 registers */
static const uint16_t ddrphy_offsets_group_44[] = {
    0x4, /* 32'h10004 */
    0x3 /* 32'h10003 */
};

/* Group 45: base 0x11000 - 2 registers (reuses ddrphy_offsets_group_44) */

/* Group 46: base 0x12000 - 2 registers (reuses ddrphy_offsets_group_44) */

/* Group 47: base 0x13000 - 2 registers (reuses ddrphy_offsets_group_44) */

/* Group 48: base 0x20000 - 1 registers */
/* Group 48 seg 0: sequential 1 offsets from 0x4 (step=1) - encoded as start+count */

/* Group 49: base 0x30000 - 4 registers */
/* Group 49 seg 0: sequential 4 offsets from 0x50 (step=1) - encoded as start+count */

/* Group 50: base 0x31000 - 4 registers (reuses ddrphy_offsets_group_49) */

/* Group 51: base 0x10000 - 36 registers */
static const uint16_t ddrphy_offsets_group_51[] = {
    0x4E, /* 32'h1004e */
    0x4F, /* 32'h1004f */
    0x50, /* 32'h10050 */
    0x51, /* 32'h10051 */
    0x14E, /* 32'h1014e */
    0x14F, /* 32'h1014f */
    0x150, /* 32'h10150 */
    0x151, /* 32'h10151 */
    0x24E, /* 32'h1024e */
    0x24F, /* 32'h1024f */
    0x250, /* 32'h10250 */
    0x251, /* 32'h10251 */
    0x34E, /* 32'h1034e */
    0x34F, /* 32'h1034f */
    0x350, /* 32'h10350 */
    0x351, /* 32'h10351 */
    0x44E, /* 32'h1044e */
    0x44F, /* 32'h1044f */
    0x450, /* 32'h10450 */
    0x451, /* 32'h10451 */
    0x54E, /* 32'h1054e */
    0x54F, /* 32'h1054f */
    0x550, /* 32'h10550 */
    0x551, /* 32'h10551 */
    0x64E, /* 32'h1064e */
    0x64F, /* 32'h1064f */
    0x650, /* 32'h10650 */
    0x651, /* 32'h10651 */
    0x74E, /* 32'h1074e */
    0x74F, /* 32'h1074f */
    0x750, /* 32'h10750 */
    0x751, /* 32'h10751 */
    0x84E, /* 32'h1084e */
    0x84F, /* 32'h1084f */
    0x850, /* 32'h10850 */
    0x851 /* 32'h10851 */
};

/* Group 52: base 0x11000 - 36 registers (reuses ddrphy_offsets_group_51) */

/* Group 53: base 0x12000 - 36 registers (reuses ddrphy_offsets_group_51) */

/* Group 54: base 0x13000 - 36 registers (reuses ddrphy_offsets_group_51) */

/* Group 55: base 0x30000 - 3 registers */
static const uint16_t ddrphy_offsets_group_55[] = {
    0x30, /* 32'h30030 */
    0x31, /* 32'h30031 */
    0x35 /* 32'h30035 */
};

/* Group 56: base 0x31000 - 3 registers (reuses ddrphy_offsets_group_55) */

/* Group 57: base 0x10000 - 3 registers */
static const uint16_t ddrphy_offsets_group_57[] = {
    0x30, /* 32'h10030 */
    0x35, /* 32'h10035 */
    0x36 /* 32'h10036 */
};

/* Group 58: base 0x11000 - 3 registers (reuses ddrphy_offsets_group_57) */

/* Group 59: base 0x12000 - 3 registers (reuses ddrphy_offsets_group_57) */

/* Group 60: base 0x13000 - 3 registers (reuses ddrphy_offsets_group_57) */

/* Group 61: base 0x30000 - 1 registers */
/* Group 61 seg 0: sequential 1 offsets from 0x3C (step=1) - encoded as start+count */

/* Group 62: base 0x31000 - 1 registers (reuses ddrphy_offsets_group_61) */

/* Group 63: base 0x10000 - 3 registers */
/* Group 63 seg 0: sequential 3 offsets from 0x3C (step=1) - encoded as start+count */

/* Group 64: base 0x11000 - 3 registers (reuses ddrphy_offsets_group_63) */

/* Group 65: base 0x12000 - 3 registers (reuses ddrphy_offsets_group_63) */

/* Group 66: base 0x13000 - 3 registers (reuses ddrphy_offsets_group_63) */

/* Group 67: base 0x20000 - 5 registers */
static const uint16_t ddrphy_offsets_group_67[] = {
    0x3, /* 32'h20003 */
    0x1, /* 32'h20001 */
    0x9, /* 32'h20009 */
    0x8, /* 32'h20008 */
    0xD9 /* 32'h200d9 */
};

/* Group 68: base 0x30000 - 1 registers */
/* Group 68 seg 0: sequential 1 offsets from 0xEEF (step=1) - encoded as start+count */

/* Group 69: base 0x31000 - 1 registers (reuses ddrphy_offsets_group_68) */

/* Group 70: base 0x20000 - 1 registers */
/* Group 70 seg 0: sequential 1 offsets from 0x14 (step=1) - encoded as start+count */

/* Group 71: base 0x90000 - 1 registers */
/* Group 71 seg 0: sequential 1 offsets from 0x80A (step=1) - encoded as start+count */

/* Group 72: base 0x10000 - 2 registers */
static const uint16_t ddrphy_offsets_group_72[] = {
    0x40, /* 32'h10040 */
    0x42 /* 32'h10042 */
};

/* Group 73: base 0x90000 - 1 registers */
/* Group 73 seg 0: sequential 1 offsets from 0x80D (step=1) - encoded as start+count */

/* Group 74: base 0x10000 - 3 registers */
/* Group 74 seg 0: sequential 3 offsets from 0x43 (step=1) - encoded as start+count */

/* Group 75: base 0x11000 - 5 registers */
static const uint16_t ddrphy_offsets_group_75[] = {
    0x40, /* 32'h11040 */
    0x42, /* 32'h11042 */
    0x43, /* 32'h11043 */
    0x44, /* 32'h11044 */
    0x45 /* 32'h11045 */
};

/* Group 76: base 0x12000 - 5 registers (reuses ddrphy_offsets_group_75) */

/* Group 77: base 0x13000 - 5 registers (reuses ddrphy_offsets_group_75) */

/* Group 78: base 0x30000 - 5 registers */
static const uint16_t ddrphy_offsets_group_78[] = {
    0x40, /* 32'h30040 */
    0x41, /* 32'h30041 */
    0x42, /* 32'h30042 */
    0x43, /* 32'h30043 */
    0x330 /* 32'h30330 */
};

/* Group 79: base 0x31000 - 5 registers (reuses ddrphy_offsets_group_78) */

/* Group 80: base 0x20000 - 1 registers */
/* Group 80 seg 0: sequential 1 offsets from 0x331 (step=1) - encoded as start+count */

/* Group 81: base 0x10000 - 5 registers */
static const uint16_t ddrphy_offsets_group_81[] = {
    0x48, /* 32'h10048 */
    0x4A, /* 32'h1004a */
    0x4B, /* 32'h1004b */
    0x4C, /* 32'h1004c */
    0x4D /* 32'h1004d */
};

/* Group 82: base 0x11000 - 5 registers (reuses ddrphy_offsets_group_81) */

/* Group 83: base 0x12000 - 5 registers (reuses ddrphy_offsets_group_81) */

/* Group 84: base 0x13000 - 5 registers (reuses ddrphy_offsets_group_81) */

/* Group 85: base 0x30000 - 4 registers */
/* Group 85 seg 0: sequential 4 offsets from 0x48 (step=1) - encoded as start+count */

/* Group 86: base 0x31000 - 4 registers (reuses ddrphy_offsets_group_85) */

/* Group 87: base 0x30000 - 3 registers */
static const uint16_t ddrphy_offsets_group_87[] = {
    0x33, /* 32'h30033 */
    0x34, /* 32'h30034 */
    0x2E /* 32'h3002e */
};

/* Group 88: base 0x31000 - 3 registers (reuses ddrphy_offsets_group_87) */

/* Group 89: base 0x10000 - 3 registers */
static const uint16_t ddrphy_offsets_group_89[] = {
    0x33, /* 32'h10033 */
    0x2E, /* 32'h1002e */
    0x2F /* 32'h1002f */
};

/* Group 90: base 0x11000 - 3 registers (reuses ddrphy_offsets_group_89) */

/* Group 91: base 0x12000 - 3 registers (reuses ddrphy_offsets_group_89) */

/* Group 92: base 0x13000 - 3 registers (reuses ddrphy_offsets_group_89) */

/* Group 93: base 0x90000 - 1 registers */
/* Group 93 seg 0: sequential 1 offsets from 0x806 (step=1) - encoded as start+count */

/* Group 94: base 0x10000 - 2 registers */
/* Group 94 seg 0: sequential 2 offsets from 0xE8 (step=1) - encoded as start+count */

/* Group 95: base 0x11000 - 2 registers (reuses ddrphy_offsets_group_94) */

/* Group 96: base 0x12000 - 2 registers (reuses ddrphy_offsets_group_94) */

/* Group 97: base 0x13000 - 2 registers (reuses ddrphy_offsets_group_94) */

/* Group 98: base 0x10000 - 1 registers */
/* Group 98 seg 0: sequential 1 offsets from 0x1 (step=1) - encoded as start+count */

/* Group 99: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_98) */

/* Group 100: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_98) */

/* Group 101: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_98) */

/* Group 102: base 0x20000 - 7 registers */
static const uint16_t ddrphy_offsets_group_102[] = {
    0x12, /* 32'h20012 */
    0x17, /* 32'h20017 */
    0xA, /* 32'h2000a */
    0x186, /* 32'h20186 */
    0x187, /* 32'h20187 */
    0x10, /* 32'h20010 */
    0x11 /* 32'h20011 */
};

/* Group 103: base 0x90000 - 2 registers */
/* Group 103 seg 0: sequential 2 offsets from 0x80B (step=1) - encoded as start+count */

/* Group 104: base 0x10000 - 1 registers (reuses ddrphy_offsets_group_0) */

/* Group 105: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_0) */

/* Group 106: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_0) */

/* Group 107: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_0) */

/* Group 108: base 0x10000 - 1 registers (reuses ddrphy_offsets_group_70) */

/* Group 109: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_70) */

/* Group 110: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_70) */

/* Group 111: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_70) */

/* Group 112: base 0x20000 - 19 registers */
/* Group 112 seg 0: sequential 12 offsets from 0x35 (step=1) - encoded as start+count */
static const uint16_t ddrphy_offsets_group_112[] = {
    0x2C, /* 32'h2002c */
    0x2D, /* 32'h2002d */
    0x30, /* 32'h20030 */
    0x2E, /* 32'h2002e */
    0x2F, /* 32'h2002f */
    0xC, /* 32'h2000c */
    0x1B /* 32'h2001b */
};

/* Group 113: base 0x10000 - 1 registers */
/* Group 113 seg 0: sequential 1 offsets from 0x7 (step=1) - encoded as start+count */

/* Group 114: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_113) */

/* Group 115: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_113) */

/* Group 116: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_113) */

/* Group 117: base 0x90000 - 8 registers */
/* Group 117 seg 0: sequential 8 offsets from 0x8F0 (step=1) - encoded as start+count */

/* Group 118: base 0x41000 - 448 registers */
/* Group 118 seg 0: sequential 448 offsets from 0x8 (step=1) - encoded as start+count */

/* Group 119: base 0x20000 - 5 registers */
static const uint16_t ddrphy_offsets_group_119[] = {
    0x15, /* 32'h20015 */
    0x4C, /* 32'h2004c */
    0x4D, /* 32'h2004d */
    0x41, /* 32'h20041 */
    0x45 /* 32'h20045 */
};

/* Group 120: base 0x10000 - 1 registers */
/* Group 120 seg 0: sequential 1 offsets from 0x57 (step=1) - encoded as start+count */

/* Group 121: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_120) */

/* Group 122: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_120) */

/* Group 123: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_120) */

/* Group 124: base 0x10000 - 1 registers */
/* Group 124 seg 0: sequential 1 offsets from 0xF (step=1) - encoded as start+count */

/* Group 125: base 0x11000 - 1 registers (reuses ddrphy_offsets_group_124) */

/* Group 126: base 0x12000 - 1 registers (reuses ddrphy_offsets_group_124) */

/* Group 127: base 0x13000 - 1 registers (reuses ddrphy_offsets_group_124) */

/* Group 128: base 0x90000 - 7 registers */
static const uint16_t ddrphy_offsets_group_128[] = {
    0x803, /* 32'h90803 */
    0x804, /* 32'h90804 */
    0x805, /* 32'h90805 */
    0x903, /* 32'h90903 */
    0x90B, /* 32'h9090b */
    0x811, /* 32'h90811 */
    0x812 /* 32'h90812 */
};

/* Group 129: base 0x20000 - 1 registers */
/* Group 129 seg 0: sequential 1 offsets from 0x72 (step=1) - encoded as start+count */

/* Group 130: base 0x90000 - 1 registers */
/* Group 130 seg 0: sequential 1 offsets from 0x80E (step=1) - encoded as start+count */

/* Group 131: base 0x20000 - 1 registers */
/* Group 131 seg 0: sequential 1 offsets from 0x73 (step=1) - encoded as start+count */

/* Group 132: base 0x90000 - 1 registers */
/* Group 132 seg 0: sequential 1 offsets from 0x80F (step=1) - encoded as start+count */

/* Group 133: base 0x41000 - 2264 registers */
/* Group 133 seg 0: sequential 8 offsets from 0x0 (step=1) - encoded as start+count */
/* Group 133 seg 1: sequential 2256 offsets from 0x388 (step=1) - encoded as start+count */

/* Group 134: base 0x90000 - 1248 registers */
/* Group 134 seg 0: sequential 1248 offsets from 0x2E (step=1) - encoded as start+count */

/* Group 135: base 0xD0000 - 1 registers */
/* Group 135 seg 0: sequential 1 offsets from 0xE7 (step=1) - encoded as start+count */

/* Group 136: base 0x90000 - 15 registers */
static const uint16_t ddrphy_offsets_group_136[] = {
    0x1C, /* 32'h9001c */
    0x20, /* 32'h90020 */
    0x24, /* 32'h90024 */
    0x25, /* 32'h90025 */
    0x26, /* 32'h90026 */
    0x2B, /* 32'h9002b */
    0x708, /* 32'h90708 */
    0x700, /* 32'h90700 */
    0x701, /* 32'h90701 */
    0x702, /* 32'h90702 */
    0x703, /* 32'h90703 */
    0x704, /* 32'h90704 */
    0x705, /* 32'h90705 */
    0x706, /* 32'h90706 */
    0x707 /* 32'h90707 */
};

/* Group 137: base 0x20000 - 161 registers */
static const uint16_t ddrphy_offsets_group_137[] = {
    0x18A, /* 32'h2018a */
    0x124, /* 32'h20124 */
    0x18B, /* 32'h2018b */
    0x125, /* 32'h20125 */
    0x18C, /* 32'h2018c */
    0x126, /* 32'h20126 */
    0x18D, /* 32'h2018d */
    0x127, /* 32'h20127 */
    0x18E, /* 32'h2018e */
    0x128, /* 32'h20128 */
    0x18F, /* 32'h2018f */
    0x129, /* 32'h20129 */
    0x190, /* 32'h20190 */
    0x12A, /* 32'h2012a */
    0x191, /* 32'h20191 */
    0x12B, /* 32'h2012b */
    0x192, /* 32'h20192 */
    0x12C, /* 32'h2012c */
    0x193, /* 32'h20193 */
    0x12D, /* 32'h2012d */
    0x194, /* 32'h20194 */
    0x12E, /* 32'h2012e */
    0x195, /* 32'h20195 */
    0x12F, /* 32'h2012f */
    0x196, /* 32'h20196 */
    0x130, /* 32'h20130 */
    0x197, /* 32'h20197 */
    0x131, /* 32'h20131 */
    0x198, /* 32'h20198 */
    0x132, /* 32'h20132 */
    0x199, /* 32'h20199 */
    0x133, /* 32'h20133 */
    0x19A, /* 32'h2019a */
    0x134, /* 32'h20134 */
    0x19B, /* 32'h2019b */
    0x135, /* 32'h20135 */
    0x19C, /* 32'h2019c */
    0x136, /* 32'h20136 */
    0x19D, /* 32'h2019d */
    0x137, /* 32'h20137 */
    0x19E, /* 32'h2019e */
    0x138, /* 32'h20138 */
    0x19F, /* 32'h2019f */
    0x139, /* 32'h20139 */
    0x1A0, /* 32'h201a0 */
    0x13A, /* 32'h2013a */
    0x1A1, /* 32'h201a1 */
    0x13B, /* 32'h2013b */
    0x1A2, /* 32'h201a2 */
    0x13C, /* 32'h2013c */
    0x1A3, /* 32'h201a3 */
    0x13D, /* 32'h2013d */
    0x1A4, /* 32'h201a4 */
    0x13E, /* 32'h2013e */
    0x1A5, /* 32'h201a5 */
    0x13F, /* 32'h2013f */
    0x1A6, /* 32'h201a6 */
    0x140, /* 32'h20140 */
    0x1A7, /* 32'h201a7 */
    0x141, /* 32'h20141 */
    0x1A8, /* 32'h201a8 */
    0x142, /* 32'h20142 */
    0x1A9, /* 32'h201a9 */
    0x143, /* 32'h20143 */
    0x1AA, /* 32'h201aa */
    0x144, /* 32'h20144 */
    0x1AB, /* 32'h201ab */
    0x145, /* 32'h20145 */
    0x1AC, /* 32'h201ac */
    0x146, /* 32'h20146 */
    0x1AD, /* 32'h201ad */
    0x147, /* 32'h20147 */
    0x1AE, /* 32'h201ae */
    0x148, /* 32'h20148 */
    0x1AF, /* 32'h201af */
    0x149, /* 32'h20149 */
    0x1B0, /* 32'h201b0 */
    0x14A, /* 32'h2014a */
    0x1B1, /* 32'h201b1 */
    0x14B, /* 32'h2014b */
    0x1B2, /* 32'h201b2 */
    0x14C, /* 32'h2014c */
    0x1B3, /* 32'h201b3 */
    0x14D, /* 32'h2014d */
    0x1B4, /* 32'h201b4 */
    0x14E, /* 32'h2014e */
    0x1B5, /* 32'h201b5 */
    0x14F, /* 32'h2014f */
    0x1B6, /* 32'h201b6 */
    0x150, /* 32'h20150 */
    0x1B7, /* 32'h201b7 */
    0x151, /* 32'h20151 */
    0x1B8, /* 32'h201b8 */
    0x152, /* 32'h20152 */
    0x1B9, /* 32'h201b9 */
    0x153, /* 32'h20153 */
    0x1BA, /* 32'h201ba */
    0x154, /* 32'h20154 */
    0x1BB, /* 32'h201bb */
    0x155, /* 32'h20155 */
    0x1BC, /* 32'h201bc */
    0x156, /* 32'h20156 */
    0x1BD, /* 32'h201bd */
    0x157, /* 32'h20157 */
    0x1BE, /* 32'h201be */
    0x158, /* 32'h20158 */
    0x1BF, /* 32'h201bf */
    0x159, /* 32'h20159 */
    0x1C0, /* 32'h201c0 */
    0x15A, /* 32'h2015a */
    0x1C1, /* 32'h201c1 */
    0x15B, /* 32'h2015b */
    0x1C2, /* 32'h201c2 */
    0x15C, /* 32'h2015c */
    0x1C3, /* 32'h201c3 */
    0x15D, /* 32'h2015d */
    0x1C4, /* 32'h201c4 */
    0x15E, /* 32'h2015e */
    0x1C5, /* 32'h201c5 */
    0x15F, /* 32'h2015f */
    0x1C6, /* 32'h201c6 */
    0x160, /* 32'h20160 */
    0x1C7, /* 32'h201c7 */
    0x161, /* 32'h20161 */
    0x1C8, /* 32'h201c8 */
    0x162, /* 32'h20162 */
    0x1C9, /* 32'h201c9 */
    0x163, /* 32'h20163 */
    0x1CA, /* 32'h201ca */
    0x164, /* 32'h20164 */
    0x1CB, /* 32'h201cb */
    0x165, /* 32'h20165 */
    0x1CC, /* 32'h201cc */
    0x166, /* 32'h20166 */
    0x1CD, /* 32'h201cd */
    0x167, /* 32'h20167 */
    0x1CE, /* 32'h201ce */
    0x168, /* 32'h20168 */
    0x1CF, /* 32'h201cf */
    0x169, /* 32'h20169 */
    0x1D0, /* 32'h201d0 */
    0x16A, /* 32'h2016a */
    0x1D1, /* 32'h201d1 */
    0x16B, /* 32'h2016b */
    0x1D2, /* 32'h201d2 */
    0x16C, /* 32'h2016c */
    0x1D3, /* 32'h201d3 */
    0x16D, /* 32'h2016d */
    0x1D4, /* 32'h201d4 */
    0x16E, /* 32'h2016e */
    0x1D5, /* 32'h201d5 */
    0x16F, /* 32'h2016f */
    0x1D6, /* 32'h201d6 */
    0x170, /* 32'h20170 */
    0x1D7, /* 32'h201d7 */
    0x171, /* 32'h20171 */
    0x1D8, /* 32'h201d8 */
    0x172, /* 32'h20172 */
    0x1D9, /* 32'h201d9 */
    0x173, /* 32'h20173 */
    0x1DA /* 32'h201da */
};

/* Group 138: base 0xC0000 - 6 registers */
static const uint16_t ddrphy_offsets_group_138[] = {
    0x1, /* 32'hc0001 */
    0x2, /* 32'hc0002 */
    0x3, /* 32'hc0003 */
    0x0, /* 32'hc0000 */
    0x6, /* 32'hc0006 */
    0x7 /* 32'hc0007 */
};

/* Group 139: base 0x90000 - 35 registers */
static const uint16_t ddrphy_offsets_group_139[] = {
    0x70C, /* 32'h9070c */
    0x70D, /* 32'h9070d */
    0x70E, /* 32'h9070e */
    0xC13, /* 32'h90c13 */
    0x70F, /* 32'h9070f */
    0x710, /* 32'h90710 */
    0x711, /* 32'h90711 */
    0x713, /* 32'h90713 */
    0x714, /* 32'h90714 */
    0x715, /* 32'h90715 */
    0xC12, /* 32'h90c12 */
    0x712, /* 32'h90712 */
    0x716, /* 32'h90716 */
    0x717, /* 32'h90717 */
    0x718, /* 32'h90718 */
    0x719, /* 32'h90719 */
    0x71A, /* 32'h9071a */
    0x71B, /* 32'h9071b */
    0x904, /* 32'h90904 */
    0x986, /* 32'h90986 */
    0x920, /* 32'h90920 */
    0x921, /* 32'h90921 */
    0x922, /* 32'h90922 */
    0x923, /* 32'h90923 */
    0x924, /* 32'h90924 */
    0x925, /* 32'h90925 */
    0x926, /* 32'h90926 */
    0x927, /* 32'h90927 */
    0x930, /* 32'h90930 */
    0x931, /* 32'h90931 */
    0x932, /* 32'h90932 */
    0x933, /* 32'h90933 */
    0x90A, /* 32'h9090a */
    0x90C, /* 32'h9090c */
    0x90D /* 32'h9090d */
};

/* Group 140: base 0x20000 - 3 registers */
/* Group 140 seg 0: sequential 3 offsets from 0xF0 (step=1) - encoded as start+count */

/* Group 141: base 0x10000 - 5 registers */
static const uint16_t ddrphy_offsets_group_141[] = {
    0xB9, /* 32'h100b9 */
    0xB1, /* 32'h100b1 */
    0xBA, /* 32'h100ba */
    0xA2, /* 32'h100a2 */
    0xB5 /* 32'h100b5 */
};

/* Group 142: base 0x11000 - 5 registers (reuses ddrphy_offsets_group_141) */

/* Group 143: base 0x12000 - 5 registers (reuses ddrphy_offsets_group_141) */

/* Group 144: base 0x13000 - 5 registers (reuses ddrphy_offsets_group_141) */

/* Group 145: base 0x70000 - 73 registers */
/* Group 145 seg 0: sequential 8 offsets from 0x24 (step=1) - encoded as start+count */
/* Group 145 seg 1: sequential 8 offsets from 0x124 (step=1) - encoded as start+count */
/* Group 145 seg 2: sequential 8 offsets from 0x224 (step=1) - encoded as start+count */
/* Group 145 seg 3: sequential 8 offsets from 0x324 (step=1) - encoded as start+count */
/* Group 145 seg 4: sequential 8 offsets from 0x424 (step=1) - encoded as start+count */
/* Group 145 seg 5: sequential 8 offsets from 0x524 (step=1) - encoded as start+count */
/* Group 145 seg 6: sequential 8 offsets from 0x624 (step=1) - encoded as start+count */
/* Group 145 seg 7: sequential 8 offsets from 0x724 (step=1) - encoded as start+count */
/* Group 145 seg 8: sequential 8 offsets from 0x824 (step=1) - encoded as start+count */
/* Group 145 seg 9: sequential 1 offsets from 0x65 (step=1) - encoded as start+count */

/* Group 146: base 0x20000 - 2 registers */
static const uint16_t ddrphy_offsets_group_146[] = {
    0x7E, /* 32'h2007e */
    0xEF /* 32'h200ef */
};

/* Group 147: base 0x90000 - 1 registers */
/* Group 147 seg 0: sequential 1 offsets from 0x910 (step=1) - encoded as start+count */

/* Group 148: base 0x20000 - 3 registers */
static const uint16_t ddrphy_offsets_group_148[] = {
    0x310, /* 32'h20310 */
    0x311, /* 32'h20311 */
    0x49 /* 32'h20049 */
};

/* Group 149: base 0x10000 - 12 registers */
static const uint16_t ddrphy_offsets_group_149[] = {
    0xBE, /* 32'h100be */
    0xB0, /* 32'h100b0 */
    0x80, /* 32'h10080 */
    0x81, /* 32'h10081 */
    0x82, /* 32'h10082 */
    0x83, /* 32'h10083 */
    0x84, /* 32'h10084 */
    0x85, /* 32'h10085 */
    0x86, /* 32'h10086 */
    0x87, /* 32'h10087 */
    0x56, /* 32'h10056 */
    0xD9 /* 32'h100d9 */
};

/* Group 150: base 0x11000 - 12 registers (reuses ddrphy_offsets_group_149) */

/* Group 151: base 0x12000 - 12 registers (reuses ddrphy_offsets_group_149) */

/* Group 152: base 0x13000 - 12 registers (reuses ddrphy_offsets_group_149) */

/* Group 153: base 0x30000 - 1 registers */
/* Group 153 seg 0: sequential 1 offsets from 0xA7 (step=1) - encoded as start+count */

/* Group 154: base 0x31000 - 1 registers (reuses ddrphy_offsets_group_153) */

/* Group 155: base 0x30000 - 15 registers */
static const uint16_t ddrphy_offsets_group_155[] = {
    0x2, /* 32'h30002 */
    0x7, /* 32'h30007 */
    0x8, /* 32'h30008 */
    0x5, /* 32'h30005 */
    0x6, /* 32'h30006 */
    0x1, /* 32'h30001 */
    0x101, /* 32'h30101 */
    0x201, /* 32'h30201 */
    0x301, /* 32'h30301 */
    0x401, /* 32'h30401 */
    0x501, /* 32'h30501 */
    0x601, /* 32'h30601 */
    0x701, /* 32'h30701 */
    0x801, /* 32'h30801 */
    0x901 /* 32'h30901 */
};

/* Group 156: base 0x31000 - 15 registers (reuses ddrphy_offsets_group_155) */

/* Group 157: base 0x10000 - 208 registers */
static const uint16_t ddrphy_offsets_group_157[] = {
    0x0, /* 32'h10000 */
    0xAD, /* 32'h100ad */
    0xAF, /* 32'h100af */
    0x20, /* 32'h10020 */
    0x21, /* 32'h10021 */
    0x28, /* 32'h10028 */
    0x29, /* 32'h10029 */
    0x66, /* 32'h10066 */
    0x67, /* 32'h10067 */
    0x5A, /* 32'h1005a */
    0x5B, /* 32'h1005b */
    0x5C, /* 32'h1005c */
    0x5D, /* 32'h1005d */
    0x2A, /* 32'h1002a */
    0x2B, /* 32'h1002b */
    0x24, /* 32'h10024 */
    0x25, /* 32'h10025 */
    0x26, /* 32'h10026 */
    0x27, /* 32'h10027 */
    0x10, /* 32'h10010 */
    0x11, /* 32'h10011 */
    0x12, /* 32'h10012 */
    0x13, /* 32'h10013 */
    0x68, /* 32'h10068 */
    0x69, /* 32'h10069 */
    0x6A, /* 32'h1006a */
    0x6B, /* 32'h1006b */
    0x6C, /* 32'h1006c */
    0x6D, /* 32'h1006d */
    0x6E, /* 32'h1006e */
    0x6F, /* 32'h1006f */
    0x1C, /* 32'h1001c */
    0x1D, /* 32'h1001d */
    0x1E, /* 32'h1001e */
    0x1F, /* 32'h1001f */
    0x124, /* 32'h10124 */
    0x125, /* 32'h10125 */
    0x126, /* 32'h10126 */
    0x127, /* 32'h10127 */
    0x110, /* 32'h10110 */
    0x111, /* 32'h10111 */
    0x112, /* 32'h10112 */
    0x113, /* 32'h10113 */
    0x168, /* 32'h10168 */
    0x169, /* 32'h10169 */
    0x16A, /* 32'h1016a */
    0x16B, /* 32'h1016b */
    0x16C, /* 32'h1016c */
    0x16D, /* 32'h1016d */
    0x16E, /* 32'h1016e */
    0x16F, /* 32'h1016f */
    0x11C, /* 32'h1011c */
    0x11D, /* 32'h1011d */
    0x11E, /* 32'h1011e */
    0x11F, /* 32'h1011f */
    0x224, /* 32'h10224 */
    0x225, /* 32'h10225 */
    0x226, /* 32'h10226 */
    0x227, /* 32'h10227 */
    0x210, /* 32'h10210 */
    0x211, /* 32'h10211 */
    0x212, /* 32'h10212 */
    0x213, /* 32'h10213 */
    0x268, /* 32'h10268 */
    0x269, /* 32'h10269 */
    0x26A, /* 32'h1026a */
    0x26B, /* 32'h1026b */
    0x26C, /* 32'h1026c */
    0x26D, /* 32'h1026d */
    0x26E, /* 32'h1026e */
    0x26F, /* 32'h1026f */
    0x21C, /* 32'h1021c */
    0x21D, /* 32'h1021d */
    0x21E, /* 32'h1021e */
    0x21F, /* 32'h1021f */
    0x324, /* 32'h10324 */
    0x325, /* 32'h10325 */
    0x326, /* 32'h10326 */
    0x327, /* 32'h10327 */
    0x310, /* 32'h10310 */
    0x311, /* 32'h10311 */
    0x312, /* 32'h10312 */
    0x313, /* 32'h10313 */
    0x368, /* 32'h10368 */
    0x369, /* 32'h10369 */
    0x36A, /* 32'h1036a */
    0x36B, /* 32'h1036b */
    0x36C, /* 32'h1036c */
    0x36D, /* 32'h1036d */
    0x36E, /* 32'h1036e */
    0x36F, /* 32'h1036f */
    0x31C, /* 32'h1031c */
    0x31D, /* 32'h1031d */
    0x31E, /* 32'h1031e */
    0x31F, /* 32'h1031f */
    0x424, /* 32'h10424 */
    0x425, /* 32'h10425 */
    0x426, /* 32'h10426 */
    0x427, /* 32'h10427 */
    0x410, /* 32'h10410 */
    0x411, /* 32'h10411 */
    0x412, /* 32'h10412 */
    0x413, /* 32'h10413 */
    0x468, /* 32'h10468 */
    0x469, /* 32'h10469 */
    0x46A, /* 32'h1046a */
    0x46B, /* 32'h1046b */
    0x46C, /* 32'h1046c */
    0x46D, /* 32'h1046d */
    0x46E, /* 32'h1046e */
    0x46F, /* 32'h1046f */
    0x41C, /* 32'h1041c */
    0x41D, /* 32'h1041d */
    0x41E, /* 32'h1041e */
    0x41F, /* 32'h1041f */
    0x524, /* 32'h10524 */
    0x525, /* 32'h10525 */
    0x526, /* 32'h10526 */
    0x527, /* 32'h10527 */
    0x510, /* 32'h10510 */
    0x511, /* 32'h10511 */
    0x512, /* 32'h10512 */
    0x513, /* 32'h10513 */
    0x568, /* 32'h10568 */
    0x569, /* 32'h10569 */
    0x56A, /* 32'h1056a */
    0x56B, /* 32'h1056b */
    0x56C, /* 32'h1056c */
    0x56D, /* 32'h1056d */
    0x56E, /* 32'h1056e */
    0x56F, /* 32'h1056f */
    0x51C, /* 32'h1051c */
    0x51D, /* 32'h1051d */
    0x51E, /* 32'h1051e */
    0x51F, /* 32'h1051f */
    0x624, /* 32'h10624 */
    0x625, /* 32'h10625 */
    0x626, /* 32'h10626 */
    0x627, /* 32'h10627 */
    0x610, /* 32'h10610 */
    0x611, /* 32'h10611 */
    0x612, /* 32'h10612 */
    0x613, /* 32'h10613 */
    0x668, /* 32'h10668 */
    0x669, /* 32'h10669 */
    0x66A, /* 32'h1066a */
    0x66B, /* 32'h1066b */
    0x66C, /* 32'h1066c */
    0x66D, /* 32'h1066d */
    0x66E, /* 32'h1066e */
    0x66F, /* 32'h1066f */
    0x61C, /* 32'h1061c */
    0x61D, /* 32'h1061d */
    0x61E, /* 32'h1061e */
    0x61F, /* 32'h1061f */
    0x724, /* 32'h10724 */
    0x725, /* 32'h10725 */
    0x726, /* 32'h10726 */
    0x727, /* 32'h10727 */
    0x710, /* 32'h10710 */
    0x711, /* 32'h10711 */
    0x712, /* 32'h10712 */
    0x713, /* 32'h10713 */
    0x768, /* 32'h10768 */
    0x769, /* 32'h10769 */
    0x76A, /* 32'h1076a */
    0x76B, /* 32'h1076b */
    0x76C, /* 32'h1076c */
    0x76D, /* 32'h1076d */
    0x76E, /* 32'h1076e */
    0x76F, /* 32'h1076f */
    0x71C, /* 32'h1071c */
    0x71D, /* 32'h1071d */
    0x71E, /* 32'h1071e */
    0x71F, /* 32'h1071f */
    0x824, /* 32'h10824 */
    0x825, /* 32'h10825 */
    0x826, /* 32'h10826 */
    0x827, /* 32'h10827 */
    0x810, /* 32'h10810 */
    0x811, /* 32'h10811 */
    0x812, /* 32'h10812 */
    0x813, /* 32'h10813 */
    0x868, /* 32'h10868 */
    0x869, /* 32'h10869 */
    0x86A, /* 32'h1086a */
    0x86B, /* 32'h1086b */
    0x86C, /* 32'h1086c */
    0x86D, /* 32'h1086d */
    0x86E, /* 32'h1086e */
    0x86F, /* 32'h1086f */
    0x81C, /* 32'h1081c */
    0x81D, /* 32'h1081d */
    0x81E, /* 32'h1081e */
    0x81F, /* 32'h1081f */
    0xC, /* 32'h1000c */
    0xD, /* 32'h1000d */
    0x15, /* 32'h10015 */
    0x16, /* 32'h10016 */
    0x19, /* 32'h10019 */
    0x1B, /* 32'h1001b */
    0x22, /* 32'h10022 */
    0x23, /* 32'h10023 */
    0xD0, /* 32'h100d0 */
    0xD1, /* 32'h100d1 */
    0xD2, /* 32'h100d2 */
    0xD3, /* 32'h100d3 */
    0xD4 /* 32'h100d4 */
};

/* Group 158: base 0x11000 - 208 registers (reuses ddrphy_offsets_group_157) */

/* Group 159: base 0x12000 - 208 registers (reuses ddrphy_offsets_group_157) */

/* Group 160: base 0x13000 - 208 registers (reuses ddrphy_offsets_group_157) */

/* Group 161: base 0x90000 - 3 registers */
static const uint16_t ddrphy_offsets_group_161[] = {
    0x807, /* 32'h90807 */
    0x808, /* 32'h90808 */
    0x813 /* 32'h90813 */
};

/* Group 162: base 0x20000 - 3 registers */
static const uint16_t ddrphy_offsets_group_162[] = {
    0x4E, /* 32'h2004e */
    0xD, /* 32'h2000d */
    0x77 /* 32'h20077 */
};

/*
 * Flat register group array - one entry per segment, in source order.
 * Dispatch on .type at runtime: SCATTERED uses .offsets,
 *                               SEQUENTIAL uses .start_offset.
 */

#define DDRPHY_REG_ENTRY_COUNT 174U

static const ddrphy_reg_group_t ddrphy_reg_groups[] = {
    /* Group 0 seg 0: sequential 1 offsets from 0xA5 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA5U,
    },
    /* Group 1 seg 0: sequential 1 offsets from 0x36 */
    {
        .base_addr = 0xD0000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x36U,
    },
    /* Group 2 seg 0: scattered 7 offsets */
    {
        .base_addr = 0x20000U,
        .count = 7U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_2,
    },
    /* Group 3 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x30000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_3,
    },
    /* Group 4 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x31000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_3,
    },
    /* Group 5 seg 0: sequential 1 offsets from 0x86 */
    {
        .base_addr = 0xC0000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x86U,
    },
    /* Group 6 seg 0: sequential 1 offsets from 0x11B */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x11BU,
    },
    /* Group 7 seg 0: sequential 1 offsets from 0xA3 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA3U,
    },
    /* Group 8 seg 0: sequential 1 offsets from 0xA3 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA3U,
    },
    /* Group 9 seg 0: sequential 1 offsets from 0xA3 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA3U,
    },
    /* Group 10 seg 0: sequential 1 offsets from 0xA3 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA3U,
    },
    /* Group 11 seg 0: scattered 12 offsets */
    {
        .base_addr = 0xC0000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_11,
    },
    /* Group 12 seg 0: sequential 1 offsets from 0x8FF */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x8FFU,
    },
    /* Group 13 seg 0: sequential 1 offsets from 0x93 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x93U,
    },
    /* Group 14 seg 0: sequential 1 offsets from 0x93 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x93U,
    },
    /* Group 15 seg 0: sequential 1 offsets from 0x93 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x93U,
    },
    /* Group 16 seg 0: sequential 1 offsets from 0x93 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x93U,
    },
    /* Group 17 seg 0: sequential 1 offsets from 0x51 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x51U,
    },
    /* Group 18 seg 0: sequential 1 offsets from 0x802 */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x802U,
    },
    /* Group 19 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x20000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_19,
    },
    /* Group 20 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x90000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_20,
    },
    /* Group 21 seg 0: scattered 8 offsets */
    {
        .base_addr = 0x10000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_21,
    },
    /* Group 22 seg 0: scattered 8 offsets */
    {
        .base_addr = 0x11000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_21,
    },
    /* Group 23 seg 0: scattered 8 offsets */
    {
        .base_addr = 0x12000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_21,
    },
    /* Group 24 seg 0: scattered 8 offsets */
    {
        .base_addr = 0x13000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_21,
    },
    /* Group 25 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_25,
    },
    /* Group 26 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x11000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_25,
    },
    /* Group 27 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x12000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_25,
    },
    /* Group 28 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x13000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_25,
    },
    /* Group 29 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x20000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_29,
    },
    /* Group 30 seg 0: sequential 3 offsets from 0x38 */
    {
        .base_addr = 0x30000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x38U,
    },
    /* Group 31 seg 0: sequential 3 offsets from 0x38 */
    {
        .base_addr = 0x31000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x38U,
    },
    /* Group 32 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_32,
    },
    /* Group 33 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x11000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_32,
    },
    /* Group 34 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x12000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_32,
    },
    /* Group 35 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x13000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_32,
    },
    /* Group 36 seg 0: sequential 1 offsets from 0x3B */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3BU,
    },
    /* Group 37 seg 0: sequential 1 offsets from 0x3B */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3BU,
    },
    /* Group 38 seg 0: sequential 1 offsets from 0x3B */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3BU,
    },
    /* Group 39 seg 0: sequential 1 offsets from 0x3B */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3BU,
    },
    /* Group 40 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_40,
    },
    /* Group 41 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x11000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_40,
    },
    /* Group 42 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x12000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_40,
    },
    /* Group 43 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x13000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_40,
    },
    /* Group 44 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_44,
    },
    /* Group 45 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x11000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_44,
    },
    /* Group 46 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x12000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_44,
    },
    /* Group 47 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x13000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_44,
    },
    /* Group 48 seg 0: sequential 1 offsets from 0x4 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x4U,
    },
    /* Group 49 seg 0: sequential 4 offsets from 0x50 */
    {
        .base_addr = 0x30000U,
        .count = 4U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x50U,
    },
    /* Group 50 seg 0: sequential 4 offsets from 0x50 */
    {
        .base_addr = 0x31000U,
        .count = 4U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x50U,
    },
    /* Group 51 seg 0: scattered 36 offsets */
    {
        .base_addr = 0x10000U,
        .count = 36U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_51,
    },
    /* Group 52 seg 0: scattered 36 offsets */
    {
        .base_addr = 0x11000U,
        .count = 36U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_51,
    },
    /* Group 53 seg 0: scattered 36 offsets */
    {
        .base_addr = 0x12000U,
        .count = 36U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_51,
    },
    /* Group 54 seg 0: scattered 36 offsets */
    {
        .base_addr = 0x13000U,
        .count = 36U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_51,
    },
    /* Group 55 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x30000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_55,
    },
    /* Group 56 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x31000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_55,
    },
    /* Group 57 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x10000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_57,
    },
    /* Group 58 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x11000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_57,
    },
    /* Group 59 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x12000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_57,
    },
    /* Group 60 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x13000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_57,
    },
    /* Group 61 seg 0: sequential 1 offsets from 0x3C */
    {
        .base_addr = 0x30000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 62 seg 0: sequential 1 offsets from 0x3C */
    {
        .base_addr = 0x31000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 63 seg 0: sequential 3 offsets from 0x3C */
    {
        .base_addr = 0x10000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 64 seg 0: sequential 3 offsets from 0x3C */
    {
        .base_addr = 0x11000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 65 seg 0: sequential 3 offsets from 0x3C */
    {
        .base_addr = 0x12000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 66 seg 0: sequential 3 offsets from 0x3C */
    {
        .base_addr = 0x13000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x3CU,
    },
    /* Group 67 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x20000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_67,
    },
    /* Group 68 seg 0: sequential 1 offsets from 0xEEF */
    {
        .base_addr = 0x30000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xEEFU,
    },
    /* Group 69 seg 0: sequential 1 offsets from 0xEEF */
    {
        .base_addr = 0x31000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xEEFU,
    },
    /* Group 70 seg 0: sequential 1 offsets from 0x14 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x14U,
    },
    /* Group 71 seg 0: sequential 1 offsets from 0x80A */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x80AU,
    },
    /* Group 72 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_72,
    },
    /* Group 73 seg 0: sequential 1 offsets from 0x80D */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x80DU,
    },
    /* Group 74 seg 0: sequential 3 offsets from 0x43 */
    {
        .base_addr = 0x10000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x43U,
    },
    /* Group 75 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x11000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_75,
    },
    /* Group 76 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x12000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_75,
    },
    /* Group 77 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x13000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_75,
    },
    /* Group 78 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x30000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_78,
    },
    /* Group 79 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x31000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_78,
    },
    /* Group 80 seg 0: sequential 1 offsets from 0x331 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x331U,
    },
    /* Group 81 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x10000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_81,
    },
    /* Group 82 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x11000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_81,
    },
    /* Group 83 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x12000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_81,
    },
    /* Group 84 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x13000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_81,
    },
    /* Group 85 seg 0: sequential 4 offsets from 0x48 */
    {
        .base_addr = 0x30000U,
        .count = 4U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x48U,
    },
    /* Group 86 seg 0: sequential 4 offsets from 0x48 */
    {
        .base_addr = 0x31000U,
        .count = 4U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x48U,
    },
    /* Group 87 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x30000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_87,
    },
    /* Group 88 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x31000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_87,
    },
    /* Group 89 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x10000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_89,
    },
    /* Group 90 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x11000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_89,
    },
    /* Group 91 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x12000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_89,
    },
    /* Group 92 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x13000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_89,
    },
    /* Group 93 seg 0: sequential 1 offsets from 0x806 */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x806U,
    },
    /* Group 94 seg 0: sequential 2 offsets from 0xE8 */
    {
        .base_addr = 0x10000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xE8U,
    },
    /* Group 95 seg 0: sequential 2 offsets from 0xE8 */
    {
        .base_addr = 0x11000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xE8U,
    },
    /* Group 96 seg 0: sequential 2 offsets from 0xE8 */
    {
        .base_addr = 0x12000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xE8U,
    },
    /* Group 97 seg 0: sequential 2 offsets from 0xE8 */
    {
        .base_addr = 0x13000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xE8U,
    },
    /* Group 98 seg 0: sequential 1 offsets from 0x1 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x1U,
    },
    /* Group 99 seg 0: sequential 1 offsets from 0x1 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x1U,
    },
    /* Group 100 seg 0: sequential 1 offsets from 0x1 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x1U,
    },
    /* Group 101 seg 0: sequential 1 offsets from 0x1 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x1U,
    },
    /* Group 102 seg 0: scattered 7 offsets */
    {
        .base_addr = 0x20000U,
        .count = 7U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_102,
    },
    /* Group 103 seg 0: sequential 2 offsets from 0x80B */
    {
        .base_addr = 0x90000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x80BU,
    },
    /* Group 104 seg 0: sequential 1 offsets from 0xA5 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA5U,
    },
    /* Group 105 seg 0: sequential 1 offsets from 0xA5 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA5U,
    },
    /* Group 106 seg 0: sequential 1 offsets from 0xA5 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA5U,
    },
    /* Group 107 seg 0: sequential 1 offsets from 0xA5 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA5U,
    },
    /* Group 108 seg 0: sequential 1 offsets from 0x14 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x14U,
    },
    /* Group 109 seg 0: sequential 1 offsets from 0x14 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x14U,
    },
    /* Group 110 seg 0: sequential 1 offsets from 0x14 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x14U,
    },
    /* Group 111 seg 0: sequential 1 offsets from 0x14 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x14U,
    },
    /* Group 112 seg 0: sequential 12 offsets from 0x35 */
    {
        .base_addr = 0x20000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x35U,
    },
    /* Group 112 seg 1: scattered 7 offsets */
    {
        .base_addr = 0x20000U,
        .count = 7U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_112,
    },
    /* Group 113 seg 0: sequential 1 offsets from 0x7 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x7U,
    },
    /* Group 114 seg 0: sequential 1 offsets from 0x7 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x7U,
    },
    /* Group 115 seg 0: sequential 1 offsets from 0x7 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x7U,
    },
    /* Group 116 seg 0: sequential 1 offsets from 0x7 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x7U,
    },
    /* Group 117 seg 0: sequential 8 offsets from 0x8F0 */
    {
        .base_addr = 0x90000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x8F0U,
    },
    /* Group 118 seg 0: sequential 448 offsets from 0x8 */
    {
        .base_addr = 0x41000U,
        .count = 448U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x8U,
    },
    /* Group 119 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x20000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_119,
    },
    /* Group 120 seg 0: sequential 1 offsets from 0x57 */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x57U,
    },
    /* Group 121 seg 0: sequential 1 offsets from 0x57 */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x57U,
    },
    /* Group 122 seg 0: sequential 1 offsets from 0x57 */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x57U,
    },
    /* Group 123 seg 0: sequential 1 offsets from 0x57 */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x57U,
    },
    /* Group 124 seg 0: sequential 1 offsets from 0xF */
    {
        .base_addr = 0x10000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xFU,
    },
    /* Group 125 seg 0: sequential 1 offsets from 0xF */
    {
        .base_addr = 0x11000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xFU,
    },
    /* Group 126 seg 0: sequential 1 offsets from 0xF */
    {
        .base_addr = 0x12000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xFU,
    },
    /* Group 127 seg 0: sequential 1 offsets from 0xF */
    {
        .base_addr = 0x13000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xFU,
    },
    /* Group 128 seg 0: scattered 7 offsets */
    {
        .base_addr = 0x90000U,
        .count = 7U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_128,
    },
    /* Group 129 seg 0: sequential 1 offsets from 0x72 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x72U,
    },
    /* Group 130 seg 0: sequential 1 offsets from 0x80E */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x80EU,
    },
    /* Group 131 seg 0: sequential 1 offsets from 0x73 */
    {
        .base_addr = 0x20000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x73U,
    },
    /* Group 132 seg 0: sequential 1 offsets from 0x80F */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x80FU,
    },
    /* Group 133 seg 0: sequential 8 offsets from 0x0 */
    {
        .base_addr = 0x41000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x0U,
    },
    /* Group 133 seg 1: sequential 2256 offsets from 0x388 */
    {
        .base_addr = 0x41000U,
        .count = 2256U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x388U,
    },
    /* Group 134 seg 0: sequential 1248 offsets from 0x2E */
    {
        .base_addr = 0x90000U,
        .count = 1248U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x2EU,
    },
    /* Group 135 seg 0: sequential 1 offsets from 0xE7 */
    {
        .base_addr = 0xD0000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xE7U,
    },
    /* Group 136 seg 0: scattered 15 offsets */
    {
        .base_addr = 0x90000U,
        .count = 15U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_136,
    },
    /* Group 137 seg 0: scattered 161 offsets */
    {
        .base_addr = 0x20000U,
        .count = 161U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_137,
    },
    /* Group 138 seg 0: scattered 6 offsets */
    {
        .base_addr = 0xC0000U,
        .count = 6U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_138,
    },
    /* Group 139 seg 0: scattered 35 offsets */
    {
        .base_addr = 0x90000U,
        .count = 35U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_139,
    },
    /* Group 140 seg 0: sequential 3 offsets from 0xF0 */
    {
        .base_addr = 0x20000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xF0U,
    },
    /* Group 141 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x10000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_141,
    },
    /* Group 142 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x11000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_141,
    },
    /* Group 143 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x12000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_141,
    },
    /* Group 144 seg 0: scattered 5 offsets */
    {
        .base_addr = 0x13000U,
        .count = 5U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_141,
    },
    /* Group 145 seg 0: sequential 8 offsets from 0x24 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x24U,
    },
    /* Group 145 seg 1: sequential 8 offsets from 0x124 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x124U,
    },
    /* Group 145 seg 2: sequential 8 offsets from 0x224 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x224U,
    },
    /* Group 145 seg 3: sequential 8 offsets from 0x324 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x324U,
    },
    /* Group 145 seg 4: sequential 8 offsets from 0x424 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x424U,
    },
    /* Group 145 seg 5: sequential 8 offsets from 0x524 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x524U,
    },
    /* Group 145 seg 6: sequential 8 offsets from 0x624 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x624U,
    },
    /* Group 145 seg 7: sequential 8 offsets from 0x724 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x724U,
    },
    /* Group 145 seg 8: sequential 8 offsets from 0x824 */
    {
        .base_addr = 0x70000U,
        .count = 8U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x824U,
    },
    /* Group 145 seg 9: sequential 1 offsets from 0x65 */
    {
        .base_addr = 0x70000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x65U,
    },
    /* Group 146 seg 0: scattered 2 offsets */
    {
        .base_addr = 0x20000U,
        .count = 2U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_146,
    },
    /* Group 147 seg 0: sequential 1 offsets from 0x910 */
    {
        .base_addr = 0x90000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0x910U,
    },
    /* Group 148 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x20000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_148,
    },
    /* Group 149 seg 0: scattered 12 offsets */
    {
        .base_addr = 0x10000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_149,
    },
    /* Group 150 seg 0: scattered 12 offsets */
    {
        .base_addr = 0x11000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_149,
    },
    /* Group 151 seg 0: scattered 12 offsets */
    {
        .base_addr = 0x12000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_149,
    },
    /* Group 152 seg 0: scattered 12 offsets */
    {
        .base_addr = 0x13000U,
        .count = 12U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_149,
    },
    /* Group 153 seg 0: sequential 1 offsets from 0xA7 */
    {
        .base_addr = 0x30000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA7U,
    },
    /* Group 154 seg 0: sequential 1 offsets from 0xA7 */
    {
        .base_addr = 0x31000U,
        .count = 1U,
        .type = DDRPHY_GROUP_SEQUENTIAL,
        .start_offset = 0xA7U,
    },
    /* Group 155 seg 0: scattered 15 offsets */
    {
        .base_addr = 0x30000U,
        .count = 15U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_155,
    },
    /* Group 156 seg 0: scattered 15 offsets */
    {
        .base_addr = 0x31000U,
        .count = 15U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_155,
    },
    /* Group 157 seg 0: scattered 208 offsets */
    {
        .base_addr = 0x10000U,
        .count = 208U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_157,
    },
    /* Group 158 seg 0: scattered 208 offsets */
    {
        .base_addr = 0x11000U,
        .count = 208U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_157,
    },
    /* Group 159 seg 0: scattered 208 offsets */
    {
        .base_addr = 0x12000U,
        .count = 208U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_157,
    },
    /* Group 160 seg 0: scattered 208 offsets */
    {
        .base_addr = 0x13000U,
        .count = 208U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_157,
    },
    /* Group 161 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x90000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_161,
    },
    /* Group 162 seg 0: scattered 3 offsets */
    {
        .base_addr = 0x20000U,
        .count = 3U,
        .type = DDRPHY_GROUP_SCATTERED,
        .offsets = ddrphy_offsets_group_162,
    },
};

static uint32_t access_lpddr5_phy_param(uint32_t ddrc_base, uint16_t* phy_param, bool is_read)
{
    int i, j, k;
    uint32_t reg_base_addr, reg_addr;
    unsigned long dphy_base = ddrc_base + 0x800000;
    volatile uint32_t* phy_reg = (uint32_t*)(size_t)dphy_base;
    const ddrphy_reg_group_t* reg_group;

    for (i = 0, k = 0; i < ARRAY_SIZE(ddrphy_reg_groups); i++) {
        reg_group = &ddrphy_reg_groups[i];

        if (DDRPHY_GROUP_SEQUENTIAL == reg_group->type) {
            reg_base_addr = reg_group->base_addr + reg_group->start_offset;
        } else {
            reg_base_addr = reg_group->base_addr;
        }

        for (j = 0; j < reg_group->count; j++, k++) {
            // Process each register in the group
            if (DDRPHY_GROUP_SEQUENTIAL == reg_group->type) {
                reg_addr = reg_base_addr + j;
            } else {
                reg_addr = reg_base_addr + reg_group->offsets[j];
            }

            if (is_read)
                phy_param[k] = phy_reg[reg_addr];
            else
                phy_reg[reg_addr] = phy_param[k];
        }
    }

    pr_info("Processed %d PHY parameters\n", k);
    return k;
}

/*
 * 状态轮询. 风格与 out/ddr_init.c 一致：不带超时, 由调用者保证对应时钟在跑.
 * 每一笔 sw_done=1 之后都要等 sw_done_ack, 这是准动态写的提交握手；shadow 日志
 * 只记录写不记录轮询, 所以文档表格里看不到这些等待.
 *
 * 例外是 dfi_init_complete：它等的是 PHY 侧的应答, PHY 没进 mission mode 就永远
 * 不会回, 死循环在串口上没有任何线索. 给一个足够宽的上限, 超时打一条带现场值
 * 的错误再继续, 便于定位.
 */
#define DDRC_DFI_POLL_MAX (0x100000U)

static void ddrc_poll_sw_done(volatile uint32_t* ddrc_reg)
{
    // SWSTAT.sw_done_ack == 1
    while ((ddrc_reg[0x00010c84 / 4] & 0x00000001) != 0x00000001)
        ;
}

static void ddrc_poll_selfref_type(volatile uint32_t* ddrc_reg, uint32_t type)
{
    // STAT.selfref_type == type
    while (((ddrc_reg[0x00010014 / 4] >> 4) & 0x00000003) != (type & 0x00000003))
        ;
}

static void ddrc_poll_operating_mode(volatile uint32_t* ddrc_reg, uint32_t mode)
{
    // STAT.operating_mode == mode
    while ((ddrc_reg[0x00010014 / 4] & 0x00000003) != (mode & 0x00000003))
        ;
}

static void ddrc_poll_dfi_init_complete(volatile uint32_t* ddrc_reg, uint32_t value)
{
    uint32_t count = DDRC_DFI_POLL_MAX;

    // DFISTAT.dfi_init_complete == value
    while ((ddrc_reg[0x00010514 / 4] & 0x00000001) != (value & 0x00000001)) {
        if (0 == --count) {
            pr_err("%s: timeout, DFISTAT=0x%08x expect dfi_init_complete=%u, "
                   "DFIMISC=0x%08x PWRCTL=0x%08x STAT=0x%08x\n",
                __func__, ddrc_reg[0x00010514 / 4], value & 1,
                ddrc_reg[0x00010510 / 4], ddrc_reg[0x00010180 / 4],
                ddrc_reg[0x00010014 / 4]);
            return;
        }
    }
}

static void ddrc_poll_mr_idle(volatile uint32_t* ddrc_reg)
{
    // MRSTAT.mr_wr_busy == 0
    while ((ddrc_reg[0x00010090 / 4] & 0x00000001) != 0x00000000)
        ;
}

/* 每个控制器一份快照, 按基址区分 */
static uint8_t ddrc_index(uint32_t ddrc_base)
{
    return (ddrc_base == DDR_CTRL_REG_BASE) ? 0 : 1;
}

/*
 * 快照. MicroContMuxSel=0 放开内部 CSR, UcclkHclkEnables=3 开满时钟, 读 ZQ
 * 校准码和 5675 笔 CSR, 最后把 PHY 放回 mission mode（关时钟, 隔离 CSR）.
 */
static void phy_csr_save(uint32_t ddrc_base, uint16_t* dst,
    uint16_t* zq_pu, uint16_t* zq_pd)
{
    volatile uint32_t* phy_reg = (volatile uint32_t*)(uintptr_t)(ddrc_base + LPDDR5_PHY_BASE_OFFSET);

    phy_reg[0xd0000] = 0x0000; // MicroContMuxSel, 放开内部 CSR 访问
    phy_reg[0xc0080] = 0x0003; // UcclkHclkEnables, HclkEn | UcclkEn

    *zq_pu = (uint16_t)phy_reg[0x20321]; // ZQCalCodePU, 退出前导要用
    *zq_pd = (uint16_t)phy_reg[0x20322]; // ZQCalCodePD

    access_lpddr5_phy_param(ddrc_base, dst, true);

    phy_reg[0xc0080] = 0x0000; // 关 Ucclk / Hclk
    phy_reg[0xd0000] = 0x0001; // MicroContMuxSel, 隔离内部 CSR
}

/*
 * 重放. 前导 7 笔固定值 + 5675 笔快照, 收尾把 MicroContMuxSel 归 0
 * （vendor 侧这一笔在 post_phyinit 末尾）.
 */
static void phy_csr_restore(uint32_t ddrc_base, uint16_t* src,
    uint16_t zq_pu, uint16_t zq_pd)
{
    volatile uint32_t* phy_reg = (volatile uint32_t*)(uintptr_t)(ddrc_base + LPDDR5_PHY_BASE_OFFSET);

    phy_reg[0xd0000] = 0x0000; // MicroContMuxSel
    phy_reg[0xc0080] = 0x0003; // UcclkHclkEnables, HclkEn | UcclkEn

    /* ZQ 码回灌：0x326/0x327 高 8 位是码值, bit0 是 override 使能 */
    phy_reg[0x20310] = 0x0001; // ZCalReset, 压住阻抗校准 FSM 到 idle
    phy_reg[0x20326] = ((uint32_t)zq_pu << 8) | 0x0001; // ZQCalCodeOvrPU
    phy_reg[0x20327] = ((uint32_t)zq_pd << 8) | 0x0001; // ZQCalCodeOvrPD

    access_lpddr5_phy_param(ddrc_base, src, false);

    /*
     * 快照重放会把 0x20310/0x20311 写回进入时的值（这两笔在 group 96 里）,
     * 所以 ZCalReset 要在这里再压一次, ZQUpdate 也必须放到重放之后脉冲.
     * databook p.930：码值要 0->1 脉冲 ZQUpdate 才会送到 IO slice,
     * 少了这一笔, override 只改了 PHY 内部影子, DQ 驱动强度仍是复位值.
     */
    phy_reg[0x20310] = 0x00000001; // ZCalReset=1, 重放后再压住 FSM
    phy_reg[0x20311] = 0x00000000; // ZCalRun=0
    phy_reg[0x20320] = 0x00000000; // ZQUpdate=0
    phy_reg[0x20320] = 0x00000001; // ZQUpdate=1, 把 ZQ 码推给 IO
    phy_reg[0x20320] = 0x00000000; // ZQUpdate=0

    /* 进 mission mode：先关时钟, 再隔离内部 CSR */
    phy_reg[0xc0080] = 0x00000000; // UcclkHclkEnables=0
    phy_reg[0xd0000] = 0x00000001; // MicroContMuxSel=1, 隔离内部 CSR
}

/*
 * 静态地址配置：SARBASE0-3 / SARSIZE0-3 / ADDRMAP1,3-12, 共 19 个.
 * 它们由容量, 位宽, rank 数, bank group 划分决定, 写死等于把驱动绑在某个
 * 料号上；进入前读出来, 退出后原样写回, 与料号无关.
 * 这些是控制器的静态配置寄存器, 随时可读, 不需要停流量或握手.
 */
#define LPDDR5_STATIC_CFG_COUNT (19)

static uint32_t static_cfg_saved[2][LPDDR5_STATIC_CFG_COUNT];

/*
 * Rate-dependent timing registers.
 *
 * The values the part trains to depend on the data rate (measured: 4800 and
 * 6400 differ in all four).  They are DDRC registers, so the PHY CSR snapshot
 * does not cover them, and hardcoding the 6400 values broke retention at every
 * other rate.  Captured at suspend, written back on resume.
 */
#define LPDDR5_TIMING_CFG_COUNT (9)
/*
 * Byte offsets of the DDRC registers whose values depend on the trained
 * configuration rather than on the reset defaults.
 */
static uint32_t timing_cfg_offset[LPDDR5_TIMING_CFG_COUNT] = {
    0x0d04U, /* RANKTMG0 */
    0x0d08U, /* RANKTMG1 */
    0x0060U, /* DRAMSET1TMG24 */
    0x0024U, /* DRAMSET1TMG9 */
    /*
     * Refresh timing.  initialize_ctrl_regs() writes hardcoded defaults to
     * 0x00600/0x00604/0x00608, so without capturing them here every resume
     * silently threw the optimised values away: the read bandwidth dropped
     * from 37213 to 34426 MB/s after the first suspend/resume and stayed
     * there.
     *
     * These are also rate dependent, so a per-rate constant would have the
     * same portability problem the four above had.
     */
    0x0600U, /* RFSHSET1TMG0 */
    0x0604U, /* RFSHSET1TMG1 */
    0x0608U, /* RFSHSET1TMG2 */
    0x060cU, /* RFSHSET1TMG3 */
    /*
     * RFSHMOD0 selects per-bank refresh (per_bank_refresh=1).  The resume
     * path writes 0 here, i.e. all-bank refresh, and nothing else restored
     * it: measured 0x00000361 before the first suspend and 0x00000000 from
     * the second round on, 37238 -> 35663 MB/s.
     */
    0x10200U, /* RFSHMOD0 */
};
static uint32_t timing_cfg_saved[2][LPDDR5_TIMING_CFG_COUNT];

/*
 * 退出段 2：静态寄存器重编（134 笔）. 控制器在 suspend 期间掉电, 这些
 * 寄存器回到复位值, 按 defconfig + 料号表重新算出来写回.
 * 文档 4.3 表末尾那 19 笔 SAR / ADDRMAP 不在这里写死, 改由
 * static_cfg_restore() 用进入前的快照回填, 紧接在本函数之后.
 */
static void initialize_ctrl_regs(uint32_t ddrc_base)
{
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;

    ddrc_reg[0x00010000 / 4] = 0x03080008; // MSTR0
    ddrc_reg[0x00010008 / 4] = 0x00000000; // MSTR2
    ddrc_reg[0x00010510 / 4] = 0x00010005; // DFIMISC
    ddrc_reg[0x00010518 / 4] = 0x70000000; // DFIPHYMSTR
    ddrc_reg[0x00010208 / 4] = 0x00000001; // RFSHCTL0
    ddrc_reg[0x00010200 / 4] = 0x00000000; // RFSHMOD0
    ddrc_reg[0x00010280 / 4] = 0x00000000; // ZQCTL0
    ddrc_reg[0x00010220 / 4] = 0x0a000100; // RFMMOD0
    ddrc_reg[0x00010224 / 4] = 0x00000000; // RFMMOD1
    ddrc_reg[0x00010288 / 4] = 0x00000000; // ZQCTL2
    ddrc_reg[0x00010380 / 4] = 0x80012014; // SCHED0
    ddrc_reg[0x00010100 / 4] = 0x00000020; // DERATECTL0
    ddrc_reg[0x00010104 / 4] = 0x0000000f; // DERATECTL1
    ddrc_reg[0x00010108 / 4] = 0x0000000f; // DERATECTL2
    ddrc_reg[0x00010118 / 4] = 0x00000000; // DERATECTL6
    ddrc_reg[0x00010c90 / 4] = 0x0000000f; // RANKCTL
    ddrc_reg[0x00010b80 / 4] = 0x00000000; // OPCTRL0
    ddrc_reg[0x00010300 / 4] = 0x00400040; // DQSOSCRUNTIME
    ddrc_reg[0x00010384 / 4] = 0x00002000; // SCHED1
    ddrc_reg[0x0001038c / 4] = 0x04040208; // SCHED3
    ddrc_reg[0x00010390 / 4] = 0x08400810; // SCHED4
    ddrc_reg[0x00010500 / 4] = 0x00100000; // DFILPCFG0
    ddrc_reg[0x00010508 / 4] = 0xc0000000; // DFIUPD0
    ddrc_reg[0x00010ca0 / 4] = 0x00000000; // DATACTL0
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010f00 / 4] = 0x80008200; // PPT2CTRL0
    ddrc_reg[0x00010580 / 4] = 0x00110011; // POISONCFG
    ddrc_reg[0x00010ca4 / 4] = 0x00000000; // SWCTLSTATIC
    ddrc_reg[0x00010308 / 4] = 0x00000000; // DQSOSCCFG0
    ddrc_reg[0x0001018c / 4] = 0x0000003f; // CLKGATECTL
    ddrc_reg[0x00010184 / 4] = 0x00000003; // HWLPCTL
    ddrc_reg[0x00010114 / 4] = 0x00000001; // DERATECTL5
    ddrc_reg[0x00010128 / 4] = 0x00000000; // DERATEDBGCTL
    ddrc_reg[0x00010c94 / 4] = 0x00000001; // DBICTL
    ddrc_reg[0x00010b84 / 4] = 0x00000003; // OPCTRL1
    ddrc_reg[0x00010180 / 4] = 0x00000811; // PWRCTL
    ddrc_reg[0x00010d00 / 4] = 0xc0020002; // INITTMG0
    ddrc_reg[0x00010010 / 4] = 0x00000100; // MSTR4
    ddrc_reg[0x00010084 / 4] = 0x00000000; // MRCTRL1
    ddrc_reg[0x00010284 / 4] = 0x00000000; // ZQCTL1
    ddrc_reg[0x00010b8c / 4] = 0x00000000; // OPCTRLCMD
    ddrc_reg[0x00010b98 / 4] = 0x00000000; // OPREFCTRL0
    ddrc_reg[0x000005a8 / 4] = 0x71a4000d; // DFIUPDTMG0
    ddrc_reg[0x000005a0 / 4] = 0x00000000; // DFILPTMG0
    ddrc_reg[0x000005a4 / 4] = 0x00000300; // DFILPTMG1
    ddrc_reg[0x000005b0 / 4] = 0x00000004; // DFIMSGTMG0
    ddrc_reg[0x00000d00 / 4] = 0x00000001; // TMGCFG
    ddrc_reg[0x000005b4 / 4] = 0xe000012c; // DFIUPDTMG2
    ddrc_reg[0x00000000 / 4] = 0x29103622; // DRAMSET1TMG0
    ddrc_reg[0x00000004 / 4] = 0x00100630; // DRAMSET1TMG1
    ddrc_reg[0x00000008 / 4] = 0x09121219; // DRAMSET1TMG2
    ddrc_reg[0x0000000c / 4] = 0x000c2230; // DRAMSET1TMG3
    ddrc_reg[0x00000010 / 4] = 0x0f04040f; // DRAMSET1TMG4
    ddrc_reg[0x00000014 / 4] = 0x02040c09; // DRAMSET1TMG5
    ddrc_reg[0x00000018 / 4] = 0x00000012; // DRAMSET1TMG6
    ddrc_reg[0x0000001c / 4] = 0x00c90003; // DRAMSET1TMG7
    ddrc_reg[0x00000024 / 4] = 0x00020412; // DRAMSET1TMG9
    ddrc_reg[0x00000030 / 4] = 0x00030000; // DRAMSET1TMG12
    ddrc_reg[0x00000034 / 4] = 0x0c100002; // DRAMSET1TMG13
    ddrc_reg[0x00000038 / 4] = 0x002000e6; // DRAMSET1TMG14
    ddrc_reg[0x00000060 / 4] = 0x0010170e; // DRAMSET1TMG24
    ddrc_reg[0x00000064 / 4] = 0x00002906; // DRAMSET1TMG25
    ddrc_reg[0x00000078 / 4] = 0x001a1419; // DRAMSET1TMG30
    ddrc_reg[0x00000080 / 4] = 0x00030408; // DRAMSET1TMG32
    ddrc_reg[0x00000600 / 4] = 0x02100061; // RFSHSET1TMG0
    ddrc_reg[0x00000604 / 4] = 0x00e000e0; // RFSHSET1TMG1
    ddrc_reg[0x00000608 / 4] = 0x06480000; // RFSHSET1TMG2
    ddrc_reg[0x0000060c / 4] = 0x10000000; // RFSHSET1TMG3
    ddrc_reg[0x00000610 / 4] = 0x00000000; // RFSHSET1TMG4
    ddrc_reg[0x00000800 / 4] = 0x001804d7; // ZQSET1TMG0
    ddrc_reg[0x00000804 / 4] = 0x02800100; // ZQSET1TMG1
    ddrc_reg[0x00000d0c / 4] = 0x00400010; // PWRTMG
    ddrc_reg[0x00000c84 / 4] = 0x0f00007f; // PERFLPR1
    ddrc_reg[0x00000b80 / 4] = 0x00000000; // HWLPTMG0
    ddrc_reg[0x00000b04 / 4] = 0x1024100a; // DERATEVAL0
    ddrc_reg[0x00000b08 / 4] = 0x00000033; // DERATEVAL1
    ddrc_reg[0x00000b00 / 4] = 0x00800000; // DERATEINT
    ddrc_reg[0x00000d04 / 4] = 0x00000e12; // RANKTMG0
    ddrc_reg[0x00000580 / 4] = 0x0343021f; // DFITMG0
    ddrc_reg[0x00000584 / 4] = 0x00080303; // DFITMG1
    ddrc_reg[0x00000588 / 4] = 0x0018431f; // DFITMG2
    ddrc_reg[0x00000590 / 4] = 0x1c0c0403; // DFITMG4
    ddrc_reg[0x00000594 / 4] = 0x0410000f; // DFITMG5
    ddrc_reg[0x00000500 / 4] = 0x00000000; // INITMR0
    ddrc_reg[0x00000504 / 4] = 0x00000000; // INITMR1
    ddrc_reg[0x00000508 / 4] = 0x00000000; // INITMR2
    ddrc_reg[0x0000050c / 4] = 0x00000000; // INITMR3
    ddrc_reg[0x0000005c / 4] = 0x009d0009; // DRAMSET1TMG23
    ddrc_reg[0x00000c00 / 4] = 0x00000000; // SCHEDTMG0
    ddrc_reg[0x000005ac / 4] = 0x00010001; // DFIUPDTMG1
    ddrc_reg[0x000005b8 / 4] = 0x12c00147; // DFIUPDTMG3
    ddrc_reg[0x00000a80 / 4] = 0x00000070; // DQSOSCCTL0
    ddrc_reg[0x00000d08 / 4] = 0x0000160a; // RANKTMG1
    ddrc_reg[0x00000c80 / 4] = 0x0f000001; // PERFHPR1
    ddrc_reg[0x00000c88 / 4] = 0x0f00007f; // PERFWR1
    ddrc_reg[0x00000650 / 4] = 0x00000098; // RFMSET1TMG0
    ddrc_reg[0x00000d30 / 4] = 0x002faf09; // DDR4PPRTMG0
    ddrc_reg[0x00000d34 / 4] = 0x180009c5; // DDR4PPRTMG1
    ddrc_reg[0x00020000 / 4] = 0x00000000; // PCCFG
    ddrc_reg[0x00020004 / 4] = 0x0000501f; // PCFGR
    ddrc_reg[0x00021004 / 4] = 0x0000501f; // PCFGR
    ddrc_reg[0x00022004 / 4] = 0x0000501f; // PCFGR
    ddrc_reg[0x00023004 / 4] = 0x0000501f; // PCFGR
    ddrc_reg[0x00024004 / 4] = 0x0000501f; // PCFGR
    ddrc_reg[0x00020008 / 4] = 0x0000501f; // PCFGW
    ddrc_reg[0x00021008 / 4] = 0x0000501f; // PCFGW
    ddrc_reg[0x00022008 / 4] = 0x0000501f; // PCFGW
    ddrc_reg[0x00023008 / 4] = 0x0000501f; // PCFGW
    ddrc_reg[0x00024008 / 4] = 0x0000501f; // PCFGW
    ddrc_reg[0x00020090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00021090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00022090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00023090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00024090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00020094 / 4] = 0x00000000; // PCFGQOS0
    ddrc_reg[0x00021094 / 4] = 0x00000000; // PCFGQOS0
    ddrc_reg[0x00022094 / 4] = 0x00000000; // PCFGQOS0
    ddrc_reg[0x00023094 / 4] = 0x00000000; // PCFGQOS0
    ddrc_reg[0x00024094 / 4] = 0x00000000; // PCFGQOS0
    ddrc_reg[0x00020098 / 4] = 0x00000000; // PCFGQOS1
    ddrc_reg[0x00021098 / 4] = 0x00000000; // PCFGQOS1
    ddrc_reg[0x00022098 / 4] = 0x00000000; // PCFGQOS1
    ddrc_reg[0x00023098 / 4] = 0x00000000; // PCFGQOS1
    ddrc_reg[0x00024098 / 4] = 0x00000000; // PCFGQOS1
    ddrc_reg[0x0002009c / 4] = 0x00000e00; // PCFGWQOS0
    ddrc_reg[0x0002109c / 4] = 0x00000e00; // PCFGWQOS0
    ddrc_reg[0x0002209c / 4] = 0x00000e00; // PCFGWQOS0
    ddrc_reg[0x0002309c / 4] = 0x00000e00; // PCFGWQOS0
    ddrc_reg[0x0002409c / 4] = 0x00000e00; // PCFGWQOS0
    ddrc_reg[0x000200a0 / 4] = 0x00000000; // PCFGWQOS1
    ddrc_reg[0x000210a0 / 4] = 0x00000000; // PCFGWQOS1
    ddrc_reg[0x000220a0 / 4] = 0x00000000; // PCFGWQOS1
    ddrc_reg[0x000230a0 / 4] = 0x00000000; // PCFGWQOS1
    ddrc_reg[0x000240a0 / 4] = 0x00000000; // PCFGWQOS1
}

/*
 * 退出段 3 前半（18 笔, PHY 重放之前）：OPCTRL1.dis_hif=1, DFIMISC 关
 * init_complete_en, 关 powerdown 与自动刷新, 关自动 ZQ, 关 DQSOSC / derate.
 * 全程停在自刷新, PHY 恢复期间控制器不碰 DRAM.
 */
static void exit_pre_phy(uint32_t ddrc_base)
{
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;

    ddrc_reg[0x00010b84 / 4] = 0x00000002; // OPCTRL1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00010004; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010180 / 4] = 0x00000800; // PWRCTL
    ddrc_reg[0x00010208 / 4] = 0x00000001; // RFSHCTL0
    ddrc_reg[0x00010280 / 4] = 0x80000000; // ZQCTL0
    ddrc_reg[0x000005b4 / 4] = 0xc000012c; // DFIUPDTMG2
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010288 / 4] = 0x00000001; // ZQCTL2
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00010014; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    /* One assertion of each is enough: the second identical pair was dead. */
    ddrc_reg[0x00000a80 / 4] = 0x00000070; // DQSOSCCTL0
    ddrc_reg[0x00010100 / 4] = 0x00000020; // DERATECTL0
}

/*
 * 退出段 3 后半（19 笔, PHY 重放之后）：apply_training 回写 latency, DFI
 * 初始化, 退出自刷新, MR28 恢复 ZQ 校准, 放行流量.
 *
 * 其中 4 笔 latency 寄存器（RANKTMG0 / RANKTMG1 / DRAMSET1TMG24 /
 * DRAMSET1TMG9）在 vendor 流程里由 apply_training 读 14 个 CDD 后按 tCK 增量
 * 改写；这里写的是 CDD 全 0 时的基线值. 真机 CDD 非 0 时需要补上增量,
 * 否则跨 rank / 跨 bank group 的时序余量不足.
 */
static void exit_post_phy(uint32_t ddrc_base)
{
    uint8_t idx = ddrc_index(ddrc_base);
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;
    unsigned int i;

    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    /*
     * Restore the timing values captured at suspend rather than the 6400
     * constants.  At 4800 the part trains to different values in all four and
     * replaying the 6400 ones left the array unreadable.
     */
    for (i = 0; i < LPDDR5_TIMING_CFG_COUNT; i++)
        ddrc_reg[timing_cfg_offset[i] / 4] = timing_cfg_saved[idx][i];
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00010034; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_poll_dfi_init_complete(ddrc_reg, 1); // 等 PHY 报 DFISTAT.dfi_init_complete=1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00010015; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    /* Leave self-refresh.  PWRCTL was written twice with the same value. */
    ddrc_reg[0x00010180 / 4] = 0x00000000; // PWRCTL
    ddrc_reg[0x00010208 / 4] = 0x00000000; // RFSHCTL0
    ddrc_poll_selfref_type(ddrc_reg, 0);
    ddrc_poll_operating_mode(ddrc_reg, 1); // 等 STAT.operating_mode == 2'b01（normal）
    ddrc_poll_mr_idle(ddrc_reg); // MR28 恢复前等 MRSTAT.mr_wr_busy 清零
    ddrc_reg[0x00010080 / 4] = 0x00000030; // MRCTRL0
    ddrc_reg[0x00010084 / 4] = 0x00001c00; // MRCTRL1
    ddrc_reg[0x00010080 / 4] = 0x80000030; // MRCTRL0
    ddrc_poll_mr_idle(ddrc_reg); // MR28 写入完成
    ddrc_reg[0x00010b84 / 4] = 0x00000000; // OPCTRL1

    /*
     * 最后放行 5 个 AXI 端口. 进入前 PCTRL 被清零, initialize_ctrl_regs 里又
     * 写了一遍 0, 如果不在这里打开, CPU 一跳到 DDR 地址空间就没有 slave 应答,
     * 表现为总线挂死.
     */
    ddrc_reg[0x00020090 / 4] |= 0x00000001; // PCTRL
    ddrc_reg[0x00021090 / 4] |= 0x00000001; // PCTRL
    ddrc_reg[0x00022090 / 4] |= 0x00000001; // PCTRL
    ddrc_reg[0x00023090 / 4] |= 0x00000001; // PCTRL
    ddrc_reg[0x00024090 / 4] |= 0x00000001; // PCTRL

    ddrc_reg[0x00010510 / 4] = dfimisc_saved[idx];

    /*
     * DFIUPD0 / ZQCTL0 / ZQCTL2 / PWRCTL 必须按字段读-改-写,
     * 与 k3_standalone 的 k3_cinit_restore() 一致.
     *
     * 写绝对值只在「其余每一位恰好等于那个常数」时才安全.
     * 实测训练后 PWRCTL = 0x10 (selfref_en=0), 而原来这里写绝对值 0x11,
     * 凭空把 selfref_en 打开, 两个状态只差这一位.
     * 该位被打开后, 控制器会在主机流量间隙里进入自刷新,
     * 大批量读写期间恰好落在该窗口, 数据就会错
     * (memtester 从 pass 变成失败). 按字段恢复后该现象消失。
     *
     * 掩码取自 k3_cinit_regs.h:
     *   DFIUPD0.dis_auto_ctrlupd=bit0, dis_auto_ctrlupd_srx=bit1
     *   ZQCTL0.dis_auto_zq=bit28
     *   ZQCTL2.dis_srx_zqcl=bit0
     *   PWRCTL.powerdown_en=bit4, selfref_en=bit0
     */
    {
        uint32_t v;

        v = ddrc_reg[0x00010508 / 4]; /* DFIUPD0 */
        v &= ~((1u << 0) | (1u << 1));
        ddrc_reg[0x00010508 / 4] = v;

        v = ddrc_reg[0x00010280 / 4]; /* ZQCTL0 */
        v &= ~(1u << 28);
        ddrc_reg[0x00010280 / 4] = v;

        v = ddrc_reg[0x00010288 / 4]; /* ZQCTL2 */
        v &= ~(1u << 0);
        ddrc_reg[0x00010288 / 4] = v;

        /*
         * PWRCTL: 以训练态为基础, 只强制打开 powerdown_en.
         * 不写死 selfref_en=0: 本板训练态恰好是 0,
         * 但那是训练结果而非契约.
         */
        v = pwrctl_saved[idx];
        v |= (1u << 4);
        ddrc_reg[0x00010180 / 4] = v;
    }

    /*
     * PWRCTL 必须在上面 5 个 PCTRL 放行之后写.
     * 若在端口打开前写 selfref_en, 没有主机事务压住,
     * 控制器会立刻退回自刷新 (STAT.operating_mode=3)
     */
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
}

/* SARBASE0-3 / SARSIZE0-3 / ADDRMAP1,3-12 共 19 个静态地址配置 */
static const uint32_t static_cfg_offset[LPDDR5_STATIC_CFG_COUNT] = {
    0x000200c0U,
    0x000200c4U,
    0x000200c8U,
    0x000200ccU,
    0x000200d0U,
    0x000200d4U,
    0x000200d8U,
    0x000200dcU,
    0x00030004U,
    0x0003000cU,
    0x00030010U,
    0x00030014U,
    0x00030018U,
    0x0003001cU,
    0x00030020U,
    0x00030024U,
    0x00030028U,
    0x0003002cU,
    0x00030030U,
};

static void static_cfg_save(uint32_t ddrc_base, uint32_t* dst)
{
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;
    unsigned int i;

    for (i = 0; i < LPDDR5_STATIC_CFG_COUNT; i++)
        dst[i] = ddrc_reg[static_cfg_offset[i] / 4];
}

static void static_cfg_restore(uint32_t ddrc_base, const uint32_t* src)
{
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;
    unsigned int i;

    for (i = 0; i < LPDDR5_STATIC_CFG_COUNT; i++)
        ddrc_reg[static_cfg_offset[i] / 4] = src[i];
}

/*
 * 采集一次 PHY CSR 快照.
 *
 * 由 ddr_enter_suspend() 在进入保留模式之前调用:
 * 此时两个控制器仍在 mission mode, 端口未关,
 * DRAM 未进自刷新 —— 与训练结束时的条件相同.
 *
 */
static int lpddr5_csr_snapshot(uint32_t ddrc_base)
{
    uint8_t idx = ddrc_index(ddrc_base);

    phy_csr_valid[idx] = 0;

    phy_csr_save(ddrc_base, phy_csr_saved[idx],
        &zqcal_pu_saved[idx], &zqcal_pd_saved[idx]);

    /* ZQ 码合理性: 实测读到过 pu=0x1 / pd=0xff, 是明显的垃圾值 */
    if ((0x0001 == zqcal_pu_saved[idx]) || (0x00FF == zqcal_pd_saved[idx])) {
        pr_err("lp3: snapshot @0x%x rejected: zq pu=0x%x pd=0x%x\n",
            ddrc_base, zqcal_pu_saved[idx], zqcal_pd_saved[idx]);
        return -1;
    }

    phy_csr_valid[idx] = 1;
    return 0;
}

void lpddr5_enter_io_retention(uint32_t ddrc_base)
{
    uint32_t cfg_base = ddrc_base + 0x600000;
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;
    unsigned int i;
    volatile uint32_t* cfg_reg = (volatile uint32_t*)(size_t)cfg_base;
    uint8_t idx = ddrc_index(ddrc_base);

    /*
     * 静态地址配置先存. 放在最前面：这 19 个寄存器随时可读, 此时控制器
     * 完全正常, 读到的就是本次开机的真实配置（而不是文档里的基线常量）.
     */
    static_cfg_save(ddrc_base, static_cfg_saved[idx]);
    for (i = 0; i < LPDDR5_TIMING_CFG_COUNT; i++)
        timing_cfg_saved[idx][i] = ddrc_reg[timing_cfg_offset[i] / 4];
    dfimisc_saved[idx] = ddrc_reg[0x00010510 / 4];
    pwrctl_saved[idx] = ddrc_reg[0x00010180 / 4];

    ddrc_reg[0x00020090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00021090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00022090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00023090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00024090 / 4] = 0x00000000; // PCTRL
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010508 / 4] = 0xc0000000; // DFIUPD0
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010280 / 4] = 0x80000000; // ZQCTL0
    ddrc_reg[0x00010288 / 4] = 0x00000001; // ZQCTL2
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_poll_mr_idle(ddrc_reg); // MR28 写入前等 MRSTAT.mr_wr_busy 清零
    ddrc_reg[0x00010080 / 4] = 0x00000030; // MRCTRL0
    ddrc_reg[0x00010084 / 4] = 0x00001c02; // MRCTRL1
    ddrc_reg[0x00010080 / 4] = 0x80000030; // MRCTRL0
    ddrc_poll_mr_idle(ddrc_reg); // MR28 写入完成
    ddrc_reg[0x00010180 / 4] = 0x00000811; // PWRCTL
    ddrc_poll_selfref_type(ddrc_reg, 2); // 等 STAT.selfref_type == 2'b10

    /*
     * PHY 快照. 放在这里：端口已关断, 控制器已进自刷新, 主机不再有事务进来,
     * PHY 还在 mission mode, 内部时钟在跑, APB 读才安全且能返回有效值.
     * 再往后 DFI 握手就把 PHY 切进 retention 了, 那时读不可靠；再往前主机
     * 流量还在跑, 把 MicroContMuxSel 拉 0 会打断 PHY 微控制器.
     */
    /*
     * 复用训练结束时采的快照, 不在 suspend 现场读 5675 条.
     * 实测现场读会停在 tAC/tDBYTE 延迟类地址附近不再返回, 与是否写过
     * DDR 内存无关. 没有有效快照就明确拒绝, 不静默退回现场读.
     */
    if (!phy_csr_valid[idx]) {
        pr_err("lp3: @0x%x no valid CSR snapshot, refusing to suspend\n",
            ddrc_base);
        return;
    }

    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00011f15; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00011f14; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_reg[0x00010518 / 4] = 0x70000000; // DFIPHYMSTR
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00011f34; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_poll_dfi_init_complete(ddrc_reg, 0); // 等 DFISTAT.dfi_init_complete 降到 0
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00011f14; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1
    ddrc_poll_dfi_init_complete(ddrc_reg, 1); // 等 DFISTAT.dfi_init_complete 回到 1
    ddrc_reg[0x00010518 / 4] = 0x70000000; // DFIPHYMSTR
    ddrc_reg[0x00010c80 / 4] = 0x00000000; // SWCTL
    ddrc_reg[0x00010510 / 4] = 0x00011f14; // DFIMISC
    ddrc_reg[0x00010c80 / 4] = 0x00000001; // SWCTL
    ddrc_poll_sw_done(ddrc_reg); // 等 SWSTAT.sw_done_ack == 1

    /*
     * 设置 Reset 输入为 1, 使能 CKE 和 MEMRESET_L 引脚的数据保持功能
     * CFG_BASE = DDRC_BASE + 0x600000
     */
    cfg_reg[0x18 / 4] &= ~(1 << 1);

    /*
     * 设置 BP_PWROK 信号为 0, 进入 IO Retention 状态
     *
     * 两个控制器共享同一根 BP_PWROK, 进入时按 DDRC0 -> DDRC1 的顺序调用,
     * 所以只在最后一个（idx==1）翻引脚. 控制器 0 收尾时 PHY 已停在 Reset=1,
     * BP_PWROK 仍为高, 是之前的合法中间态；若提前拉低,
     * 控制器 1 的 PHY 会在 mission mode 中直接被拉闸.
     */
}

void lpddr5_exit_io_retention(uint32_t ddrc_base)
{
    // uint32_t rst_code = 22;
    uint32_t cfg_base = ddrc_base + 0x600000;
    volatile uint32_t* ddrc_reg = (volatile uint32_t*)(uintptr_t)ddrc_base;
    volatile uint32_t* cfg_reg = (volatile uint32_t*)(size_t)cfg_base;
    uint8_t idx = ddrc_index(ddrc_base);
    uint32_t retry;

    /*
     * 退出 IO Retention - 先设置 BP_PWROK 为 1, 再释放 Reset
     *
     * 两个控制器共享同一根 BP_PWROK, 退出时按 DDRC0 -> DDRC1 的顺序调用,
     * 所以抢在第一个（idx==0）翻引脚. databook 要求 BP_PWROK 必须在 Reset
     * 撤销之前有效, 控制器 0 是第一个释放 Reset 的, 只能在它这里拉高；
     * 控制器 1 进来时引脚已为高, 无需重复操作.
     */

    retry = 614000 * 5;
    while (--retry)
        asm volatile("nop");

    cfg_reg[0x18 / 4] |= (1 << 1); // Reset = 0

    /* 段 1：停在自刷新, 跳过 DRAM 初始化 */
    ddrc_reg[0x00010d00 / 4] = 0xc0020002; // INITTMG0
    ddrc_reg[0x00010208 / 4] = 0x00000001; // RFSHCTL0
    ddrc_reg[0x00010180 / 4] = 0x00000811; // PWRCTL

    initialize_ctrl_regs(ddrc_base);
    static_cfg_restore(ddrc_base, static_cfg_saved[idx]);
    exit_pre_phy(ddrc_base);

    phy_csr_restore(ddrc_base, phy_csr_saved[idx],
        zqcal_pu_saved[idx], zqcal_pd_saved[idx]);

    exit_post_phy(ddrc_base);
}

void ddr_enter_suspend(void)
{
    /*
     * PHY CSR 快照在这里采:
     * 两个控制器仍在 mission mode, 端口未关,
     * DRAM 未进自刷新.
     *
     * 若放到端口关闭、控制器进入自刷新之后,
     * 遍历会挂在 tAC -> tDBYTE 的延迟类地址上
     * (第 129~145 条之间).
     */
    if (0 != lpddr5_csr_snapshot(DDR_CTRL_REG_BASE))
        pr_err("lp3: CSR snapshot failed on controller 0\n");
    if (0 != lpddr5_csr_snapshot(DDR_CTRL1_REG_BASE))
        pr_err("lp3: CSR snapshot failed on controller 1\n");

    ddrc_poll_ports_idle((volatile uint32_t*)(uintptr_t)DDR_CTRL_REG_BASE);
    ddrc_poll_ports_idle((volatile uint32_t*)(uintptr_t)DDR_CTRL1_REG_BASE);

    lpddr5_enter_io_retention(DDR_CTRL_REG_BASE);
    lpddr5_enter_io_retention(DDR_CTRL1_REG_BASE);
}

void ddr_exit_suspend(void)
{
    lpddr5_exit_io_retention(DDR_CTRL_REG_BASE);

    /*
     * 两个控制器共用 DRAM 供电与 DFI 时钟域,
     * 一个还没退出自刷新就开始恢复另一个并不可靠.
     * 实测: 去掉这个间隔, resume 会偶发挂死
     * (6 轮中 2 次); 加上后消失.
     */
    udelay(2000);

    lpddr5_exit_io_retention(DDR_CTRL1_REG_BASE);
}
