/*
 * Copyright (c) 2026 The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * K230 GZIP decompression engine prototype.
 *
 * This test drives the Kendryte K230 GZIP decompression engine together with
 * the GSDMA channels that hand it input and take its output. It is a
 * self-contained prototype for the driver work on zephyrproject-rtos#125865
 * (GSDMA) and the mfcp task for the K230 GZIP driver: the register sequence
 * follows the QEMU machine model (hw/misc/k230_decomp_gzip.c,
 * hw/dma/k230_gsdma.c) and its qtest (tests/qtest/k230-decomp-gzip-test.c),
 * which in turn follows the vendor bootloader.
 *
 * The engine reads compressed data from SRAM ring slots and writes
 * decompressed data to SRAM ring slots. GSDMA channel 0 feeds the input ring
 * (DDR -> SRAM input slots, with the decompression control bit set) and GSDMA
 * channel 1 drains the output ring (SRAM output slots -> DDR). Both channels
 * run in handshake mode: the engine requests a block with a GPIO line and the
 * DMA controller moves one linked-list node per acknowledgement.
 *
 * Buffer addresses are hardcoded for the QEMU model; the eventual driver takes
 * them from devicetree (the K230 SRAM window is not used as Zephyr RAM, the
 * board keeps zephyr,sram on DDR).
 */

#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include "vectors.h"

#define K230_GSDMA_BASE 0x80800000U
#define K230_GZIP_BASE  0x80808000U
#define K230_SRAM_BASE  0x80200000U

/* The engine's SRAM ring is at the start of the 2 MiB SRAM window. */
#define K230_SRAM_OUT_BASE (K230_SRAM_BASE)
#define K230_SRAM_IN_BASE  (K230_SRAM_BASE + 0x80000U)
#define K230_BLOCK_SIZE    0x20000U

/* GSDMA registers. */
#define GSDMA_DMA_CH_EN    0x00U
#define GSDMA_DMA_INT_STAT 0x08U
#define GSDMA_CH_BASE      0x50U
#define GSDMA_CH_STRIDE    0x30U

#define GSDMA_CH_CTL       0x00U
#define GSDMA_CH_CFG       0x08U
#define GSDMA_CH_LLT_SADDR 0x10U

#define GSDMA_CTL_START       BIT(0)
#define GSDMA_CTL_STOP        BIT(1)
#define GSDMA_CH0_CFG_DECOMP  BIT(10)
#define GSDMA_DONE_INT(ch)    BIT(ch)

/* GZIP decompression engine registers. */
#define GZIP_DECOMP_START  0x00U
#define GZIP_GZIP_SRC_SIZE 0x04U
#define GZIP_GZIP_OUT_SIZE 0x08U
#define GZIP_DECOMP_STAT   0x0cU

#define GZIP_START       BIT(0)
#define GZIP_CTRL_EN     BIT(31)
#define GZIP_STAT_CRC_OK BIT(10)

#define GZIP_WAIT_MS 500

struct k230_llt {
	uint32_t cfg;
	uint32_t src_addr;
	uint32_t line_size;
	uint32_t line_cfg;
	uint32_t dst_addr;
	uint32_t next_llt_addr;
};

static struct k230_llt in_node __aligned(64);
static struct k230_llt out_node __aligned(64);

static inline void gsdma_write(uint32_t off, uint32_t value)
{
	sys_write32(value, K230_GSDMA_BASE + off);
}

static inline uint32_t gsdma_read(uint32_t off)
{
	return sys_read32(K230_GSDMA_BASE + off);
}

static inline void gsdma_ch_write(unsigned int ch, uint32_t off, uint32_t value)
{
	sys_write32(value, K230_GSDMA_BASE + GSDMA_CH_BASE + ch * GSDMA_CH_STRIDE + off);
}

static inline uint32_t gsdma_ch_read(unsigned int ch, uint32_t off)
{
	return sys_read32(K230_GSDMA_BASE + GSDMA_CH_BASE + ch * GSDMA_CH_STRIDE + off);
}

static inline void gzip_write(uint32_t off, uint32_t value)
{
	sys_write32(value, K230_GZIP_BASE + off);
}

static inline uint32_t gzip_read(uint32_t off)
{
	return sys_read32(K230_GZIP_BASE + off);
}

static void k230_llt_node_set(struct k230_llt *node, uint32_t src, uint32_t dst,
			      uint32_t len)
{
	node->cfg = 0U;
	node->src_addr = src;
	node->line_size = len;
	node->line_cfg = 0x1U;
	node->dst_addr = dst;
	node->next_llt_addr = 0U;
}

/*
 * Decompress one gzip stream. Both the compressed and the decompressed size
 * must fit one 128 KiB block, which is all this prototype needs; the driver
 * will chain linked-list nodes and rotate rings for larger streams.
 */
static int k230_gzip_decompress(const uint8_t *src, size_t src_len, uint8_t *dst,
				size_t out_len)
{
	int64_t deadline;
	uint32_t stat;

	if (src_len == 0U || src_len > K230_BLOCK_SIZE || out_len == 0U ||
	    out_len > K230_BLOCK_SIZE) {
		return -EINVAL;
	}

	/* GSDMA reads the linked list from regular memory: keep it coherent. */
	k230_llt_node_set(&in_node, (uint32_t)(uintptr_t)src, K230_SRAM_IN_BASE,
			  (uint32_t)src_len);
	k230_llt_node_set(&out_node, K230_SRAM_OUT_BASE, (uint32_t)(uintptr_t)dst,
			  (uint32_t)out_len);
	/* GSDMA reads the linked list through the bus: order the writes first. */
	__asm__ volatile("fence rw, rw" ::: "memory");

	gsdma_write(GSDMA_DMA_CH_EN, BIT(0) | BIT(1));
	gsdma_ch_write(0U, GSDMA_CH_CFG, GSDMA_CH0_CFG_DECOMP);
	gsdma_ch_write(1U, GSDMA_CH_CFG, 0U);
	gsdma_ch_write(0U, GSDMA_CH_LLT_SADDR, (uint32_t)(uintptr_t)&in_node);
	gsdma_ch_write(1U, GSDMA_CH_LLT_SADDR, (uint32_t)(uintptr_t)&out_node);
	gsdma_ch_write(0U, GSDMA_CH_CTL, GSDMA_CTL_START);
	gsdma_ch_write(1U, GSDMA_CH_CTL, GSDMA_CTL_START);

	/* 0x09 is the vendor compression method byte; the engine patches it. */
	gzip_write(GZIP_GZIP_SRC_SIZE, GZIP_CTRL_EN | (uint32_t)src_len);
	gzip_write(GZIP_GZIP_OUT_SIZE, (uint32_t)out_len);
	gzip_write(GZIP_DECOMP_START, GZIP_START);

	deadline = k_uptime_get() + GZIP_WAIT_MS;
	do {
		stat = gzip_read(GZIP_DECOMP_STAT);
		if ((stat & GZIP_STAT_CRC_OK) != 0U) {
			return 0;
		}
		k_busy_wait(50);
	} while (k_uptime_get() < deadline);

	return -EIO;
}

static void k230_gzip_stop(void)
{
	gsdma_ch_write(0U, GSDMA_CH_CTL, GSDMA_CTL_STOP);
	gsdma_ch_write(1U, GSDMA_CH_CTL, GSDMA_CTL_STOP);
	gsdma_write(GSDMA_DMA_CH_EN, 0U);
}

ZTEST(k230_gzip, test_decompress_text)
{
	uint8_t out[sizeof(text_payload) - 1];

	zassert_ok(k230_gzip_decompress(text_gzip, sizeof(text_gzip), out,
					sizeof(out)));
	zassert_mem_equal(out, text_payload, sizeof(out));
	k230_gzip_stop();
}

ZTEST(k230_gzip, test_decompress_larger_vector)
{
	uint8_t out[sizeof(big_payload) - 1];

	zassert_ok(k230_gzip_decompress(big_gzip, sizeof(big_gzip), out,
					sizeof(out)));
	zassert_mem_equal(out, big_payload, sizeof(out));
	k230_gzip_stop();
}

ZTEST(k230_gzip, test_truncated_stream)
{
	uint8_t out[sizeof(text_payload) - 1];

	/* The last 8 bytes hold the CRC-32 and the size trailer. */
	zassert_not_ok(k230_gzip_decompress(text_gzip, sizeof(text_gzip) - 8, out,
					   sizeof(out)));
	k230_gzip_stop();
}

ZTEST(k230_gzip, test_corrupt_crc)
{
	uint8_t corrupt[sizeof(text_gzip)];
	uint8_t out[sizeof(text_payload) - 1];

	memcpy(corrupt, text_gzip, sizeof(corrupt));
	corrupt[sizeof(corrupt) - 8] ^= 0xffU;

	zassert_not_ok(k230_gzip_decompress(corrupt, sizeof(corrupt), out, sizeof(out)));
	k230_gzip_stop();
}

ZTEST_SUITE(k230_gzip, NULL, NULL, NULL, NULL, NULL);