/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Static FPGA build configuration (system_cfg CSRs) — backend-neutral.
 *
 * The aes67_bridge exposes the syscfg generic the gateware was built with
 * (FPGA/packages/system_cfg_pkg.vhd) through three read-only CSRs. This
 * module reads them via fpga_hal_csr_read() — identical addresses on the
 * LiteX and SPI backends — and caches the parsed result for the runtime
 * service dispatch (hardware vs. software PTP, metering, stream limits).
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <string.h>

#include "fpga_hal.h"

#if defined(CONFIG_FPGA_HAL_LITEX) || defined(CONFIG_FPGA_HAL_SPI) || \
	defined(CONFIG_FPGA_HAL_MOCK)
/* Macro layer only: CSR_AES67_CSR_SYSTEM_CFG_* addresses + field offsets
 * from the generated aes67_bridge headers. */
#include "../eth_litex/eth_litex.h"
#endif

LOG_MODULE_REGISTER(fpga_syscfg, LOG_LEVEL_INF);

static struct fpga_hal_system_cfg syscfg_cache;
static bool syscfg_loaded;
static uint32_t syscfg_generation;
static bool eth_buf_force_legacy;

/* eth_buf caps register, bit 0 (litex_soc eth_buffer.py ETH_BUF_CAP_FAST) */
#define ETH_BUF_CAP_FAST BIT(0)

#ifdef CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR

#define SYSCFG_FIELD(reg, field, val) \
	(((val) >> CSR_AES67_CSR_SYSTEM_CFG_##reg##_##field##_OFFSET) & \
	 ((1UL << CSR_AES67_CSR_SYSTEM_CFG_##reg##_##field##_SIZE) - 1))

int fpga_hal_read_system_cfg(struct fpga_hal_system_cfg *cfg)
{
	uint32_t flags, rx, tx;
	int ret;

	ret = fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR, &flags);
	if (ret == 0) {
		ret = fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR, &rx);
	}
	if (ret == 0) {
		ret = fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_TX_ADDR, &tx);
	}
	if (ret < 0) {
		return ret;
	}

	cfg->ptp_in_software   = SYSCFG_FIELD(FLAGS, PTP_IN_SOFTWARE, flags) != 0;
	cfg->static_ptp_config = SYSCFG_FIELD(FLAGS, STATIC_PTP_CONFIG, flags) != 0;
	cfg->metering          = SYSCFG_FIELD(FLAGS, METERING, flags) != 0;

	cfg->rx_max_streams  = SYSCFG_FIELD(RX, MAX_STREAMS, rx);
	cfg->rx_channels     = SYSCFG_FIELD(RX, CHANNELS, rx);
	cfg->rx_buffer_depth = SYSCFG_FIELD(RX, BUFFER_DEPTH, rx);

	cfg->tx_max_streams  = SYSCFG_FIELD(TX, MAX_STREAMS, tx);
	cfg->tx_channels     = SYSCFG_FIELD(TX, CHANNELS, tx);
	cfg->tx_buffer_depth = SYSCFG_FIELD(TX, BUFFER_DEPTH, tx);

	/* eth_buf word packing. Only the exact value 4 selects the packed
	 * layout: on a legacy bitstream this address is not a CSR and reads
	 * as junk (usually 0), which must fall back to byte packing. */
	cfg->eth_buf_bytes_per_word = 1;
#ifdef CSR_ETH_BUF_BYTES_PER_WORD_ADDR
	{
		uint32_t bpw;

		if (fpga_hal_csr_read(CSR_ETH_BUF_BYTES_PER_WORD_ADDR,
				      &bpw) == 0 && bpw == 4) {
			cfg->eth_buf_bytes_per_word = 4;
		}
	}
#endif

	/* Single-access frame handshake. Appended to the eth_buf block: on
	 * older gateware the address reads as 0 (not there). Tied to the
	 * packed layout like in the kernel driver — a legacy bitstream can
	 * return junk here. */
	cfg->eth_buf_fast = false;
#ifdef CSR_ETH_BUF_CAPS_ADDR
	if (cfg->eth_buf_bytes_per_word == 4) {
		uint32_t caps;

		if (fpga_hal_csr_read(CSR_ETH_BUF_CAPS_ADDR, &caps) == 0 &&
		    (caps & ETH_BUF_CAP_FAST) != 0) {
			cfg->eth_buf_fast = true;
		}
	}
#endif

	return 0;
}

#else /* !CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR (headers without system_cfg) */

int fpga_hal_read_system_cfg(struct fpga_hal_system_cfg *cfg)
{
	ARG_UNUSED(cfg);
	return -ENOTSUP;
}

#endif /* CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR */

int fpga_hal_syscfg_load(void)
{
	struct fpga_hal_system_cfg cfg;
	int ret = fpga_hal_read_system_cfg(&cfg);

	if (ret < 0) {
		LOG_ERR("system_cfg read failed (err %d)", ret);
		return ret;
	}

	syscfg_cache = cfg;
	syscfg_loaded = true;
	syscfg_generation++;

	LOG_INF("FPGA build config: PTP=%s%s metering=%s "
		"RX %u streams/%u ch/depth %u, TX %u streams/%u ch/depth %u, "
		"eth_buf %u B/word, %s handshake",
		cfg.ptp_in_software ? "software" : "hardware",
		cfg.static_ptp_config ? " (static servo cfg)" : "",
		cfg.metering ? "on" : "off",
		cfg.rx_max_streams, cfg.rx_channels, cfg.rx_buffer_depth,
		cfg.tx_max_streams, cfg.tx_channels, cfg.tx_buffer_depth,
		cfg.eth_buf_bytes_per_word,
		cfg.eth_buf_fast ? "single-access" : "legacy");
	return 0;
}

const struct fpga_hal_system_cfg *fpga_hal_syscfg(void)
{
	return &syscfg_cache;
}

bool fpga_hal_syscfg_valid(void)
{
	return syscfg_loaded;
}

bool fpga_hal_ptp_in_software(void)
{
	return syscfg_cache.ptp_in_software;
}

uint8_t fpga_hal_eth_buf_bytes_per_word(void)
{
	/* Before the first load (and on legacy gateware) the cache holds 0:
	 * treat anything but the packed layout as legacy byte packing. */
	return syscfg_cache.eth_buf_bytes_per_word == 4 ? 4 : 1;
}

bool fpga_hal_eth_buf_fast(void)
{
	return syscfg_cache.eth_buf_fast && !eth_buf_force_legacy;
}

void fpga_hal_eth_buf_force_legacy(bool legacy)
{
	eth_buf_force_legacy = legacy;
	/* the Ethernet driver re-arms its eth_buf event on a new generation */
	syscfg_generation++;
}

uint32_t fpga_hal_syscfg_generation(void)
{
	return syscfg_generation;
}

int fpga_hal_stream_slot_check(bool rx, uint8_t stream_id, bool activate)
{
	uint8_t max;

	if (stream_id >= FPGA_HAL_STREAM_SLOTS) {
		return -EINVAL;
	}
	/* Clearing is never refused, so a stale slot of an earlier (larger)
	 * bitstream can still be removed; before the first load the limits
	 * are unknown. */
	if (!activate || !syscfg_loaded) {
		return 0;
	}
	max = rx ? syscfg_cache.rx_max_streams : syscfg_cache.tx_max_streams;
	if (stream_id >= max) {
		LOG_WRN("%s stream slot %u not implemented by the loaded "
			"gateware (%u slot(s))", rx ? "RX" : "TX", stream_id, max);
		return -ENOTSUP;
	}
	return 0;
}

uint8_t fpga_hal_rx_mute_channels(void)
{
	if (!syscfg_loaded) {
		return FPGA_HAL_RX_MUTE_CHANNELS;
	}
	return MIN(syscfg_cache.rx_channels, FPGA_HAL_RX_MUTE_CHANNELS);
}
