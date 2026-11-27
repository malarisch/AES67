/*
 * Unit tests for the backend-neutral system_cfg reader
 * (drivers/fpga_hal/fpga_hal_syscfg.c).
 *
 * These CSRs carry the gateware's build-time configuration, and the
 * firmware dispatches on them at boot: hardware vs. software PTP, and
 * the stream/channel counts the NMOS node reports as its resources. A
 * mis-parsed bitfield here silently advertises hardware that isn't
 * there.
 *
 * The mock's counts are set to non-default values in prj.conf, so the
 * expected values below cannot be satisfied by accident.
 */

#include <zephyr/ztest.h>
#include <errno.h>
#include <string.h>

#include "fpga_hal.h"
#include "eth_litex/eth_litex.h"

/* Mirrors the packing in fpga_hal_mock.c / the gateware's syscfg record. */
#define PACK(reg, field, v)                                                   \
	(((uint32_t)(v) &                                                     \
	  ((1UL << CSR_AES67_CSR_SYSTEM_CFG_##reg##_##field##_SIZE) - 1))     \
	 << CSR_AES67_CSR_SYSTEM_CFG_##reg##_##field##_OFFSET)

ZTEST(fpga_syscfg, test_read_reflects_kconfig)
{
	struct fpga_hal_system_cfg cfg;

	memset(&cfg, 0xFF, sizeof(cfg));
	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);

	zassert_false(cfg.ptp_in_software,
		      "the mock emulates hardware-PTP gateware");
	zassert_false(cfg.static_ptp_config);
	zassert_true(cfg.metering);

	zassert_equal(cfg.tx_max_streams, CONFIG_FPGA_HAL_MOCK_TX_STREAMS);
	zassert_equal(cfg.tx_channels, CONFIG_FPGA_HAL_MOCK_TX_CHANNELS);
	zassert_equal(cfg.rx_max_streams, CONFIG_FPGA_HAL_MOCK_RX_STREAMS);
	zassert_equal(cfg.rx_channels, CONFIG_FPGA_HAL_MOCK_RX_CHANNELS);

	zassert_equal(cfg.rx_buffer_depth, 256);
	zassert_equal(cfg.tx_buffer_depth, 64);
}

ZTEST(fpga_syscfg, test_load_populates_cache)
{
	zassert_equal(fpga_hal_syscfg_load(), 0);
	zassert_true(fpga_hal_syscfg_valid());

	const struct fpga_hal_system_cfg *c = fpga_hal_syscfg();

	zassert_not_null(c);
	zassert_equal(c->tx_max_streams, CONFIG_FPGA_HAL_MOCK_TX_STREAMS);
	zassert_equal(c->rx_channels, CONFIG_FPGA_HAL_MOCK_RX_CHANNELS);
	zassert_equal(fpga_hal_ptp_in_software(), c->ptp_in_software);
}

ZTEST(fpga_syscfg, test_field_decoding_is_independent)
{
	/* Drive the CSRs directly with values that would alias if an
	 * offset or width were wrong (every field distinct, high bits set
	 * in the widest one). */
	struct fpga_hal_system_cfg cfg;
	uint32_t saved_flags, saved_rx, saved_tx;

	zassert_equal(fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR,
					&saved_flags), 0);
	zassert_equal(fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
					&saved_rx), 0);
	zassert_equal(fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_TX_ADDR,
					&saved_tx), 0);

	zassert_equal(fpga_hal_csr_write(
		CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR,
		PACK(FLAGS, PTP_IN_SOFTWARE, 1) |
		PACK(FLAGS, STATIC_PTP_CONFIG, 1) |
		PACK(FLAGS, METERING, 0)), 0);
	zassert_equal(fpga_hal_csr_write(
		CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
		PACK(RX, MAX_STREAMS, 5) | PACK(RX, CHANNELS, 0xA5) |
		PACK(RX, BUFFER_DEPTH, 4096)), 0);
	zassert_equal(fpga_hal_csr_write(
		CSR_AES67_CSR_SYSTEM_CFG_TX_ADDR,
		PACK(TX, MAX_STREAMS, 0xFF) | PACK(TX, CHANNELS, 1) |
		PACK(TX, BUFFER_DEPTH, 0)), 0);

	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);

	zassert_true(cfg.ptp_in_software);
	zassert_true(cfg.static_ptp_config);
	zassert_false(cfg.metering);
	zassert_equal(cfg.rx_max_streams, 5);
	zassert_equal(cfg.rx_channels, 0xA5);
	zassert_equal(cfg.rx_buffer_depth, 4096);
	zassert_equal(cfg.tx_max_streams, 0xFF);
	zassert_equal(cfg.tx_channels, 1);
	zassert_equal(cfg.tx_buffer_depth, 0);

	/* Restore, and make sure the cache follows a re-load (the value is
	 * per bitstream, so the FPGA-recovery path re-reads it). */
	zassert_equal(fpga_hal_csr_write(CSR_AES67_CSR_SYSTEM_CFG_FLAGS_ADDR,
					 saved_flags), 0);
	zassert_equal(fpga_hal_csr_write(CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
					 saved_rx), 0);
	zassert_equal(fpga_hal_csr_write(CSR_AES67_CSR_SYSTEM_CFG_TX_ADDR,
					 saved_tx), 0);
	zassert_equal(fpga_hal_syscfg_load(), 0);
	zassert_false(fpga_hal_ptp_in_software());
	zassert_equal(fpga_hal_syscfg()->rx_max_streams,
		      CONFIG_FPGA_HAL_MOCK_RX_STREAMS);
}

ZTEST(fpga_syscfg, test_load_bumps_generation)
{
	/* The Ethernet drivers re-arm their eth_buf event whenever this
	 * moves (a reloaded bitstream resets the event enable). */
	uint32_t before = fpga_hal_syscfg_generation();

	zassert_equal(fpga_hal_syscfg_load(), 0);
	zassert_equal(fpga_hal_syscfg_generation(), before + 1);
	zassert_true(fpga_hal_syscfg_generation() != 0,
		     "0 is reserved for 'no bitstream known yet'");
}

ZTEST(fpga_syscfg, test_stream_slot_check)
{
	zassert_equal(fpga_hal_syscfg_load(), 0);

	/* Slots the emulated gateware implements. */
	zassert_equal(fpga_hal_stream_slot_check(false, 0, true), 0);
	zassert_equal(fpga_hal_stream_slot_check(
			      false, CONFIG_FPGA_HAL_MOCK_TX_STREAMS - 1, true), 0);
	zassert_equal(fpga_hal_stream_slot_check(
			      true, CONFIG_FPGA_HAL_MOCK_RX_STREAMS - 1, true), 0);

	/* The config RAM has room, the bitstream has no such slot: an
	 * active configuration would be silently ignored by the FPGA. The
	 * limits are per direction (TX 4, RX 3 here). */
	zassert_equal(fpga_hal_stream_slot_check(
			      false, CONFIG_FPGA_HAL_MOCK_TX_STREAMS, true),
		      -ENOTSUP);
	zassert_equal(fpga_hal_stream_slot_check(
			      true, CONFIG_FPGA_HAL_MOCK_RX_STREAMS, true),
		      -ENOTSUP);
	zassert_equal(fpga_hal_stream_slot_check(
			      false, FPGA_HAL_STREAM_SLOTS - 1, true), -ENOTSUP);

	/* Clearing is always allowed inside the RAM (stale persisted slot
	 * of a larger bitstream) ... */
	zassert_equal(fpga_hal_stream_slot_check(
			      true, CONFIG_FPGA_HAL_MOCK_RX_STREAMS, false), 0);
	zassert_equal(fpga_hal_stream_slot_check(
			      true, FPGA_HAL_STREAM_SLOTS - 1, false), 0);
	/* ... but never beyond it. */
	zassert_equal(fpga_hal_stream_slot_check(
			      true, FPGA_HAL_STREAM_SLOTS, false), -EINVAL);
	zassert_equal(fpga_hal_stream_slot_check(
			      false, FPGA_HAL_STREAM_SLOTS, true), -EINVAL);
}

ZTEST(fpga_syscfg, test_rx_mute_channels_follow_gateware)
{
	uint32_t saved_rx;

	zassert_equal(fpga_hal_csr_read(CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
					&saved_rx), 0);

	/* 16 DA channels (prj.conf): the 8-bit mute field is the limit. */
	zassert_equal(fpga_hal_syscfg_load(), 0);
	zassert_equal(fpga_hal_rx_mute_channels(), FPGA_HAL_RX_MUTE_CHANNELS);

	/* A 2-channel bitstream has nothing behind mute bits 2..7. */
	zassert_equal(fpga_hal_csr_write(
		CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
		PACK(RX, MAX_STREAMS, 2) | PACK(RX, CHANNELS, 2) |
		PACK(RX, BUFFER_DEPTH, 256)), 0);
	zassert_equal(fpga_hal_syscfg_load(), 0);
	zassert_equal(fpga_hal_rx_mute_channels(), 2);

	zassert_equal(fpga_hal_csr_write(CSR_AES67_CSR_SYSTEM_CFG_RX_ADDR,
					 saved_rx), 0);
	zassert_equal(fpga_hal_syscfg_load(), 0);
}

ZTEST(fpga_syscfg, test_eth_buf_handshake_needs_packed_layout)
{
	/* The mock has no eth_buf block: neither the packed layout nor the
	 * single-access handshake may be reported from an address that
	 * reads back 0. */
	struct fpga_hal_system_cfg cfg;

	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);
	zassert_equal(cfg.eth_buf_bytes_per_word, 1);
	zassert_false(cfg.eth_buf_fast);

#if defined(CSR_ETH_BUF_CAPS_ADDR) && defined(CSR_ETH_BUF_BYTES_PER_WORD_ADDR)
	uint32_t saved_caps, saved_bpw;

	zassert_equal(fpga_hal_csr_read(CSR_ETH_BUF_CAPS_ADDR, &saved_caps), 0);
	zassert_equal(fpga_hal_csr_read(CSR_ETH_BUF_BYTES_PER_WORD_ADDR,
					&saved_bpw), 0);

	/* caps alone (junk on a legacy bitstream) must not enable it */
	zassert_equal(fpga_hal_csr_write(CSR_ETH_BUF_CAPS_ADDR, 1), 0);
	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);
	zassert_false(cfg.eth_buf_fast);

	/* packed layout + caps bit 0 */
	zassert_equal(fpga_hal_csr_write(CSR_ETH_BUF_BYTES_PER_WORD_ADDR, 4), 0);
	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);
	zassert_equal(cfg.eth_buf_bytes_per_word, 4);
	zassert_true(cfg.eth_buf_fast);

	/* packed layout without the capability */
	zassert_equal(fpga_hal_csr_write(CSR_ETH_BUF_CAPS_ADDR, 0), 0);
	zassert_equal(fpga_hal_read_system_cfg(&cfg), 0);
	zassert_false(cfg.eth_buf_fast);

	zassert_equal(fpga_hal_csr_write(CSR_ETH_BUF_CAPS_ADDR, saved_caps), 0);
	zassert_equal(fpga_hal_csr_write(CSR_ETH_BUF_BYTES_PER_WORD_ADDR,
					 saved_bpw), 0);
#endif
}

ZTEST_SUITE(fpga_syscfg, NULL, NULL, NULL, NULL, NULL);
