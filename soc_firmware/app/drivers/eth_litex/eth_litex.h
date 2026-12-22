/*

 * Public API for the LiteX SoC Ethernet driver.
 * Accesses the FPGA via LiteX CSR registers and a Wishbone-mapped
 * packet buffer (EthPacketBuffer).
 *
 * All register addresses are imported from the LiteX-generated headers
 * (csr.h, mem.h, soc.h) so they stay in sync when the SoC is regenerated.
 */

#ifndef ETH_LITEX_H_
#define ETH_LITEX_H_

#include <zephyr/device.h>
#include <zephyr/net/net_ip.h>
#include <stdint.h>
#include <stddef.h>

/* Import LiteX-generated register definitions.
 * This pulls in CSR_BASE, CSR_AES67_CSR_*, CSR_ETH_BUF_*, ETH_BUF_BASE,
 * ETH_BUF_INTERRUPT, etc. via the compatibility shim. */
#include "litex_csr_compat.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================
 * Derived addresses from LiteX-generated headers
 * ======================================================================== */

/* Packet buffer memory regions (from generated/mem.h: ETH_BUF_BASE).
 * TX region starts at word address 0x800 (bit 11), i.e. byte address 0x2000.
 * Word packing depends on the loaded bitstream, reported through the
 * eth_buf bytes_per_word CSR and cached by the FPGA HAL
 * (eth_litex_buf_packed() below):
 *   - packed gateware: 4 payload bytes per 32-bit word, little-endian
 *     lanes (frame byte 4i+k in word i bits [8k+7:8k])
 *   - legacy gateware: 1 payload byte per word (low byte) */
#define ETH_BUF_RX_MEM   ((uintptr_t)ETH_BUF_BASE + 0x0000UL) /* RX: head frame at byte 0 */
#define ETH_BUF_TX_MEM   ((uintptr_t)ETH_BUF_BASE + 0x2000UL) /* TX: byte 0..1517 */
/* The RX region is a window onto the FPGA-side RX ring
 * (litex_eth_buffer_bridge.vhd): it always shows the published head frame
 * at offset 0; releasing it (rx_ack / rx_pop) brings up the next one. */

/* ---- Status register bit fields (CSR_AES67_CSR_STATUS) ---- */
/* wallclock_locked reflects the FPGA hardware PTP servo; a software-PTP FPGA
 * ties it to 0 (the Zephyr PTP stack tracks lock instead). */
#define AES67_STATUS_WC_LOCKED      BIT(CSR_AES67_CSR_STATUS_WALLCLOCK_LOCKED_OFFSET)
#define AES67_STATUS_WC_CONFIGURED  BIT(CSR_AES67_CSR_STATUS_WALLCLOCK_CONFIGURED_OFFSET)
/* wallclock_phasejump (bit 1) and ptp_sync_lost (bit 3) were removed from the
 * bridge; those status bits no longer exist. */
#define AES67_STATUS_ETH_LINK_UP    BIT(CSR_AES67_CSR_STATUS_ETH_LINK_UP_OFFSET)
#define AES67_STATUS_ETH_SPEED_SHIFT CSR_AES67_CSR_STATUS_ETH_SPEED_OFFSET
#define AES67_STATUS_ETH_SPEED_MASK  (((1U << CSR_AES67_CSR_STATUS_ETH_SPEED_SIZE) - 1) \
                                      << AES67_STATUS_ETH_SPEED_SHIFT)
#define AES67_STATUS_ETH_TX_DONE    BIT(CSR_AES67_CSR_STATUS_ETH_TX_DONE_OFFSET)
#define AES67_STATUS_ETH_RX_OVF     BIT(CSR_AES67_CSR_STATUS_ETH_RX_OVERFLOW_OFFSET)
#define AES67_STATUS_PTP_IS_LEADER  BIT(CSR_AES67_CSR_STATUS_PTP_IS_LEADER_OFFSET)
#define AES67_STATUS_PTP_IS_FOLLOWER BIT(CSR_AES67_CSR_STATUS_PTP_IS_FOLLOWER_OFFSET)
/* RX underrun diagnostics: per-channel underrun-mute mask (for monitoring /
 * web UI; the per-stream underrun state is derived from it in software). */
#define AES67_STATUS_RX_MUTE_SHIFT     CSR_AES67_CSR_STATUS_RX_MUTE_OFFSET
#define AES67_STATUS_RX_MUTE_MASK      (((1U << CSR_AES67_CSR_STATUS_RX_MUTE_SIZE) - 1) \
                                        << AES67_STATUS_RX_MUTE_SHIFT)

/* ---- Control register bit fields (CSR_AES67_CSR_CTRL) ---- */
#define AES67_CTRL_PPB_START        BIT(CSR_AES67_CSR_CTRL_PLL_PPB_START_OFFSET)
#define AES67_CTRL_ETH_TX_REQUEST   BIT(CSR_AES67_CSR_CTRL_ETH_TX_REQUEST_OFFSET)
#define AES67_CTRL_ADDA_NRST        BIT(CSR_AES67_CSR_CTRL_ADDA_NRST_OFFSET)

/* ---- PPB status bit fields ---- */
#define AES67_PPB_STATUS_VALID      BIT(CSR_AES67_CSR_PLL_PPB_STATUS_VALID_OFFSET)

/* ---- EventManager bit fields ---- */
#define ETH_BUF_EV_RX_READY        BIT(CSR_ETH_BUF_EV_PENDING_RX_READY_OFFSET)

/* ---- Single-access frame handshake (eth_buf caps bit 0) ----
 *
 * One bus access per step instead of two or three, which is what an SPI
 * host pays for (mirrors the Linux aes67_eth driver):
 *   rx_head   frame valid (bit 31) + its length (bits 10:0) in one read.
 *             rx_len alone is only valid while rx_ready is set, so the two
 *             legacy reads can pair a stale length with a newer frame.
 *   rx_pop    write 1 releases the head frame (rx_ack 1 -> 0).
 *   tx_send   write the length: sets tx_len and requests the transmit
 *             (tx_len + the ctrl.eth_tx_request pulse); the gateware holds
 *             the request long enough for the mac_tx synchroniser itself.
 *   rx_level  event that follows "frame published" as a level, nothing to
 *             clear; enabled INSTEAD of rx_ready.
 * Whether the loaded bitstream has it is in the syscfg cache
 * (eth_litex_buf_fast()). Headers of a map without these registers build
 * the legacy paths only. */
#ifdef CSR_ETH_BUF_CAPS_ADDR
#define ETH_LITEX_HAVE_FAST        1
#define ETH_BUF_EV_RX_LEVEL        BIT(CSR_ETH_BUF_EV_PENDING_RX_LEVEL_OFFSET)
#else
#define ETH_LITEX_HAVE_FAST        0
#define ETH_BUF_EV_RX_LEVEL        0
#define CSR_ETH_BUF_RX_HEAD_ADDR   0
#define CSR_ETH_BUF_RX_POP_ADDR    0
#define CSR_ETH_BUF_TX_SEND_ADDR   0
#endif
#define ETH_BUF_RX_HEAD_VALID      BIT(31)
#define ETH_BUF_RX_HEAD_LEN        0x7FFU

/* Maximum Ethernet frame size (without FCS): 6 dst + 6 src + 4 VLAN + 2 EtherType + 1500 payload */
#define ETH_LITEX_MAX_PKT_SIZE 1518

/* In PTP_IN_SOFTWARE gateware the buffer bridge appends a 5-byte RX
 * hardware-timestamp trailer ([seconds(1)][nanoseconds(4, little-endian)])
 * after the frame (which still carries its FCS).  Whether the trailer is
 * present is a property of the loaded bitstream, reported through the
 * system_cfg CSRs — use eth_litex_rx_trailer_len() at runtime; the MAX
 * constant only sizes buffers. */
#define ETH_LITEX_RX_TRAILER_MAX 5

/* From the FPGA HAL's system_cfg cache (fpga_hal.h) — declared here instead
 * of pulling the whole HAL header into every driver translation unit. */
extern bool fpga_hal_ptp_in_software(void);
extern uint8_t fpga_hal_eth_buf_bytes_per_word(void);
extern bool fpga_hal_eth_buf_fast(void);
extern uint32_t fpga_hal_syscfg_generation(void);

static inline uint16_t eth_litex_rx_trailer_len(void)
{
	return fpga_hal_ptp_in_software() ? ETH_LITEX_RX_TRAILER_MAX : 0;
}

/** True when the loaded bitstream packs 4 payload bytes per eth_buf word. */
static inline bool eth_litex_buf_packed(void)
{
	return fpga_hal_eth_buf_bytes_per_word() == 4;
}

/** True when the loaded bitstream has the single-access frame handshake. */
static inline bool eth_litex_buf_fast(void)
{
	return ETH_LITEX_HAVE_FAST && fpga_hal_eth_buf_fast();
}

/** The eth_buf event to enable for the RX interrupt on this bitstream. */
static inline uint32_t eth_litex_rx_event(void)
{
	return eth_litex_buf_fast() ? ETH_BUF_EV_RX_LEVEL : ETH_BUF_EV_RX_READY;
}

/* ---- Hardware-PTP register group ----
 * The registers of the FPGA's own PTP stack (grandmaster parameters, message
 * intervals, parser tuning; path delay, offset, leader identity) are left
 * out of a bridge generated with --no-hw-ptp-csr (gateware that is only ever
 * built with PTP_IN_SOFTWARE). The accessors then write nowhere / read 0,
 * like they effectively do on software-PTP gateware that still has them. */
#ifdef CSR_AES67_CSR_PTP_TIME_SOURCE_ADDR
#define AES67_HAVE_HW_PTP_CSRS     1
#else
#define AES67_HAVE_HW_PTP_CSRS     0
#endif

/**
 * True for a PTPv2 event message (Sync, Delay_Req, Pdelay_Req, Pdelay_Resp)
 * in the raw Ethernet frame @p f of @p len bytes: the only frames a PTP
 * stack needs an RX hardware timestamp for. Reconstructing a timestamp
 * costs a read of the live wallclock seconds, so the drivers skip it for
 * everything else (as the Linux driver does for HWTSTAMP_FILTER_PTP_V2_EVENT).
 * Accepts PTP over Ethernet (0x88F7) and over UDP/IPv4 (port 319), each
 * with an optional 802.1Q tag.
 */
static inline bool eth_litex_is_ptp_event(const uint8_t *f, size_t len)
{
	size_t off = 12;
	uint16_t type;
	const uint8_t *ptp;

	if (len < 14 + 2) {
		return false;
	}
	type = ((uint16_t)f[off] << 8) | f[off + 1];
	if (type == 0x8100) {
		off += 4;
		if (len < off + 2 + 2) {
			return false;
		}
		type = ((uint16_t)f[off] << 8) | f[off + 1];
	}
	off += 2;

	if (type == 0x88F7) {
		ptp = &f[off];
	} else if (type == 0x0800) {
		size_t ihl;

		if (len < off + 20) {
			return false;
		}
		ihl = (size_t)(f[off] & 0x0F) * 4;
		/* UDP, not a later fragment, destination port 319 (event) */
		if (ihl < 20 || f[off + 9] != 17 ||
		    ((((uint16_t)f[off + 6] << 8) | f[off + 7]) & 0x1FFF) != 0 ||
		    len < off + ihl + 8 + 2) {
			return false;
		}
		if (f[off + ihl + 2] != 0x01 || f[off + ihl + 3] != 0x3F) {
			return false;
		}
		ptp = &f[off + ihl + 8];
	} else {
		return false;
	}

	/* messageType < 8 = event message, versionPTP = 2 */
	return (ptp[0] & 0x08) == 0 && (ptp[1] & 0x0F) == 2;
}

/* TX-timestamp latch poll budget: latch-change detection after tx_request
 * (50 µs per iteration → ~6 ms, covers the MAC delaying the MCU frame
 * behind RTP traffic; beyond that the exchange gets invalidated). */
#define ETH_LITEX_TX_TS_POLL_LIMIT 120

/* ========================================================================
 * CSR access primitives
 * ======================================================================== */

static inline uint32_t litex_csr_read(uintptr_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void litex_csr_write(uintptr_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

/* ========================================================================
 * Public API
 * ======================================================================== */

/**
 * @brief Set bits in the AES67 control register (read-modify-write).
 * Thread-safe: uses a spinlock internally.
 */
int eth_litex_ctrl_set_bits(const struct device *dev, uint32_t bits);

/**
 * @brief Clear bits in the AES67 control register (read-modify-write).
 * Thread-safe: uses a spinlock internally.
 */
int eth_litex_ctrl_clear_bits(const struct device *dev, uint32_t bits);

/**
 * @brief Write the MAC address to the FPGA CSR registers.
 */
int eth_litex_write_mac(const struct device *dev, const uint8_t mac[6]);

/**
 * @brief Write the IP address to the FPGA CSR register.
 */
int eth_litex_write_ip(const struct device *dev, const struct in_addr *ip);

/**
 * @brief Write PTP configuration to FPGA CSR registers.
 */
int eth_litex_write_ptp_config(const struct device *dev,
			       uint8_t time_source,
			       int8_t log_msg_interval,
			       int8_t log_announce_interval);

/**
 * @brief Read the PTP leader clock identity selected by the FPGA BMA.
 *
 * @param dev              Device pointer.
 * @param leader_clock_id  Output: 8-byte clock identity (big-endian).
 * @return true if a leader is selected (non-zero ID), false otherwise.
 */
bool eth_litex_read_ptp_leader_id(const struct device *dev,
				  uint8_t leader_clock_id[8]);

/**
 * @brief Write PTP grandmaster quality fields to FPGA CSR registers.
 */
int eth_litex_write_ptp_gm_quality(const struct device *dev,
				   uint8_t priority1, uint8_t priority2,
				   uint8_t clock_class, uint8_t clock_accuracy);

/**
 * @brief Read the PPB measurement counters.
 * @return true if measurement is valid, false otherwise
 */
bool eth_litex_read_ppb_counts(const struct device *dev,
			       uint32_t *wc_count, uint32_t *pll_count);

#ifdef CONFIG_AES67_PTP_SOFTWARE
#include <zephyr/net/ptp_time.h>

/* NOTE: with runtime PTP-mode dispatch this block is compiled into every
 * build that CAN run software PTP; the functions only have an effect when
 * the gateware reports PTP_IN_SOFTWARE (fpga_hal_ptp_in_software()). */

/** The aes67 PTP hardware clock (FPGA wallclock) device, for get_ptp_clock. */
const struct device *aes67_ptp_clock_device(void);

/**
 * Reset the wallclock rate correction to 0 ppb.
 *
 * Call once at boot before the PTP stack takes over: a warm FPGA (JTAG
 * upload skipped, firmware rebooted) still carries the previous run's
 * correction — worst case the ±524287 clamp — and would free-run/serve
 * time up to ±524 ppm off until the servo's first update.
 */
void aes67_ptp_rate_reset(void);

/**
 * Move the applied rate correction one step towards 0 ppb (leader
 * relax). When a board wins the BMCA after the grandmaster vanished,
 * its wallclock still runs at the follower-era correction; snapping to
 * zero would jump the served frequency, so the caller ramps it down
 * gradually and downstream followers track the change.
 *
 * @param step_ppb  Maximum change per call (positive)
 * @return true once the correction has reached 0
 */
bool aes67_ptp_rate_relax_step(int32_t step_ppb);

/** Snapshot of the software NCO rate loop (shell/debug). */
struct aes67_nco_status {
	int32_t rate_ppb_m;            /* smoothed servo rate, milli-ppb */
	int64_t written_units;         /* last 48-bit increment adjust written */
	bool active;                   /* at least one adj write since boot */
};

void aes67_ptp_nco_status(struct aes67_nco_status *st);
/* Diagnostics: suppress the wallclock ppb / NCO adjust register writes. */
void aes67_ptp_nco_hold(bool wc, bool nco);

/** Reconstruct a full RX/TX hardware timestamp from a captured (4-bit seconds,
 *  30-bit nanoseconds) pair using the live wallclock seconds. */
void aes67_ptp_reconstruct(uint8_t cap_sec, uint32_t cap_nsec, struct net_ptp_time *out);

/** Same, with the live wallclock seconds @p wc_sec already at hand (read in
 *  one burst together with the captured pair) — no bus access. */
void aes67_ptp_expand(uint64_t wc_sec, uint8_t cap_sec, uint32_t cap_nsec,
		      struct net_ptp_time *out);

/* The live wallclock and the TX timestamp are consecutive registers in the
 * current map (seconds lo, hi, nanoseconds, timestamp sec, nsec): a slow-bus
 * host reads them as one 5-word burst instead of four single reads. A map
 * with another order reads them singly. */
#define AES67_TX_TS_BLOCK \
	(CSR_AES67_CSR_WALLCLOCK_SECONDS_IN_HI_ADDR == \
		CSR_AES67_CSR_WALLCLOCK_SECONDS_IN_LO_ADDR + 4 && \
	 CSR_AES67_CSR_TX_TIMESTAMP_SEC_IN_ADDR == \
		CSR_AES67_CSR_WALLCLOCK_SECONDS_IN_LO_ADDR + 12 && \
	 CSR_AES67_CSR_TX_TIMESTAMP_NSEC_IN_ADDR == \
		CSR_AES67_CSR_WALLCLOCK_SECONDS_IN_LO_ADDR + 16)
#endif /* CONFIG_AES67_PTP_SOFTWARE */

/**
 * @brief Read PTP path delay from FPGA.
 */
uint32_t eth_litex_read_path_delay(const struct device *dev);

/**
 * @brief Read PTP offset from master from FPGA.
 */
uint32_t eth_litex_read_ptp_offset(const struct device *dev);

/**
 * @brief Read the FPGA status register.
 */
uint32_t eth_litex_read_status(const struct device *dev);

/** Destination UDP port of every TX stream (AES67 default RTP port). */
#define AES67_TX_RTP_PORT 5004

/**
 * @brief Write TX stream configuration to the stream config RAM.
 *
 * Also writes the destination MAC (Ethernet group MAC of a multicast
 * dst_ip) and the destination UDP port AES67_TX_RTP_PORT; the FPGA sends
 * both exactly as stored.
 *
 * @param dev              Device pointer.
 * @param stream_id        Stream index (0..31; the HAL checks it against
 *                         the slots the bitstream implements).
 * @param dst_ip           Destination IP (network byte order).
 * @param channel_count    Number of channels (1..8).
 * @param samples_per_pkt  Samples per packet per channel.
 * @param ch_ids           Array of channel IDs (up to 8).
 * @param num_ch_ids       Number of entries in ch_ids.
 * @param ssrc             32-bit SSRC for the RTP header (host byte order).
 * @return 0 on success, negative errno on error.
 */
int eth_litex_write_tx_stream_config(const struct device *dev,
				     uint8_t stream_id,
				     const struct in_addr *dst_ip,
				     uint8_t channel_count,
				     uint8_t samples_per_pkt,
				     const uint8_t *ch_ids,
				     uint8_t num_ch_ids,
				     uint32_t ssrc);

/* ========================================================================
 * PTP servo / parser tuning + monitoring
 * ======================================================================== */

struct eth_litex_ptp_tuning {
	int8_t   kp_gain;
	int8_t   ki_gain;
	uint8_t  gain_shift;
	uint8_t  gain_shift_locked;
	uint8_t  ki_extra_shift;
	uint8_t  filter_shift;
	uint8_t  warmup_samples;
	uint32_t lock_threshold_ns;
	uint32_t unlock_threshold_ns;
	uint8_t  lock_count_threshold;
	bool     min_filter_enable;
	uint8_t  min_filter_active_depth;
	int32_t  delay_asymmetry_ns;
};

struct eth_litex_ptp_monitor {
	int32_t  filtered_offset;
	int32_t  integral_sum;
	int32_t  pi_proportional;
	int32_t  pi_sum_raw;
	uint8_t  effective_gain_shift;
	uint16_t lock_counter;
	uint16_t sample_count;
	bool     first_lock_achieved;
};

int  eth_litex_write_ptp_tuning(const struct device *dev,
				const struct eth_litex_ptp_tuning *t);
void eth_litex_read_ptp_tuning(const struct device *dev,
				struct eth_litex_ptp_tuning *t);
void eth_litex_read_ptp_monitor(const struct device *dev,
				struct eth_litex_ptp_monitor *m);
int  eth_litex_set_ptp_reset(const struct device *dev, bool held_in_reset);

/**
 * @brief Write RX stream configuration to the stream config RAM.
 *
 * @param dev                  Device pointer.
 * @param stream_id            Stream index (0..N).
 * @param dst_ip               Destination IP to match (multicast group).
 * @param dst_port             Destination UDP port to match (host byte order).
 * @param ch_map               Output channel map.
 * @param channel_count        Number of channels (1..8).
 * @param output_delay         Output delay in samples.
 * @param samples_per_channel  Samples per channel per packet.
 * @return 0 on success, negative errno on error.
 */
int eth_litex_write_rx_stream_config(const struct device *dev,
				     uint8_t stream_id,
				     const struct in_addr *dst_ip,
				     uint16_t dst_port,
				     const uint8_t *ch_map,
				     uint8_t channel_count,
				     uint8_t output_delay,
				     uint8_t samples_per_channel);

#ifdef __cplusplus
}
#endif

#endif /* ETH_LITEX_H_ */
