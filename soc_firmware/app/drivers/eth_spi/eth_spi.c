/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Ethernet driver carrying frames over the spibone Wishbone bridge.
 *
 * External-MCU counterpart of eth_litex.c / the Linux aes67_eth driver: the
 * FPGA's litex_eth_buffer_bridge exposes dual-port RX/TX packet buffers plus
 * an EventManager, all reachable through the aes67_bridge register map:
 *
 *   ETH_BUF_RX_MEM / ETH_BUF_TX_MEM   packet buffers; 4 bytes per 32-bit
 *                                     word on packed gateware, 1 byte on
 *                                     legacy builds (eth_litex_buf_packed())
 *   eth_buf_rx_head / rx_pop / tx_send  frame handshake, one bus access
 *                                     per step (gateware with eth_buf caps
 *                                     bit 0, eth_litex_buf_fast())
 *   eth_buf_rx_ready / rx_len / rx_ack  legacy RX handshake
 *   eth_buf_tx_len + ctrl.eth_tx_request  legacy TX handshake
 *   eth_buf_ev_*                      RX event → FPGA `mcu_irq_o` pin
 *
 * Frames stream in one spibone burst per direction instead of a Wishbone
 * round-trip per byte. Every register access is a full SPI transaction, so
 * the single-access handshake is used whenever the bitstream has it: an RX
 * frame then costs head + burst + pop (legacy: event clear, ready, len,
 * burst, ack high, ack low), a TX frame burst + send (legacy: burst, len,
 * ctrl read, request high, request low).
 *
 * An external GPIO line (`int-gpios` on the chosen `zephyr,fpga-spi` node) is
 * driven by the FPGA's `mcu_irq_o` output (= the enabled eth_buf RX event).
 * A GPIO edge wakes the RX thread, which drains the ring until it is empty.
 * Without the line, a poll thread watches the rx_ready register instead.
 *
 * Which handshake and which event apply is a property of the loaded
 * bitstream, known once main() has read system_cfg (fpga_hal_syscfg_load());
 * the RX thread (re)arms the event whenever that cache was (re)loaded — on an
 * external MCU the FPGA is typically not even configured yet when this
 * driver initialises.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/logging/log.h>
#include <string.h>

#include "eth_spi.h"
#include "../spibone/spibone.h"
#include "../fpga_hal/fpga_hal.h"
/* Macro layer only (CSR_ETH_BUF_ / AES67_STATUS_ / AES67_CTRL_ bit fields and
 * the buffer base addresses); the eth_litex functions are not built here. */
#include "../eth_litex/eth_litex.h"

LOG_MODULE_REGISTER(eth_spi, CONFIG_ETH_SPI_LOG_LEVEL);

#define FPGA_SPI_NODE DT_CHOSEN(zephyr_fpga_spi)

#define ETH_SPI_HAS_IRQ_GPIO DT_NODE_HAS_PROP(FPGA_SPI_NODE, int_gpios)

/* Bounded eth_tx_done poll. Each status read is a full SPI transaction
 * (≥100 µs), while a 1518-byte frame needs ~122 µs on 100 Mbit wire — a
 * handful of iterations covers it; the cap only guards a wedged MAC. */
#define TX_DONE_POLL_LIMIT 64

/* Frames drained back-to-back before the RX thread stops to check whether the
 * ring is actually making progress (and lets other threads have the bus). */
#define RX_DRAIN_BURST 64

/* Egress-timestamp latch poll (see eth_spi_tx_frame): bounds the wait for our
 * frame's capture to appear. Each iteration is two CSR reads (~60 µs at
 * 10 MHz); the frame itself needs µs on the wire plus MAC arbitration. */
#define TX_TS_POLL_LIMIT 100

struct eth_spi_config {
#if ETH_SPI_HAS_IRQ_GPIO
	struct gpio_dt_spec irq_gpio;
#endif
};

struct eth_spi_data {
	struct net_if *iface;
	const struct device *dev;
	uint8_t mac_addr[6];

	struct k_sem rx_sem;
#if ETH_SPI_HAS_IRQ_GPIO
	struct gpio_callback irq_cb;
#endif

	struct k_thread rx_thread;
	struct k_thread tx_thread;
#if !ETH_SPI_HAS_IRQ_GPIO
	struct k_thread poll_thread;
	K_KERNEL_STACK_MEMBER(poll_stack, 1024);
#endif
	struct k_work_delayable link_work;

	bool link_up;
	bool tx_started;   /* first eth_tx_request pulsed (tx_done valid) */
	/* fpga_hal_syscfg_generation() the eth_buf event was last armed for
	 * (0 = never: no bitstream known yet). RX thread only. */
	uint32_t armed_gen;

	/* RX holds the raw buffer contents: frame + 4-byte FCS (+ the 5-byte
	 * hardware-timestamp trailer in PTP_IN_SOFTWARE gateware). */
	uint8_t rx_buf[ETH_LITEX_MAX_PKT_SIZE + 4 + ETH_LITEX_RX_TRAILER_MAX];
	uint8_t tx_buf[ETH_LITEX_MAX_PKT_SIZE];

	K_KERNEL_STACK_MEMBER(rx_stack, CONFIG_ETH_SPI_RX_STACK_SIZE);
	K_KERNEL_STACK_MEMBER(tx_stack, CONFIG_ETH_SPI_RX_STACK_SIZE);
};

#ifdef CONFIG_ETH_SPI_STATS
#include <zephyr/sys/crc.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/shell/shell.h>

static struct {
	uint32_t rx_frames;      /* delivered to the stack */
	uint32_t rx_fcs_checked;
	uint32_t rx_fcs_bad;
	uint32_t rx_len_bad;
	uint32_t rx_bus_err;
	uint32_t rx_alloc_fail;
	uint32_t rx_ptp_ts;      /* frames that got a timestamp */
	uint32_t rx_ovf_seen;    /* pops that found eth_rx_overflow set */
	uint32_t tx_frames;
	uint32_t tx_err;
	uint32_t tx_done_timeout;
	uint32_t tx_ts_ok;
	uint32_t tx_ts_stale;
	/* last FCS failure, for a look at what went wrong */
	uint16_t bad_len;
	uint32_t bad_fcs_calc, bad_fcs_read;
	uint8_t  bad_head[24];
} eth_spi_stats;
#define STAT_INC(f) (eth_spi_stats.f++)

#else
#define STAT_INC(f)
#endif

K_MSGQ_DEFINE(eth_spi_tx_queue, sizeof(struct net_pkt *),
	      CONFIG_ETH_SPI_TX_QUEUE_DEPTH, 4);

static struct eth_spi_data eth_spi_data_0;

static const struct eth_spi_config eth_spi_cfg_0 = {
#if ETH_SPI_HAS_IRQ_GPIO
	.irq_gpio = GPIO_DT_SPEC_GET(FPGA_SPI_NODE, int_gpios),
#endif
};

/* ---- IRQ source ----
 *
 * mcu_irq_o follows the enabled eth_buf event. The GPIO is edge triggered in
 * both modes and the RX thread always drains until the FPGA reports the ring
 * empty, so no edge can be lost:
 *
 *   rx_level (single-access gateware): the line IS "a frame is published".
 *     The drain ends on an rx_head read without the valid bit, i.e. with the
 *     line low; the next frame is a fresh rising edge. Nothing to clear.
 *   rx_ready (legacy): edge-latched pending bit. The RX thread clears it
 *     before looking at the buffer, which de-asserts the line; a frame
 *     queued afterwards re-raises it.
 */

/* Enable the RX event matching the loaded bitstream. Runs in the RX thread
 * whenever the syscfg cache was (re)loaded: at boot once main() knows the
 * gateware (the enable written by eth_spi_init() reaches the FPGA only if
 * it was already configured then), and after every bitstream reload, which
 * resets the event enable to 0. */
static void eth_spi_arm_events(struct eth_spi_data *data)
{
	uint32_t gen = fpga_hal_syscfg_generation();
	int ret = 0;

	if (gen == data->armed_gen) {
		return;
	}

	spibone_bus_lock();
	if (!eth_litex_buf_fast()) {
		ret = spibone_write_locked(CSR_ETH_BUF_EV_PENDING_ADDR,
					   ETH_BUF_EV_RX_READY);
	}
	if (ret == 0) {
		ret = spibone_write_locked(CSR_ETH_BUF_EV_ENABLE_ADDR,
					   eth_litex_rx_event());
	}
	spibone_bus_unlock();

	if (ret < 0) {
		LOG_WRN("eth_buf event enable failed (err %d) - retrying", ret);
		return;
	}
	data->armed_gen = gen;
	LOG_INF("eth_buf frame handshake: %s",
		eth_litex_buf_fast() ? "single access (rx_head/rx_pop/tx_send, level event)"
				     : "legacy (rx_ready/rx_len/rx_ack, edge event)");
}

#if ETH_SPI_HAS_IRQ_GPIO
static void eth_spi_irq_handler(const struct device *port,
				struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	struct eth_spi_data *data = CONTAINER_OF(cb, struct eth_spi_data, irq_cb);

	k_sem_give(&data->rx_sem);
}
#endif

/* ---- RX path ---- */

/* Drain one ready frame (if any). Mirrors the kernel driver's aes67_rx_one.
 * Returns true when a frame was taken out of the FPGA buffer (delivered or
 * dropped) — the caller keeps draining until this returns false. */
static bool eth_spi_rx_one(struct eth_spi_data *data)
{
	const bool fast = eth_litex_buf_fast();
	uint32_t ready, raw_len = 0;
	int len = 0;
	int ret;
	/* Trailer presence is a property of the loaded bitstream (system_cfg):
	 * 5 bytes on PTP_IN_SOFTWARE gateware, 0 on hardware-PTP gateware. */
	const uint16_t trailer = eth_litex_rx_trailer_len();
#ifdef CONFIG_AES67_PTP_SOFTWARE
	struct net_ptp_time rx_ts;
	bool rx_have_ts = false;
#endif

	spibone_bus_lock();

	if (fast) {
		/* One read: is a frame published, and how long is it. The
		 * level event needs no clear. */
		ret = spibone_read_locked(CSR_ETH_BUF_RX_HEAD_ADDR, &raw_len);
		if (ret < 0 || !(raw_len & ETH_BUF_RX_HEAD_VALID)) {
			spibone_bus_unlock();
			return false;
		}
		raw_len &= ETH_BUF_RX_HEAD_LEN;
	} else {
		/* Clear the RX-ready event BEFORE looking at the buffer: any
		 * frame the FPGA queues after this write re-raises the event
		 * (fresh IRQ edge). Clearing it after the read would eat the
		 * notification for a frame that arrived during the (slow,
		 * SPI-paced) read — that frame then sat until the next
		 * unrelated packet or the poll timeout, which showed up as
		 * 100s-of-ms ping spikes under sustained PTP multicast load. */
		(void)spibone_write_locked(CSR_ETH_BUF_EV_PENDING_ADDR,
					   ETH_BUF_EV_RX_READY);

		ret = spibone_read_locked(CSR_ETH_BUF_RX_READY_ADDR, &ready);
		if (ret < 0 || !(ready & 0x01)) {
			spibone_bus_unlock();
			return false;
		}

		ret = spibone_read_locked(CSR_ETH_BUF_RX_LEN_ADDR, &raw_len);
	}
	if (ret == 0) {
		/* The MAC stores the frame including its 4-byte FCS (followed by
		 * the 5-byte timestamp trailer in PTP_IN_SOFTWARE gateware);
		 * the network stack expects a bare frame. */
		len = (int)(raw_len & 0xFFFF) - 4 - trailer;
		if (len < 14 || len > ETH_LITEX_MAX_PKT_SIZE) {
			LOG_WRN("RX invalid len %d (raw %u) - dropping", len, raw_len);
			STAT_INC(rx_len_bad);
			len = 0;
		} else {
			/* With a trailer read through the FCS to reach it;
			 * otherwise stop at the frame end. */
			size_t rd_len = trailer != 0
					? (size_t)len + 4 + trailer
					: (size_t)len;

			if (eth_litex_buf_packed()) {
				ret = spibone_read_burst_packed_locked(
					ETH_BUF_RX_MEM, data->rx_buf, rd_len);
			} else {
				ret = spibone_read_burst_locked(
					ETH_BUF_RX_MEM, data->rx_buf, rd_len);
			}
			if (ret < 0) {
				LOG_WRN("RX burst read failed: %d (len=%d)", ret, len);
				STAT_INC(rx_bus_err);
				len = 0;
			}
		}
	}

#ifdef CONFIG_ETH_SPI_STATS
	/* The bridge raises eth_rx_overflow when it drops a frame (no room in
	 * the RX ring, or the frame did not land in it completely) and clears
	 * it on the next pop: sampled before every pop, each drop episode
	 * since the previous frame is counted once. One extra status read
	 * per frame - statistics builds only. */
	{
		uint32_t st;

		if (spibone_read_locked(CSR_AES67_CSR_STATUS_ADDR, &st) == 0 &&
		    (st & AES67_STATUS_ETH_RX_OVF) != 0) {
			STAT_INC(rx_ovf_seen);
		}
	}
#endif

	/* Release the head frame regardless. */
	if (fast) {
		(void)spibone_write_locked(CSR_ETH_BUF_RX_POP_ADDR, 1);
	} else {
		(void)spibone_write_locked(CSR_ETH_BUF_RX_ACK_ADDR, 1);
		(void)spibone_write_locked(CSR_ETH_BUF_RX_ACK_ADDR, 0);
	}

	spibone_bus_unlock();

	if (len <= 0) {
		return true; /* frame consumed (dropped) — keep draining */
	}

#ifdef CONFIG_ETH_SPI_STATS
	/* The FCS is in the buffer whenever the read ran through to the
	 * trailer: check it (little-endian CRC-32 of the frame, as on the
	 * wire). Counted only - the frame is still delivered, so the
	 * behaviour does not depend on this option. */
	if (trailer != 0) {
		uint32_t calc = crc32_ieee(data->rx_buf, (size_t)len);
		uint32_t rd = sys_get_le32(&data->rx_buf[len]);

		STAT_INC(rx_fcs_checked);
		if (calc != rd) {
			STAT_INC(rx_fcs_bad);
			eth_spi_stats.bad_len = (uint16_t)len;
			eth_spi_stats.bad_fcs_calc = calc;
			eth_spi_stats.bad_fcs_read = rd;
			memcpy(eth_spi_stats.bad_head, data->rx_buf,
			       sizeof(eth_spi_stats.bad_head));
		}
	}
#endif

#ifdef CONFIG_AES67_PTP_SOFTWARE
	/* Trailer: [seconds(1)][nanoseconds(4, little-endian)] after the FCS.
	 * Reconstructed outside the bus lock — it reads the live wallclock
	 * seconds over the same bus (two more SPI transactions), so only for
	 * the frames a PTP stack wants a timestamp for: PTP event messages.
	 * Every other frame of a software-PTP bitstream skips it. */
	if (trailer != 0 && eth_litex_is_ptp_event(data->rx_buf, (size_t)len)) {
		const uint8_t *tr = &data->rx_buf[len + 4];
		uint32_t ts_nsec = (uint32_t)tr[1] |
				   ((uint32_t)tr[2] << 8) |
				   ((uint32_t)tr[3] << 16) |
				   ((uint32_t)tr[4] << 24);

		/* Integrity gate: the gateware writes the seconds byte as
		 * 0x0S and zeros ns bits [31:30]. A violation means the
		 * trailer bytes were corrupted on the way over the bus —
		 * drop the timestamp rather than feed the servo garbage. */
		if ((tr[0] & 0xF0) != 0 || (tr[4] & 0xC0) != 0) {
			LOG_WRN("RX trailer corrupt (%02x %02x %02x %02x %02x) - dropping ts",
				tr[0], tr[1], tr[2], tr[3], tr[4]);
		} else {
			aes67_ptp_reconstruct(tr[0], ts_nsec, &rx_ts);
			rx_have_ts = true;
			STAT_INC(rx_ptp_ts);
		}
	}
#endif

	struct net_pkt *pkt = net_pkt_rx_alloc_with_buffer(
		data->iface, len, AF_UNSPEC, 0, K_NO_WAIT);
	if (!pkt) {
		LOG_ERR("RX net_pkt alloc failed (len=%d)", len);
		STAT_INC(rx_alloc_fail);
		return true;
	}
	if (net_pkt_write(pkt, data->rx_buf, len) < 0) {
		LOG_ERR("RX net_pkt_write failed");
		net_pkt_unref(pkt);
		return true;
	}
#ifdef CONFIG_AES67_PTP_SOFTWARE
	if (rx_have_ts) {
		net_pkt_set_timestamp(pkt, &rx_ts);
	}
#endif
	int rc = net_recv_data(data->iface, pkt);

	if (rc < 0) {
		LOG_ERR("RX deliver err %d (len=%d)", rc, len);
		net_pkt_unref(pkt);
	} else {
		STAT_INC(rx_frames);
		LOG_DBG("RX %d bytes -> stack", len);
	}
	return true;
}

/* One status read, no carrier handling — that stays in the link thread so the
 * heavy net_if_carrier_*() chain only ever runs from there. */
static bool eth_spi_link_read(void)
{
	return (fpga_hal_read_status() & FPGA_HAL_ETH_LINK_UP) != 0;
}

static void eth_spi_rx_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct eth_spi_data *data = dev->data;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		/* IRQ-paced normally; the timeout is a safety net that keeps
		 * RX alive if an edge is ever lost (rx_one starts with a cheap
		 * rx_ready probe, so a timeout wake costs one short read). */
		k_sem_take(&data->rx_sem, K_MSEC(CONFIG_ETH_SPI_POLL_INTERVAL_MS));

		/* The eth_buf event enable follows the loaded bitstream. */
		eth_spi_arm_events(data);

		/* No carrier: nothing new can arrive, and the ring may be
		 * frozen mid-frame — see the stall handling below. Leave it
		 * alone until the link is back. */
		if (!data->link_up) {
			continue;
		}

		/* Drain until the rx_ready register (authoritative, unlike
		 * the IRQ pin level) reports the buffer empty. Bounded so a
		 * saturated line cannot monopolise same-priority threads. */
		unsigned int caps = 0;

		for (int burst = 0; eth_spi_rx_one(data); burst++) {
			if (burst < RX_DRAIN_BURST) {
				continue;
			}

			/* RX_DRAIN_BURST frames back to back and the ring still
			 * claims more. Either the line really is saturated, or
			 * the ring has stopped advancing. On gateware before the
			 * RX ring rework buf_rx_valid and the ack handshake both
			 * lived in the mac_rx_clock domain, so if the PHY's
			 * receive clock died with a frame queued — cable pulled —
			 * the ready flag stuck at 1 and every read handed back
			 * the same stale frame, forever. (Since the rework the
			 * ring's reader runs on the SoC clock and pops without
			 * the receive clock; the check stays for old bitstreams
			 * and costs nothing.)
			 *
			 * Read the link right here rather than trusting
			 * data->link_up: a spinning RX thread owns the SPI bus
			 * and would keep the link supervision thread from ever
			 * finding out, which is exactly how this used to take
			 * the whole node down without a single log line. */
			if (!eth_spi_link_read()) {
				LOG_ERR("RX ring still reports data with the link "
					"down - stale frame stuck in the FPGA ring, "
					"draining stopped until the link returns");
				break;
			}

			/* Genuinely busy: yield the bus for a moment so the
			 * link, TX and application threads make progress. */
			if (++caps % 100 == 0) {
				LOG_WRN("RX drained %u frames without the ring "
					"going idle", caps * RX_DRAIN_BURST);
			}
			k_sleep(K_MSEC(1));
			burst = 0;
		}
	}
}

/* ---- TX path ---- */

/* Wait for a previous transmit to finish (bounded, see TX_DONE_POLL_LIMIT).
 * tx_done starts de-asserted after reset, so only wait once we have actually
 * requested a transmit — mirrors eth_litex.c / the kernel driver. */
static void eth_spi_wait_tx_done_locked(struct eth_spi_data *data)
{
	uint32_t status;

	if (!data->tx_started) {
		return;
	}
	for (int i = 0; i < TX_DONE_POLL_LIMIT; i++) {
		if (spibone_read_locked(CSR_AES67_CSR_STATUS_ADDR, &status) < 0) {
			return;
		}
		if (status & AES67_STATUS_ETH_TX_DONE) {
			return;
		}
	}
	STAT_INC(tx_done_timeout);
	LOG_WRN("TX done timeout");
}

static int eth_spi_tx_frame(struct eth_spi_data *data, struct net_pkt *pkt,
			    size_t len)
{
	uint32_t ctrl;
	int ret;
#ifdef CONFIG_AES67_PTP_SOFTWARE
	/* Egress timestamps only exist in PTP_IN_SOFTWARE gateware (and only
	 * the software PTP stack requests them). */
	bool want_ts = fpga_hal_ptp_in_software() &&
		       (pkt != NULL) && net_pkt_is_tx_timestamping(pkt);
	uint32_t pre_sec = 0, pre_nsec = 0;
#endif

	spibone_bus_lock();

	eth_spi_wait_tx_done_locked(data);

#ifdef CONFIG_AES67_PTP_SOFTWARE
	/* Snapshot the egress-timestamp latch before requesting our transmit.
	 * The previous frame is complete (wait above), so this value belongs to
	 * an EARLIER frame — any non-timestamped transmit (mDNS, IGMP, ARP, …)
	 * also updates the latch and leaves eth_tx_done set. At SPI latencies
	 * the first status read after the pulse always lands with eth_tx_done
	 * already re-asserted, so "done" alone cannot attribute the latch to
	 * OUR frame; the latch is ours only once it differs from this snapshot. */
	if (want_ts) {
		(void)spibone_read_locked(CSR_AES67_CSR_TX_TIMESTAMP_SEC_IN_ADDR,
					  &pre_sec);
		(void)spibone_read_locked(CSR_AES67_CSR_TX_TIMESTAMP_NSEC_IN_ADDR,
					  &pre_nsec);
	}
#endif

	/* Stream the whole frame in one burst, then latch its length. */
	if (eth_litex_buf_packed()) {
		ret = spibone_write_burst_packed_locked(ETH_BUF_TX_MEM,
							data->tx_buf, len);
	} else {
		ret = spibone_write_burst_locked(ETH_BUF_TX_MEM,
						 data->tx_buf, len);
	}
	if (ret == 0 && eth_litex_buf_fast()) {
		/* Length + transmit request in one write; the gateware holds
		 * the request for the mac_tx synchroniser itself. */
		ret = spibone_write_locked(CSR_ETH_BUF_TX_SEND_ADDR, len);
		if (ret == 0) {
			data->tx_started = true;
		}
	} else if (ret == 0) {
		ret = spibone_write_locked(CSR_ETH_BUF_TX_LEN_ADDR, len);

		/* Pulse eth_tx_request. Each SPI transaction takes ≥100 µs, so
		 * the FPGA's mac_tx_clock CDC capture window is trivially
		 * satisfied. */
		if (ret == 0) {
			ret = spibone_read_locked(CSR_AES67_CSR_CTRL_ADDR, &ctrl);
		}
		if (ret == 0) {
			ret = spibone_write_locked(CSR_AES67_CSR_CTRL_ADDR,
						   ctrl | AES67_CTRL_ETH_TX_REQUEST);
		}
		if (ret == 0) {
			ret = spibone_write_locked(CSR_AES67_CSR_CTRL_ADDR,
						   ctrl & ~AES67_CTRL_ETH_TX_REQUEST);
			data->tx_started = true;
		}
	}

#ifdef CONFIG_AES67_PTP_SOFTWARE
	/* PTP event frames need their egress timestamp reported back to the
	 * stack BEFORE the peer's response can be processed — a fast master
	 * answers a Delay_Req in well under a millisecond, and Zephyr's
	 * Delay_Resp handler silently consumes the request with its k_uptime
	 * placeholder t3 if the real timestamp hasn't landed yet. Reporting
	 * while still holding the bus lock makes the ordering watertight: the
	 * RX thread cannot drain the response from the FPGA until we release,
	 * and net_if_add_tx_timestamp wakes the cooperative tx_tstamp thread
	 * immediately, so the PTP stack sees t3 first. (The wallclock reads in
	 * aes67_ptp_reconstruct re-enter the bus mutex — it is recursive.)
	 *
	 * Order mirrors the proven kernel driver (aes67_eth.c, aes67_tx_one):
	 * pulse the request, wait for eth_tx_done to assert for THIS frame,
	 * then read the latch immediately. eth_tx_done clears when the FPGA
	 * accepts the request edge and re-asserts at the end of the frame —
	 * at SPI latencies the first status read lands well after the accept,
	 * so a set eth_tx_done means OUR frame's capture is in the latch. */
	if (ret == 0 && want_ts) {
		struct net_ptp_time tx_ts;
		uint32_t status = 0;
		uint32_t sec = 0, nsec = 0;
		uint64_t wc_sec = 0;
		bool fresh = false;
		int i;

		/* Order per the proven kernel driver (aes67_eth.c, aes67_tx_one):
		 * pulse the request, wait for eth_tx_done, read the latch
		 * immediately. Additionally require the latch to differ from the
		 * pre-pulse snapshot — that is the only reliable freshness proof
		 * at SPI latencies (see snapshot comment above). */
		for (i = 0; i < TX_TS_POLL_LIMIT; i++) {
			(void)spibone_read_locked(CSR_AES67_CSR_STATUS_ADDR,
						  &status);
			if (!(status & AES67_STATUS_ETH_TX_DONE)) {
				continue;
			}
			if (AES67_TX_TS_BLOCK) {
				/* Live wallclock seconds + the latch in one
				 * burst (as the kernel driver): the seconds
				 * the reconstruction needs come along for
				 * free instead of two more transactions. */
				uint32_t w[5];

				if (spibone_read_words_locked(
					    CSR_AES67_CSR_WALLCLOCK_SECONDS_IN_LO_ADDR,
					    w, ARRAY_SIZE(w)) < 0) {
					continue;
				}
				wc_sec = ((uint64_t)(w[1] & 0xFFFF) << 32) | w[0];
				sec = w[3];
				nsec = w[4];
			} else {
				(void)spibone_read_locked(
					CSR_AES67_CSR_TX_TIMESTAMP_SEC_IN_ADDR, &sec);
				(void)spibone_read_locked(
					CSR_AES67_CSR_TX_TIMESTAMP_NSEC_IN_ADDR, &nsec);
			}
			if (sec != pre_sec || nsec != pre_nsec) {
				fresh = true;
				break;
			}
		}

		if (!fresh) {
			/* Frame not on the wire in time (or its capture never
			 * reached the latch) — report a null timestamp: the PTP
			 * stack treats it as "no timestamp available" and
			 * discards the exchange, keeping the last good path
			 * delay. */
			LOG_WRN("TX timestamp stale after %d polls (latch %u/%u) - invalidating exchange",
				i, pre_sec & 0xF, pre_nsec & 0x3FFFFFFF);
			tx_ts.second = 0;
			tx_ts.nanosecond = 0;
			STAT_INC(tx_ts_stale);
		} else {
			STAT_INC(tx_ts_ok);
			if (AES67_TX_TS_BLOCK) {
				aes67_ptp_expand(wc_sec, (uint8_t)(sec & 0xF),
						 nsec & 0x3FFFFFFF, &tx_ts);
			} else {
				aes67_ptp_reconstruct((uint8_t)(sec & 0xF),
						      nsec & 0x3FFFFFFF, &tx_ts);
			}
			/* Temporary SW-PTP bring-up diagnostics. */
			LOG_DBG("TXTS report %llu.%09u (raw sec=%u nsec=%u, pre=%u/%u, polls=%d)",
				tx_ts.second, tx_ts.nanosecond, sec & 0xF,
				nsec & 0x3FFFFFFF, pre_sec & 0xF,
				pre_nsec & 0x3FFFFFFF, i);
		}
		net_pkt_set_timestamp(pkt, &tx_ts);
		net_if_add_tx_timestamp(pkt);
	}
#endif

	spibone_bus_unlock();
	return ret;
}

static void eth_spi_tx_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct eth_spi_data *data = dev->data;
	struct net_pkt *pkt = NULL;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		k_msgq_get(&eth_spi_tx_queue, &pkt, K_FOREVER);

		size_t len = net_pkt_get_len(pkt);

		if (len < 14 || len > sizeof(data->tx_buf)) {
			LOG_ERR("TX invalid len %zu", len);
			net_pkt_unref(pkt);
			continue;
		}
		if (net_pkt_read(pkt, data->tx_buf, len) < 0) {
			LOG_ERR("TX net_pkt_read failed");
			net_pkt_unref(pkt);
			continue;
		}

		int ret = eth_spi_tx_frame(data, pkt, len);

		if (ret < 0) {
			STAT_INC(tx_err);
			LOG_ERR("TX failed: %d (len=%zu)", ret, len);
		} else {
			STAT_INC(tx_frames);
			LOG_DBG("TX %zu bytes", len);
		}
		net_pkt_unref(pkt);
	}
}

#if !ETH_SPI_HAS_IRQ_GPIO
/* Without an IRQ line we poll the eth_buf rx_ready register every
 * CONFIG_ETH_SPI_POLL_INTERVAL_MS. The RX thread is woken on the rising
 * edge — equivalent to the IRQ path's "one wake per frame". */
static void eth_spi_poll_thread(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct eth_spi_data *data = dev->data;
	bool prev_avail = false;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (1) {
		k_msleep(CONFIG_ETH_SPI_POLL_INTERVAL_MS);

		uint32_t ready;

		if (spibone_read(CSR_ETH_BUF_RX_READY_ADDR, &ready) < 0) {
			continue;
		}
		bool avail = (ready & 0x01) != 0;

		if (avail && !prev_avail) {
			k_sem_give(&data->rx_sem);
		}
		prev_avail = avail;
	}
}
#endif /* !ETH_SPI_HAS_IRQ_GPIO */

static int eth_spi_send(const struct device *dev, struct net_pkt *pkt)
{
	ARG_UNUSED(dev);

	/* Keep the packet alive across the queue hand-off — see eth_litex for
	 * the reasoning. */
	net_pkt_ref(pkt);
	if (k_msgq_put(&eth_spi_tx_queue, &pkt, K_NO_WAIT) != 0) {
		net_pkt_unref(pkt);
		LOG_WRN("TX queue full, dropping (%zu bytes)", net_pkt_get_len(pkt));
		return -ENOMEM;
	}
	return 0;
}

/* ---- Link supervision ---- */

/* Runs on the system workqueue, deliberately: net_if_carrier_on/off() drags a
 * long chain through the network stack (IGMP joins/leaves for every group the
 * node has joined, TCP teardown, IPv6 stop — all of which transmit). That
 * chain wants the workqueue's cooperative priority and its stack, which is
 * sized for it (CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE in prj.conf). Do not move
 * this to a thread of its own without giving it the same room. */
static void eth_spi_link_work(struct k_work *work)
{
	struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
	struct eth_spi_data *data = CONTAINER_OF(dwork, struct eth_spi_data, link_work);

	if (!data->iface) {
		goto out;
	}

	uint32_t st = fpga_hal_read_status();
	bool up = (st & FPGA_HAL_ETH_LINK_UP) != 0;

	if (up && !data->link_up) {
		data->link_up = true;
		LOG_INF("Ethernet link up");
		net_if_carrier_on(data->iface);
	} else if (!up && data->link_up) {
		data->link_up = false;
		LOG_INF("Ethernet link down");
		net_if_carrier_off(data->iface);
	}

out:
	k_work_schedule(dwork, K_MSEC(500));
}

/* ---- Zephyr ethernet API ---- */

static void eth_spi_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct eth_spi_data *data = dev->data;

	data->iface = iface;
	ethernet_init(iface);

	/* Locally-administered fallback MAC, used only until main() has loaded
	 * the stored configuration: it then derives the real address from the
	 * product serial (aes67_config_build_mac) and re-applies it here. This
	 * default matches the derived value for the default serial "0001".
	 * The FPGA learns the final address via the HAL-level `write_mac`. */
	data->mac_addr[0] = 0x02;
	data->mac_addr[1] = 0xAA;
	data->mac_addr[2] = 0xE6;
	data->mac_addr[3] = 0x70;
	data->mac_addr[4] = 0x00;
	data->mac_addr[5] = 0x01;

	net_if_set_link_addr(iface, data->mac_addr, sizeof(data->mac_addr),
			     NET_LINK_ETHERNET);

	(void)fpga_hal_write_mac(data->mac_addr);

	LOG_INF("MAC %02x:%02x:%02x:%02x:%02x:%02x",
		data->mac_addr[0], data->mac_addr[1], data->mac_addr[2],
		data->mac_addr[3], data->mac_addr[4], data->mac_addr[5]);
}

static enum ethernet_hw_caps eth_spi_get_capabilities(const struct device *dev,
					struct net_if *iface)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(iface);

	/* PTP capability is no longer a hw_caps flag: the stack asks
	 * get_ptp_clock() (below), which keys off the loaded gateware. */
	return ETHERNET_LINK_100BASE;
}

#ifdef CONFIG_AES67_PTP_SOFTWARE
static const struct device *eth_spi_get_ptp_clock(const struct device *dev,
						   struct net_if *iface)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(iface);

	/* NULL keeps the Zephyr PTP stack away from this interface when the
	 * gateware runs hardware PTP (its ptp_clock_init() then bails out). */
	return fpga_hal_ptp_in_software() ? aes67_ptp_clock_device() : NULL;
}
#endif

static const struct ethernet_api eth_spi_api = {
	.iface_api.init   = eth_spi_iface_init,
	.get_capabilities = eth_spi_get_capabilities,
#ifdef CONFIG_AES67_PTP_SOFTWARE
	.get_ptp_clock    = eth_spi_get_ptp_clock,
#endif
	.send             = eth_spi_send,
};

/* ---- Init ---- */

static int eth_spi_init(const struct device *dev)
{
	struct eth_spi_data *data = dev->data;
	const struct eth_spi_config *cfg = dev->config;

	data->dev = dev;
	k_sem_init(&data->rx_sem, 0, 1);

	if (spibone_get_dev() == NULL || !device_is_ready(spibone_get_dev())) {
		LOG_ERR("spibone bus driver not available");
		return -ENODEV;
	}

	/* Release a possibly stale RX buffer, clear the pending event, then
	 * enable the RX-ready event so mcu_irq_o follows it. This only reaches
	 * an FPGA that is already configured (warm start, self-configuring
	 * board); the RX thread arms the event matching the bitstream once
	 * main() has loaded system_cfg (eth_spi_arm_events()). */
	spibone_bus_lock();
	(void)spibone_write_locked(CSR_ETH_BUF_RX_ACK_ADDR, 1);
	(void)spibone_write_locked(CSR_ETH_BUF_RX_ACK_ADDR, 0);
	(void)spibone_write_locked(CSR_ETH_BUF_EV_PENDING_ADDR, ETH_BUF_EV_RX_READY);
	(void)spibone_write_locked(CSR_ETH_BUF_EV_ENABLE_ADDR, ETH_BUF_EV_RX_READY);
	spibone_bus_unlock();

#if ETH_SPI_HAS_IRQ_GPIO
	if (!gpio_is_ready_dt(&cfg->irq_gpio)) {
		LOG_ERR("IRQ GPIO %s not ready", cfg->irq_gpio.port->name);
		return -ENODEV;
	}
	gpio_pin_configure_dt(&cfg->irq_gpio, GPIO_INPUT);
	gpio_init_callback(&data->irq_cb, eth_spi_irq_handler,
			   BIT(cfg->irq_gpio.pin));
	gpio_add_callback(cfg->irq_gpio.port, &data->irq_cb);
	/* Edge-triggered; the RX thread drains until the FPGA reports the
	 * ring empty, which covers frames that arrived while the line stayed
	 * asserted (no fresh edge) — see "IRQ source" above. */
	gpio_pin_interrupt_configure_dt(&cfg->irq_gpio,
					(cfg->irq_gpio.dt_flags & GPIO_ACTIVE_LOW)
						? GPIO_INT_EDGE_FALLING
						: GPIO_INT_EDGE_RISING);
	LOG_INF("IRQ on %s pin %d (edge)", cfg->irq_gpio.port->name, cfg->irq_gpio.pin);

	/* The line may already be asserted at boot (frame queued before
	 * we configured the IRQ), and an edge trigger only fires on
	 * transitions — so kick the RX thread once if needed. */
	if (gpio_pin_get_dt(&cfg->irq_gpio) == 1) {
		k_sem_give(&data->rx_sem);
	}
#else
	ARG_UNUSED(cfg);
	LOG_INF("no IRQ GPIO - falling back to %dms polling",
		CONFIG_ETH_SPI_POLL_INTERVAL_MS);
#endif

	/* Preemptible priorities — the SPI transport can (rarely) stall on a
	 * hung bus, and we never want that to freeze the shell or the rest
	 * of the system. COOP would do exactly that. */
	k_thread_create(&data->rx_thread, data->rx_stack,
			CONFIG_ETH_SPI_RX_STACK_SIZE,
			eth_spi_rx_thread, (void *)dev, NULL, NULL,
			K_PRIO_PREEMPT(7), 0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, "eth_spi_rx");

	k_thread_create(&data->tx_thread, data->tx_stack,
			CONFIG_ETH_SPI_RX_STACK_SIZE,
			eth_spi_tx_thread, (void *)dev, NULL, NULL,
			K_PRIO_PREEMPT(8), 0, K_NO_WAIT);
	k_thread_name_set(&data->tx_thread, "eth_spi_tx");

#if !ETH_SPI_HAS_IRQ_GPIO
	k_thread_create(&data->poll_thread, data->poll_stack,
			K_KERNEL_STACK_SIZEOF(data->poll_stack),
			eth_spi_poll_thread, (void *)dev, NULL, NULL,
			K_PRIO_PREEMPT(9), 0, K_NO_WAIT);
	k_thread_name_set(&data->poll_thread, "eth_spi_poll");
#endif

	k_work_init_delayable(&data->link_work, eth_spi_link_work);
	k_work_schedule(&data->link_work, K_MSEC(100));

	LOG_INF("eth_spi init complete (spibone transport)");
	return 0;
}

ETH_NET_DEVICE_INIT(eth_spi0, "eth_spi0",
		    eth_spi_init, NULL,
		    &eth_spi_data_0, &eth_spi_cfg_0,
		    CONFIG_ETH_SPI_INIT_PRIORITY, &eth_spi_api,
		    NET_ETH_MTU);

const struct device *eth_spi_get_dev(void)
{
	return DEVICE_GET(eth_spi0);
}

#ifdef CONFIG_ETH_SPI_STATS
static int cmd_ethspi(const struct shell *sh, size_t argc, char **argv)
{
	if (argc > 1 && strcmp(argv[1], "clear") == 0) {
		memset(&eth_spi_stats, 0, sizeof(eth_spi_stats));
		return 0;
	}
	shell_print(sh, "handshake: %s",
		    eth_litex_buf_fast() ? "single access" : "legacy");
	shell_print(sh, "rx: frames %u  fcs checked %u bad %u  len bad %u  "
		    "bus err %u  alloc fail %u  ptp ts %u  ring drops seen %u",
		    eth_spi_stats.rx_frames, eth_spi_stats.rx_fcs_checked,
		    eth_spi_stats.rx_fcs_bad, eth_spi_stats.rx_len_bad,
		    eth_spi_stats.rx_bus_err, eth_spi_stats.rx_alloc_fail,
		    eth_spi_stats.rx_ptp_ts, eth_spi_stats.rx_ovf_seen);
	shell_print(sh, "tx: frames %u  err %u  done timeout %u  ts ok %u "
		    "stale %u", eth_spi_stats.tx_frames, eth_spi_stats.tx_err,
		    eth_spi_stats.tx_done_timeout, eth_spi_stats.tx_ts_ok,
		    eth_spi_stats.tx_ts_stale);
	if (eth_spi_stats.rx_fcs_bad != 0) {
		shell_print(sh, "last bad FCS: len %u calc %08x read %08x",
			    eth_spi_stats.bad_len, eth_spi_stats.bad_fcs_calc,
			    eth_spi_stats.bad_fcs_read);
		shell_hexdump(sh, eth_spi_stats.bad_head,
			      sizeof(eth_spi_stats.bad_head));
	}
	return 0;
}

SHELL_CMD_ARG_REGISTER(ethspi, NULL,
		       "eth_spi RX/TX statistics. Usage: ethspi [clear]",
		       cmd_ethspi, 1, 1);
#endif /* CONFIG_ETH_SPI_STATS */
