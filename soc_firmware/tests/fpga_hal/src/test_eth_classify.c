/*
 * Unit tests for the PTP event-message classifier the Ethernet drivers use
 * to decide which RX frames get a hardware timestamp
 * (eth_litex_is_ptp_event(), drivers/eth_litex/eth_litex.h).
 *
 * On software-PTP gateware every RX frame carries the timestamp trailer,
 * but turning it into a full timestamp costs wallclock reads over the bus,
 * so only PTP event messages get one. A false negative here starves the
 * PTP servo of Sync/Delay_Req timestamps; a false positive only costs bus
 * time.
 */

#include <zephyr/ztest.h>
#include <string.h>

#include "eth_litex/eth_litex.h"

/* Ethernet header (+ optional VLAN tag), returns the payload offset. */
static size_t eth_hdr(uint8_t *f, uint16_t ethertype, bool vlan)
{
	size_t off = 12;

	memset(f, 0x11, 12);
	if (vlan) {
		f[off++] = 0x81;
		f[off++] = 0x00;
		f[off++] = 0x00;
		f[off++] = 0x05;
	}
	f[off++] = (uint8_t)(ethertype >> 8);
	f[off++] = (uint8_t)ethertype;
	return off;
}

/* IPv4 + UDP header with the given IHL (in 32-bit words), returns the
 * offset of the UDP payload. */
static size_t udp_hdr(uint8_t *f, size_t off, uint8_t ihl, uint8_t proto,
		      uint16_t frag, uint16_t dport)
{
	memset(&f[off], 0, (size_t)ihl * 4 + 8);
	f[off] = 0x40 | ihl;
	f[off + 6] = (uint8_t)(frag >> 8);
	f[off + 7] = (uint8_t)frag;
	f[off + 9] = proto;
	off += (size_t)ihl * 4;
	f[off + 2] = (uint8_t)(dport >> 8);
	f[off + 3] = (uint8_t)dport;
	return off + 8;
}

static size_t ptp_hdr(uint8_t *f, size_t off, uint8_t msg_type, uint8_t ver)
{
	memset(&f[off], 0, 34);
	f[off] = msg_type;      /* transportSpecific = 0 */
	f[off + 1] = ver;
	return off + 34;
}

ZTEST(eth_classify, test_l2_event_and_general)
{
	uint8_t f[128];
	size_t n;

	/* Sync (0), Delay_Req (1), Pdelay_Req (2), Pdelay_Resp (3): event */
	for (uint8_t t = 0; t <= 3; t++) {
		n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), t, 2);
		zassert_true(eth_litex_is_ptp_event(f, n), "type %u", t);
	}
	/* Follow_Up (8), Delay_Resp (9), Announce (0xB): general */
	n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), 0x8, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));
	n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), 0x9, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));
	n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), 0xB, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));

	/* transportSpecific nibble must not disturb the type */
	n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), 0x10, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));

	/* PTPv1 is not ours */
	n = ptp_hdr(f, eth_hdr(f, 0x88F7, false), 0, 1);
	zassert_false(eth_litex_is_ptp_event(f, n));
}

ZTEST(eth_classify, test_udp_event_port_only)
{
	uint8_t f[128];
	size_t off, n;

	/* UDP 319 = event port */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0, 319);
	n = ptp_hdr(f, off, 0, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));

	/* UDP 320 = general port (Announce, Follow_Up) */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0, 320);
	n = ptp_hdr(f, off, 0xB, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));

	/* RTP audio and other UDP */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0, 5004);
	n = ptp_hdr(f, off, 0, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));

	/* TCP to port 319 is not PTP */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 6, 0, 319);
	n = ptp_hdr(f, off, 0, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));

	/* IP options move the UDP header */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 7, 17, 0, 319);
	n = ptp_hdr(f, off, 1, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));

	/* A later fragment has no UDP header at that position */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0x0010, 319);
	n = ptp_hdr(f, off, 0, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));
	/* ... while DF / MF flags alone do not matter */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0x4000, 319);
	n = ptp_hdr(f, off, 0, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));
}

ZTEST(eth_classify, test_vlan_tagged)
{
	uint8_t f[128];
	size_t off, n;

	n = ptp_hdr(f, eth_hdr(f, 0x88F7, true), 0, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));

	off = udp_hdr(f, eth_hdr(f, 0x0800, true), 5, 17, 0, 319);
	n = ptp_hdr(f, off, 1, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));
}

ZTEST(eth_classify, test_other_and_truncated_frames)
{
	uint8_t f[128];
	size_t off, n;

	/* ARP, IPv6 */
	n = ptp_hdr(f, eth_hdr(f, 0x0806, false), 0, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));
	n = ptp_hdr(f, eth_hdr(f, 0x86DD, false), 0, 2);
	zassert_false(eth_litex_is_ptp_event(f, n));

	/* Every truncation of a valid event frame must be rejected without
	 * reading past the given length (run under the stack canaries /
	 * with a poisoned tail to make an over-read visible as a wrong
	 * verdict). */
	off = udp_hdr(f, eth_hdr(f, 0x0800, true), 5, 17, 0, 319);
	n = ptp_hdr(f, off, 0, 2);
	zassert_true(eth_litex_is_ptp_event(f, n));
	for (size_t cut = 0; cut < off + 2; cut++) {
		uint8_t g[128];

		memset(g, 0xFF, sizeof(g));
		memcpy(g, f, cut);
		zassert_false(eth_litex_is_ptp_event(g, cut), "cut %zu", cut);
	}

	/* Bogus IHL */
	off = udp_hdr(f, eth_hdr(f, 0x0800, false), 5, 17, 0, 319);
	n = ptp_hdr(f, off, 0, 2);
	f[14] = 0x44;
	zassert_false(eth_litex_is_ptp_event(f, n));
}

ZTEST_SUITE(eth_classify, NULL, NULL, NULL, NULL, NULL);
