//! RX / TX audio stream configuration.
//!
//! Stream parameters do not live in CSRs but in two write-only configuration
//! RAMs exposed as memory regions: `tx_stream_cfg` and `rx_stream_cfg`. Each
//! RAM holds up to 8 streams of 32 bytes (`stream_id * 32`); a 32-bit word write
//! delivers one byte (bits 7:0) to RAM address `byte_offset >> 2`.
//!
//! The byte layout mirrors the on-target firmware
//! (`soc_firmware/app/drivers/eth_litex/eth_litex.c`):
//!
//! TX stream (28 bytes):
//! ```text
//!   0      stream_id (0..7)
//!   1..4   destination IP (a.b.c.d)
//!   5      channel count
//!   6      samples per packet
//!   7..14  channel IDs (up to 8)
//!   15     reserved
//!   16..19 SSRC (big-endian)
//!   20..25 destination MAC (first octet on the wire first)
//!   26..27 destination UDP port (big-endian)
//! ```
//!
//! The gateware puts the destination MAC and UDP port into the packet exactly
//! as written here; it derives neither of them from the destination IP.
//!
//! RX stream (17 bytes):
//! ```text
//!   0..3   destination IP (a.b.c.d)
//!   4..5   destination UDP port (big-endian)
//!   6..13  output channel map (up to 8)
//!   14     channel count
//!   15     output delay (samples; register value = delay + 2*spp)
//!   16     samples per channel per packet
//! ```
//!
//! The RAMs are write-only, so there is no stream read-back / export.

use std::net::Ipv4Addr;

use aes67_transport::Transport;

use crate::device::Device;
use crate::status::SystemCfg;
use crate::ConfigError;

/// Region names in the LiteX CSR map.
const REGION_TX: &str = "tx_stream_cfg";
const REGION_RX: &str = "rx_stream_cfg";

/// Maximum number of streams per direction the config RAM address space can
/// hold (10-bit RAM address, 32 bytes per slot) and channels per stream. How
/// many slots a bitstream implements is `system_cfg_{rx,tx}.max_streams`.
pub const MAX_STREAMS: u8 = 32;
pub const MAX_CHANNELS: usize = 8;

/// Bytes per stream slot in either config RAM (`stream_id * SLOT_BYTES`).
const SLOT_BYTES: usize = 32;

/// Destination UDP port of every transmit stream (AES67 default RTP port).
const TX_RTP_PORT: u16 = 5004;

/// Offset of `samples per packet` in a TX slot. Writing it switches the
/// stream on (>= 5) or off (0), so it is written first as 0 and last as its
/// value: the gateware never sends from a half-written slot.
const TX_OFF_SPP: usize = 6;

/// A transmit (sender) audio stream.
#[derive(Debug, Clone)]
pub struct TxStream {
    /// Stream slot (0..7).
    pub id: u8,
    /// Destination (multicast) IPv4 address.
    pub dst_ip: Ipv4Addr,
    /// Channel count. Defaults to `ch_ids.len()` when omitted/zero.
    pub channels: Option<u8>,
    /// Samples per RTP packet per channel.
    pub samples_per_packet: u8,
    /// Source channel IDs routed into this stream (up to 8).
    pub ch_ids: Vec<u8>,
    /// RTP SSRC (must match the SDP announcement).
    pub ssrc: u32,
    /// Session name announced over SAP/SDP. Metadata only — it is not part of the
    /// FPGA RAM layout (see [`encode`](TxStream::encode)); `None` ⇒ daemon default.
    pub name: Option<String>,
}

/// A receive audio stream.
#[derive(Debug, Clone)]
pub struct RxStream {
    /// Stream slot (0..7).
    pub id: u8,
    /// Destination (multicast) IPv4 address to subscribe to.
    pub dst_ip: Ipv4Addr,
    /// Destination UDP port.
    pub dst_port: u16,
    /// Output channel map: output channel for each input channel (up to 8).
    pub ch_map: Vec<u8>,
    /// Channel count. Defaults to `ch_map.len()` when omitted/zero.
    pub channels: Option<u8>,
    /// Output delay in samples.
    pub output_delay: u8,
    /// Samples per channel per packet.
    pub samples_per_channel: u8,
    /// Human-readable stream name (from the SAP/SDP `s=` line when subscribed via
    /// discovery). Metadata only — it is not part of the FPGA RAM layout (see
    /// [`encode`](RxStream::encode)); `None` for a manually configured stream.
    pub name: Option<String>,
}

impl TxStream {
    /// Encode to the 28-byte RAM image, validating ranges.
    fn encode(&self) -> Result<[u8; 28], ConfigError> {
        if self.id >= MAX_STREAMS {
            return Err(ConfigError::Unsupported(format!(
                "tx stream id {} out of range (0..{})",
                self.id,
                MAX_STREAMS - 1
            )));
        }
        if self.ch_ids.len() > MAX_CHANNELS {
            return Err(ConfigError::Unsupported(format!(
                "tx stream {} has {} channel IDs (max {MAX_CHANNELS})",
                self.id,
                self.ch_ids.len()
            )));
        }
        let channels = self
            .channels
            .filter(|&c| c != 0)
            .unwrap_or(self.ch_ids.len() as u8);

        let mut buf = [0u8; 28];
        buf[0] = self.id;
        buf[1..5].copy_from_slice(&self.dst_ip.octets());
        buf[5] = channels;
        buf[6] = self.samples_per_packet;
        for (i, &ch) in self.ch_ids.iter().enumerate() {
            buf[7 + i] = ch;
        }
        // byte 15 reserved
        buf[16..20].copy_from_slice(&self.ssrc.to_be_bytes());
        // Destination MAC: a multicast group maps onto its Ethernet group MAC
        // 01:00:5E + low 23 bits of the IP (RFC 1112). A unicast destination
        // would need the resolved next-hop MAC, which is not supported: the
        // MAC stays 00:00:00:00:00:00.
        if self.dst_ip.is_multicast() {
            let ip = self.dst_ip.octets();
            buf[20..26].copy_from_slice(&[0x01, 0x00, 0x5e, ip[1] & 0x7f, ip[2], ip[3]]);
        }
        buf[26..28].copy_from_slice(&TX_RTP_PORT.to_be_bytes());
        Ok(buf)
    }
}

impl RxStream {
    /// Encode to the 17-byte RAM image, validating ranges.
    fn encode(&self) -> Result<[u8; 17], ConfigError> {
        if self.id >= MAX_STREAMS {
            return Err(ConfigError::Unsupported(format!(
                "rx stream id {} out of range (0..{})",
                self.id,
                MAX_STREAMS - 1
            )));
        }
        if self.ch_map.len() > MAX_CHANNELS {
            return Err(ConfigError::Unsupported(format!(
                "rx stream {} has {} channel map entries (max {MAX_CHANNELS})",
                self.id,
                self.ch_map.len()
            )));
        }
        let channels = self
            .channels
            .filter(|&c| c != 0)
            .unwrap_or(self.ch_map.len() as u8);

        let mut buf = [0u8; 17];
        buf[0..4].copy_from_slice(&self.dst_ip.octets());
        buf[4..6].copy_from_slice(&self.dst_port.to_be_bytes());
        for (i, &ch) in self.ch_map.iter().enumerate() {
            buf[6 + i] = ch;
        }
        buf[14] = channels;
        // The gateware register wants the playout delay offset by two
        // packet lengths; the struct field stays in user units.
        buf[15] = (u16::from(self.output_delay)
            + 2 * u16::from(self.samples_per_channel))
        .min(u16::from(u8::MAX)) as u8;
        buf[16] = self.samples_per_channel;
        Ok(buf)
    }
}

/// Stream configuration operations layered over a [`Device`].
pub trait Aes67Streams {
    /// Configure a transmit stream.
    fn write_tx_stream(&mut self, stream: &TxStream) -> Result<(), ConfigError>;
    /// Configure a receive stream.
    fn write_rx_stream(&mut self, stream: &RxStream) -> Result<(), ConfigError>;
    /// Tear down a transmit stream: zero its config slot so the gateware stops
    /// sending it (`samples_per_packet` = 0 marks the slot inactive).
    fn clear_tx_stream(&mut self, id: u8) -> Result<(), ConfigError>;
    /// Tear down a receive stream: zero its config slot so no incoming packet
    /// matches (cleared destination IP/port). The caller is responsible for
    /// dropping the corresponding IGMP multicast membership.
    fn clear_rx_stream(&mut self, id: u8) -> Result<(), ConfigError>;
}

impl<T: Transport> Aes67Streams for Device<T> {
    fn write_tx_stream(&mut self, stream: &TxStream) -> Result<(), ConfigError> {
        let buf = stream.encode()?;
        check_slot_implemented(self, "tx", stream.id)?;
        // stream off, everything else, stream on (see TX_OFF_SPP)
        write_stream_ram(self, REGION_TX, stream.id, TX_OFF_SPP, &[0])?;
        write_stream_ram(self, REGION_TX, stream.id, 0, &buf[..TX_OFF_SPP])?;
        write_stream_ram(self, REGION_TX, stream.id, TX_OFF_SPP + 1, &buf[TX_OFF_SPP + 1..])?;
        write_stream_ram(self, REGION_TX, stream.id, TX_OFF_SPP, &buf[TX_OFF_SPP..=TX_OFF_SPP])
    }

    fn write_rx_stream(&mut self, stream: &RxStream) -> Result<(), ConfigError> {
        let buf = stream.encode()?;
        check_slot_implemented(self, "rx", stream.id)?;
        write_stream_ram(self, REGION_RX, stream.id, 0, &buf)
    }

    fn clear_tx_stream(&mut self, id: u8) -> Result<(), ConfigError> {
        // stream off first (see TX_OFF_SPP), then the rest of the slot
        if id < MAX_STREAMS {
            write_stream_ram(self, REGION_TX, id, TX_OFF_SPP, &[0])?;
        }
        clear_stream_ram(self, REGION_TX, id)
    }

    fn clear_rx_stream(&mut self, id: u8) -> Result<(), ConfigError> {
        clear_stream_ram(self, REGION_RX, id)
    }
}

/// Reject a slot the loaded gateware does not implement. The config RAM always
/// has room for [`MAX_STREAMS`] slots, but the bitstream may be built with
/// fewer (`system_cfg_{rx,tx}.max_streams`); a write past that is silently
/// ignored by the FPGA. Gateware without the `system_cfg` CSRs is not checked.
/// Clearing is never checked, so stale persisted slots can still be removed.
fn check_slot_implemented<T: Transport>(
    dev: &mut Device<T>,
    dir: &str,
    stream_id: u8,
) -> Result<(), ConfigError> {
    let Some(cfg) = SystemCfg::read(dev)? else {
        return Ok(());
    };
    let max = if dir == "rx" { cfg.rx.max_streams } else { cfg.tx.max_streams };
    if stream_id >= max {
        return Err(ConfigError::Unsupported(format!(
            "{dir} stream slot {stream_id} not implemented by the loaded gateware \
             ({max} {dir} slot(s), system_cfg_{dir}.max_streams)"
        )));
    }
    Ok(())
}

/// Zero a stream's whole 32-byte config slot, disabling it. For TX this clears
/// `samples_per_packet` (offset 6), which the gateware uses as the active flag;
/// for RX it clears the destination IP/port, so no incoming packet matches.
fn clear_stream_ram<T: Transport>(
    dev: &mut Device<T>,
    region: &str,
    stream_id: u8,
) -> Result<(), ConfigError> {
    if stream_id >= MAX_STREAMS {
        return Err(ConfigError::Unsupported(format!(
            "stream id {stream_id} out of range (0..{})",
            MAX_STREAMS - 1
        )));
    }
    write_stream_ram(dev, region, stream_id, 0, &[0u8; SLOT_BYTES])
}

/// Write `buf` into a stream config RAM at slot `stream_id`, from byte `offset`
/// of the slot on: one byte per 32-bit word, RAM address
/// `stream_id*32 + offset + i`, byte address `base + (ram_addr << 2)`.
fn write_stream_ram<T: Transport>(
    dev: &mut Device<T>,
    region: &str,
    stream_id: u8,
    offset: usize,
    buf: &[u8],
) -> Result<(), ConfigError> {
    let (base, size) = dev.map().region(region).ok_or_else(|| {
        ConfigError::Unsupported(format!(
            "memory region '{region}' not in CSR map — wrong build? \
             (need the aes67_bridge map with stream config RAMs)"
        ))
    })?;
    let base_addr = stream_id as u32 * 32 + offset as u32;
    // Older gateware maps only 8 slots (256 words); never poke past the region.
    if (base_addr + buf.len() as u32) << 2 > size {
        return Err(ConfigError::Unsupported(format!(
            "stream slot {stream_id} is outside memory region '{region}' \
             ({size} bytes) of the loaded gateware"
        )));
    }
    for (i, &b) in buf.iter().enumerate() {
        let ram_addr = base_addr + i as u32;
        dev.poke(base + (ram_addr << 2), b as u32)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tx_encoding_matches_firmware_layout() {
        let s = TxStream {
            id: 3,
            dst_ip: Ipv4Addr::new(239, 69, 1, 2),
            channels: None,
            samples_per_packet: 48,
            ch_ids: vec![0, 1],
            ssrc: 0x1234_5678,
            name: None,
        };
        let b = s.encode().unwrap();
        assert_eq!(b[0], 3);
        assert_eq!(&b[1..5], &[239, 69, 1, 2]);
        assert_eq!(b[5], 2); // derived from ch_ids.len()
        assert_eq!(b[6], 48);
        assert_eq!(&b[7..9], &[0, 1]);
        assert_eq!(&b[16..20], &[0x12, 0x34, 0x56, 0x78]);
        assert_eq!(&b[20..26], &[0x01, 0x00, 0x5e, 69, 1, 2]); // group MAC of 239.69.1.2
        assert_eq!(&b[26..28], &[0x13, 0x8c]); // 5004 big-endian
    }

    #[test]
    fn tx_group_mac_uses_low_23_bits_of_ip() {
        let mut s = TxStream {
            id: 0,
            dst_ip: Ipv4Addr::new(239, 197, 1, 2),
            channels: None,
            samples_per_packet: 48,
            ch_ids: vec![0],
            ssrc: 0,
            name: None,
        };
        assert_eq!(&s.encode().unwrap()[20..26], &[0x01, 0x00, 0x5e, 69, 1, 2]);
        s.dst_ip = Ipv4Addr::new(192, 168, 1, 2); // unicast: no MAC
        assert_eq!(&s.encode().unwrap()[20..26], &[0; 6]);
    }

    #[test]
    fn rx_encoding_matches_firmware_layout() {
        let s = RxStream {
            id: 0,
            dst_ip: Ipv4Addr::new(239, 69, 2, 1),
            dst_port: 5004,
            ch_map: vec![0, 1, 2],
            channels: Some(3),
            output_delay: 16,
            samples_per_channel: 48,
            name: None,
        };
        let b = s.encode().unwrap();
        assert_eq!(&b[0..4], &[239, 69, 2, 1]);
        assert_eq!(&b[4..6], &[0x13, 0x8c]); // 5004 big-endian
        assert_eq!(&b[6..9], &[0, 1, 2]);
        assert_eq!(b[14], 3);
        assert_eq!(b[15], 16 + 2 * 48); // register value = delay + 2*spp
        assert_eq!(b[16], 48);
    }

    #[test]
    fn rejects_out_of_range() {
        let s = TxStream {
            id: MAX_STREAMS,
            dst_ip: Ipv4Addr::UNSPECIFIED,
            channels: None,
            samples_per_packet: 0,
            ch_ids: vec![],
            ssrc: 0,
            name: None,
        };
        assert!(s.encode().is_err());
    }

    /// Minimal in-test Wishbone: a flat addr→word map (the shared `MockTransport`
    /// lives behind a feature this crate does not enable).
    #[derive(Default)]
    struct MapTransport(std::collections::HashMap<u32, u32>);
    impl aes67_transport::Transport for MapTransport {
        fn peek(&mut self, addr: u32) -> Result<u32, aes67_transport::TransportError> {
            Ok(*self.0.get(&addr).unwrap_or(&0))
        }
        fn poke(&mut self, addr: u32, value: u32) -> Result<(), aes67_transport::TransportError> {
            self.0.insert(addr, value);
            Ok(())
        }
    }

    /// Records every poke in order.
    #[derive(Default)]
    struct LogTransport(std::sync::Arc<std::sync::Mutex<Vec<(u32, u32)>>>);
    impl aes67_transport::Transport for LogTransport {
        fn peek(&mut self, _addr: u32) -> Result<u32, aes67_transport::TransportError> {
            Ok(0)
        }
        fn poke(&mut self, addr: u32, value: u32) -> Result<(), aes67_transport::TransportError> {
            self.0.lock().unwrap().push((addr, value));
            Ok(())
        }
    }

    #[test]
    fn tx_write_switches_the_stream_on_last() {
        use crate::device::Device;

        let map = crate::csr::CsrMap::from_csv(
            "csr_register,aes67_csr_scratch,0x0,1,rw\n\
             memory_region,tx_stream_cfg,0x1000,4096,linker\n",
        )
        .unwrap();
        let log = std::sync::Arc::default();
        let mut dev = Device::new(LogTransport(std::sync::Arc::clone(&log)), map);
        let stream = TxStream {
            id: 2,
            dst_ip: Ipv4Addr::new(239, 69, 1, 1),
            channels: Some(2),
            samples_per_packet: 48,
            ch_ids: vec![0, 1],
            ssrc: 0xdead_beef,
            name: None,
        };
        dev.write_tx_stream(&stream).unwrap();

        // samples per packet (the "stream on" byte): 0 first, its value last
        let spp_addr = 0x1000 + ((2 * 32 + TX_OFF_SPP as u32) << 2);
        let pokes = log.lock().unwrap().clone();
        assert_eq!(pokes.first(), Some(&(spp_addr, 0)));
        assert_eq!(pokes.last(), Some(&(spp_addr, 48)));
        assert_eq!(pokes.iter().filter(|p| p.0 == spp_addr).count(), 2);

        // and the slot ends up holding the encoded image
        let image = stream.encode().unwrap();
        for (i, &b) in image.iter().enumerate() {
            let addr = 0x1000 + ((2 * 32 + i as u32) << 2);
            let last = pokes.iter().rev().find(|p| p.0 == addr).unwrap();
            assert_eq!(last.1, b as u32, "byte {i}");
        }
    }

    #[test]
    fn clear_zeros_the_slot() {
        use crate::device::Device;

        let map = crate::csr::CsrMap::from_csv(
            "csr_register,aes67_csr_scratch,0x0,1,rw\n\
             memory_region,tx_stream_cfg,0x1000,4096,linker\n\
             memory_region,rx_stream_cfg,0x2000,4096,linker\n",
        )
        .unwrap();
        let mut dev = Device::new(MapTransport::default(), map);

        // Configure TX slot 2, then clear it; the active byte (offset 6,
        // samples_per_packet) and the destination IP must read back as zero.
        dev.write_tx_stream(&TxStream {
            id: 2,
            dst_ip: Ipv4Addr::new(239, 69, 1, 1),
            channels: Some(2),
            samples_per_packet: 48,
            ch_ids: vec![0, 1],
            ssrc: 0xdead_beef,
            name: None,
        })
        .unwrap();
        dev.clear_tx_stream(2).unwrap();

        let (base, _) = dev.map().region("tx_stream_cfg").unwrap();
        let slot = 2u32 * 32;
        for off in 0..SLOT_BYTES as u32 {
            assert_eq!(dev.peek(base + ((slot + off) << 2)).unwrap(), 0);
        }

        // Out-of-range id is rejected.
        assert!(dev.clear_rx_stream(MAX_STREAMS).is_err());
    }

    #[test]
    fn rejects_slots_the_gateware_does_not_implement() {
        use crate::device::Device;

        let map = crate::csr::CsrMap::from_csv(
            "csr_register,aes67_csr_system_cfg_flags,0x0,1,ro\n\
             csr_register,aes67_csr_system_cfg_rx,0x4,1,ro\n\
             csr_register,aes67_csr_system_cfg_tx,0x8,1,ro\n\
             memory_region,tx_stream_cfg,0x1000,1024,io\n\
             memory_region,rx_stream_cfg,0x2000,1024,io\n",
        )
        .unwrap();
        let mut bus = MapTransport::default();
        bus.0.insert(0x4, (8 << 8) | 2); // RX: 2 slots, 8 channels
        bus.0.insert(0x8, (8 << 8) | 1); // TX: 1 slot
        let mut dev = Device::new(bus, map);

        let rx = |id| RxStream {
            id,
            dst_ip: Ipv4Addr::new(239, 69, 2, 1),
            dst_port: 5004,
            ch_map: vec![0, 1],
            channels: None,
            output_delay: 0,
            samples_per_channel: 48,
            name: None,
        };
        assert!(dev.write_rx_stream(&rx(1)).is_ok());
        assert!(dev.write_rx_stream(&rx(2)).is_err());
        // Clearing an unimplemented slot is still allowed (stale config cleanup).
        assert!(dev.clear_rx_stream(5).is_ok());
    }
}
