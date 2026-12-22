-- Testbench for the audio transmit path: tx_sample_buffer.vhd + tx_router.vhd +
-- tx_transmitter.vhd, wired together by audio_tx_module.vhd.
--
-- Audio goes in the way it does on a board (serial TDM / I2S on TDM_INPUTS
-- pins, or the parallel bus), the RTP packets that come out on the MAC
-- interface are captured and checked, so every sample takes the real path:
-- input frontend -> sample RAM -> transmitter -> packet.
--
-- Every input sample carries a value that is unique per (media clock value of
-- its frame, input channel) with three different bytes, so byte order,
-- channel mapping and sample position errors all show up, and a sample that
-- was read before it was written (still holding the value of one ring
-- revolution earlier) shows up as well.
--
-- The input channels are split into streams of G_STREAM_CH channels (default:
-- at most 8, at least two streams), configured through the stream config RAM
-- with destination 239.69.2.<1 + stream>. Even streams send their channels in
-- order, odd streams in reverse order. Even streams get the group MAC of
-- their IP and port 5004, the way the host software writes them; odd streams
-- get the unrelated MAC 02:00:00:AA:BB:<stream> and port 6000 + stream, since
-- the transmitter has to send whatever the config holds.
--
-- Checked for G_PACKETS packets of every stream:
--
--  1. Payload: sample s of channel k in a packet with RTP timestamp T is the
--     input sample of frame T + s + OFFSET of the mapped input channel, L24,
--     MSB first. A TDM sample is stored under the media clock value of the
--     frame it arrives in, the parallel bus one value earlier (it is taken at
--     the frame-sync edge, when the media clock has just stepped, and stored
--     under the previous value), and the transmitter reads
--     READ_BACKOFF_SAMPLES = 1 sample behind the timestamp: OFFSET is -1 for
--     TDM input and 0 for the parallel bus.
--  2. Header: lengths, destination IP / MAC / UDP port, SSRC, IP header
--     checksum, UDP checksum (over the whole payload), sequence number + 1 and
--     timestamp + samples per packet from packet to packet.
--
-- The run ends with a hash over all packet bytes, to compare two versions of
-- the design byte for byte.
--
-- Clocks are generated the same way wallclock_clk_div.vhd generates them:
-- sys_clk-synchronous from an mclk counter; a frame is mclk_cnt 0..511, the
-- media clock steps at the 511 -> 0 wrap, fsclk_tdm is high for the first bit
-- clock period of a frame and fsclk_50 for its first half. The TDM source
-- changes its data with the rising bclk edge (the design samples on the
-- falling one).
--
-- Generics: G_TDM_INPUT = false selects the parallel bus. G_BCLK_BIT = 0 / 1 /
-- 2 gives the 256fs / 128fs / 64fs clock set with 8 / 4 / 2 channel slots per
-- pin (TDM8, TDM4, I2S), G_TDM_INPUTS the number of pins. G_SPP is the number
-- of samples per packet (at least 5, tx_router treats less as "stream off";
-- less than the ring depth of 64 samples).
-- G_MCLK_DIV is the number of sys_clk ticks per mclk
-- tick (5: 125 MHz, 4: 100 MHz sys_clk).
-- G_MAC_HOLD > 0 models other traffic on the port (PTP, CPU frames): the MAC
-- lets every packet wait for 0 .. G_MAC_HOLD clocks, a different time for each
-- packet. With several streams this moves the instant at which tx_router
-- takes a packet out of its queue across the whole sample period; timestamps
-- and payload have to stay the same. Use about a sample period (2500) and
-- more packets (G_PACKETS=40).
--
-- Run:
--   ghdl -a --std=08 ../packages/audioclks_pkg.vhd tx_sample_buffer.vhd tx_router.vhd tx_transmitter.vhd audio_tx_module.vhd tx_sample_buffer_tb.vhd
--   ghdl -e --std=08 tx_sample_buffer_tb
--   ghdl -r --std=08 tx_sample_buffer_tb --ieee-asserts=disable
--   ghdl -r --std=08 tx_sample_buffer_tb -gG_TDM_INPUT=false --ieee-asserts=disable
--   ghdl -r --std=08 tx_sample_buffer_tb -gG_BCLK_BIT=0 -gG_TDM_INPUTS=4 --ieee-asserts=disable
--   ghdl -r --std=08 tx_sample_buffer_tb -gG_BCLK_BIT=2 -gG_TDM_INPUTS=1 --ieee-asserts=disable
--   ghdl -r --std=08 tx_sample_buffer_tb -gG_STREAM_CH=3 -gG_TDM_INPUTS=3 -gG_SPP=7 --ieee-asserts=disable
--   ghdl -r --std=08 tx_sample_buffer_tb -gG_SPP=6 -gG_MAC_HOLD=2500 -gG_PACKETS=40 --ieee-asserts=disable

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

use work.audioclks_pkg.all;

entity tx_sample_buffer_tb is
    generic (
        G_TDM_INPUT  : boolean := true; -- false: parallel audio bus
        G_TDM_INPUTS : integer := 2;    -- TDM pins
        G_BCLK_BIT   : integer := 0;    -- 0: 256fs (TDM8), 1: 128fs (TDM4), 2: 64fs (I2S)
        G_SPP        : integer := 48;   -- samples per packet (per channel)
        G_STREAM_CH  : integer := 0;    -- channels per stream, 0: at most 8, at least two streams
        G_PACKETS    : integer := 3;    -- packets checked per stream
        G_METERING   : boolean := true; -- ENABLE_METERING of the design
        G_MCLK_DIV   : integer := 5;    -- sys_clk ticks per mclk tick: 5 = 125 MHz, 4 = 100 MHz sys_clk
        G_MAC_HOLD   : integer := 0     -- longest wait for the MAC, in clocks (differs per packet)
    );
end entity;

architecture sim of tx_sample_buffer_tb is

    constant BCLK_TICKS_C   : integer := 2 * 2**G_BCLK_BIT; -- mclk ticks per bclk period
    constant TDM_CHANNELS_C : integer := 512 / BCLK_TICKS_C / 32; -- channel slots per pin
    constant GLOBAL_CH_C    : integer := G_TDM_INPUTS * TDM_CHANNELS_C;
    constant SAMPLE_BITS_C  : integer := 24;
    constant DEPTH_C        : integer := 64; -- ring depth in samples

    function f_stream_ch return integer is
    begin
        if G_STREAM_CH > 0 then
            return G_STREAM_CH;
        elsif GLOBAL_CH_C > 16 then
            return 8;
        end if;
        return GLOBAL_CH_C / 2;
    end function;
    constant STREAM_CH_C : integer := f_stream_ch;          -- channels per stream
    constant STREAMS_C   : integer := GLOBAL_CH_C / STREAM_CH_C;

    -- see header, check 1
    constant READ_BACKOFF_C : integer := 1; -- READ_BACKOFF_SAMPLES of tx_transmitter
    function f_offset return integer is
    begin
        if G_TDM_INPUT then
            return 0 - READ_BACKOFF_C;
        end if;
        return 1 - READ_BACKOFF_C;
    end function;
    constant OFFSET_C : integer := f_offset;

    -- Destination MAC (octet i) and UDP port configured for a stream, see header
    function f_dst_mac(stream : integer; i : integer) return integer is
    begin
        if stream mod 2 = 0 then
            case i is
                when 0 => return 16#01#;
                when 1 => return 16#00#;
                when 2 => return 16#5E#;
                when 3 => return 69;
                when 4 => return 2;
                when others => return 1 + stream;
            end case;
        end if;
        case i is
            when 0 => return 16#02#;
            when 1 => return 16#00#;
            when 2 => return 16#00#;
            when 3 => return 16#AA#;
            when 4 => return 16#BB#;
            when others => return stream;
        end case;
    end function;
    function f_dst_port(stream : integer) return integer is
    begin
        if stream mod 2 = 0 then
            return 5004;
        end if;
        return 6000 + stream;
    end function;

    constant MCLK_DIV   : integer := G_MCLK_DIV;         -- sys_clk ticks per mclk tick (~24.6 MHz)
    constant CLK_PERIOD : time    := 40 ns / G_MCLK_DIV; -- sys_clk: 125 MHz (5) or 100 MHz (4)

    constant TDM_CONFIG_C : t_audio_clock_io_cfg := (
        data_is_valid_on_rising_bclk_edge => false,
        bits_are_right_shifted_to_fs => true,
        fs_is_one_bclk_high => false,
        fs_high_is_channel_2 => false,
        tdm_channels => TDM_CHANNELS_C
    );

    constant SRC_MAC_C : std_logic_vector(47 downto 0) := x"021122334455";
    constant SRC_IP_C  : std_logic_vector(31 downto 0) := x"C0A80164"; -- 192.168.1.100
    constant PKT_HEADER_C : integer := 14 + 20 + 8 + 12; -- ethernet + IP + UDP + RTP

    signal sys_clk : std_logic := '0';
    signal tx_clk  : std_logic := '0';
    signal reset_n : std_logic := '0';

    signal audioclks   : t_audio_clocks_selected := AUDIO_CLOCKS_RESET_SELECTED;
    signal fsclk_50    : std_logic := '0';
    signal mclk_cnt    : unsigned(8 downto 0) := (others => '0');
    signal mclk_divcnt : integer range 0 to MCLK_DIV - 1 := 0;
    signal media_clock : std_logic_vector(31 downto 0) := x"0000FFD0";

    signal tdm_in    : std_logic_vector(G_TDM_INPUTS - 1 downto 0) := (others => '0');
    signal audio_par : std_logic_vector(SAMPLE_BITS_C * GLOBAL_CH_C - 1 downto 0);

    signal cfg_wr_en   : std_logic := '0';
    signal cfg_wr_addr : std_logic_vector(9 downto 0) := (others => '0');
    signal cfg_wr_data : std_logic_vector(7 downto 0) := (others => '0');

    signal tx_en        : std_logic;
    signal tx_req       : std_logic;
    signal tx_data      : std_logic_vector(7 downto 0);
    signal tx_allow     : std_logic := '0';
    signal tx_byte_sent : std_logic := '0';

    -- Input sample of the frame with media clock value x on input channel gch.
    -- Three different bytes, MSB first on the wire.
    function f_sample(x : natural; gch : natural) return std_logic_vector is
        constant p : natural := x mod 65536;
    begin
        return std_logic_vector(to_unsigned((p * 7 + gch * 3 + 1) mod 256, 8))
             & std_logic_vector(to_unsigned((p + 16 * gch + 16#55#) mod 256, 8))
             & std_logic_vector(to_unsigned((p * 5 + gch + 16#A0#) mod 256, 8));
    end function;

    -- input channel of packet channel k of a stream
    function f_map(stream : natural; k : natural) return natural is
    begin
        if stream mod 2 = 0 then
            return stream * STREAM_CH_C + k;
        else
            return (stream + 1) * STREAM_CH_C - 1 - k;
        end if;
    end function;

begin

    sys_clk <= not sys_clk after CLK_PERIOD / 2;
    tx_clk  <= not tx_clk after CLK_PERIOD / 2;
    reset_n <= '1' after 10 * CLK_PERIOD;

    dut : entity work.audio_tx_module
        generic map (
            bytes_per_sample          => SAMPLE_BITS_C / 8,
            global_channel_count      => GLOBAL_CH_C,
            max_streams               => STREAMS_C,
            samples_per_channel_depth => DEPTH_C,
            ENABLE_METERING           => G_METERING,
            TDM_INPUT                 => G_TDM_INPUT,
            TDM_INPUTS                => G_TDM_INPUTS,
            TDM_CONFIG                => TDM_CONFIG_C
        )
        port map (
            sys_clk           => sys_clk,
            ctrl_plane_clk    => sys_clk,
            rst_n             => reset_n,
            audioclocks_i     => audioclks,
            fs_halfduty_clk_i => fsclk_50,
            cfg_wr_en_i       => cfg_wr_en,
            mac_tx_clock      => tx_clk,
            mac_tx_busy       => '0',
            mac_tx_byte_sent  => tx_byte_sent,
            mac_audio_allow_i => tx_allow,
            metering_clear_i  => '0',
            cfg_wr_addr_i     => cfg_wr_addr,
            cfg_wr_data_i     => cfg_wr_data,
            audio_i           => audio_par,
            tdm_in_i          => tdm_in,
            ip_addr_i         => SRC_IP_C,
            mac_addr_i        => SRC_MAC_C,
            media_clock_i     => media_clock,
            tx_en_o           => tx_en,
            tx_req_o          => tx_req,
            metering_clip_o   => open,
            metering_signal_o => open,
            tx_data_o         => tx_data,
            mac_speed_i       => "01"
        );

    -- Audio clocks and TDM source, mirroring wallclock_clk_div.vhd: everything
    -- is registered from the mclk counter, so the TDM data changes together
    -- with the rising bclk edge.
    clkgen_proc : process (sys_clk)
        variable v_bit    : integer;
        variable v_sample : std_logic_vector(SAMPLE_BITS_C - 1 downto 0);
    begin
        if rising_edge(sys_clk) then
            if mclk_divcnt = MCLK_DIV - 1 then
                mclk_divcnt <= 0;
                mclk_cnt <= mclk_cnt + 1;
                if mclk_cnt = 511 then
                    media_clock <= std_logic_vector(unsigned(media_clock) + 1);
                end if;
            else
                mclk_divcnt <= mclk_divcnt + 1;
            end if;

            audioclks.bclk <= not mclk_cnt(G_BCLK_BIT);
            fsclk_50       <= not mclk_cnt(8);
            if mclk_cnt = 0 then
                audioclks.fsclk_tdm <= '1';
            elsif mclk_cnt = BCLK_TICKS_C then
                audioclks.fsclk_tdm <= '0';
            end if;

            v_bit := to_integer(mclk_cnt) / BCLK_TICKS_C; -- bit within the frame
            for p in 0 to G_TDM_INPUTS - 1 loop
                v_sample := f_sample(to_integer(unsigned(media_clock)), p * TDM_CHANNELS_C + v_bit / 32);
                if v_bit mod 32 < SAMPLE_BITS_C then
                    tdm_in(p) <= v_sample(SAMPLE_BITS_C - 1 - v_bit mod 32);
                else
                    tdm_in(p) <= '0';
                end if;
            end loop;
        end if;
    end process;

    -- Parallel bus: the samples of the frame of the current media clock value.
    par_gen : for g in 0 to GLOBAL_CH_C - 1 generate
        audio_par((g + 1) * SAMPLE_BITS_C - 1 downto g * SAMPLE_BITS_C)
            <= f_sample(to_integer(unsigned(media_clock)), g);
    end generate;

    -- Stream configuration (see the config RAM layout in tx_router.vhd).
    cfg_proc : process
        procedure cfg_write(slot : natural; offset : natural; value : natural) is
        begin
            cfg_wr_en   <= '1';
            cfg_wr_addr <= std_logic_vector(to_unsigned(slot * 32 + offset, cfg_wr_addr'length));
            cfg_wr_data <= std_logic_vector(to_unsigned(value, 8));
            wait until rising_edge(sys_clk);
            cfg_wr_en   <= '0';
        end procedure;
    begin
        wait until reset_n = '1';
        -- let the input run for a few frames first, so the first packet does
        -- not reach back before the first frame that was captured
        for i in 1 to 3 loop
            wait on media_clock;
        end loop;
        wait until rising_edge(sys_clk);
        for slot in 0 to STREAMS_C - 1 loop
            for offset in 0 to 31 loop
                cfg_write(slot, offset, 0);
            end loop;
        end loop;
        for slot in 0 to STREAMS_C - 1 loop
            cfg_write(slot, 16#00#, slot);
            cfg_write(slot, 16#01#, 239);
            cfg_write(slot, 16#02#, 69);
            cfg_write(slot, 16#03#, 2);
            cfg_write(slot, 16#04#, 1 + slot);
            cfg_write(slot, 16#05#, STREAM_CH_C);
            for k in 0 to STREAM_CH_C - 1 loop
                cfg_write(slot, 16#07# + k, f_map(slot, k));
            end loop;
            cfg_write(slot, 16#10#, 16#A5#); -- SSRC A5 5A 00 <stream>
            cfg_write(slot, 16#11#, 16#5A#);
            cfg_write(slot, 16#13#, slot);
            for i in 0 to 5 loop
                cfg_write(slot, 16#14# + i, f_dst_mac(slot, i));
            end loop;
            cfg_write(slot, 16#1A#, f_dst_port(slot) / 256);
            cfg_write(slot, 16#1B#, f_dst_port(slot) mod 256);
            cfg_write(slot, 16#06#, G_SPP);  -- last: activates the stream
        end loop;
        wait;
    end process;

    -- MAC model + packet checker. Grants every request, takes one byte every
    -- second tx_clk (tx_data is valid before mac_tx_byte_sent advances it).
    mac_proc : process (tx_clk)
        type t_buf is array (0 to 1599) of integer range 0 to 255;
        type t_int_arr is array (0 to STREAMS_C - 1) of integer;
        variable v_buf     : t_buf;
        variable v_n       : integer := 0;
        variable v_phase   : boolean := false;
        variable v_count   : t_int_arr := (others => 0);
        variable v_last_ts : t_int_arr := (others => 0);
        variable v_last_sq : t_int_arr := (others => 0);
        variable v_errors  : integer := 0;
        variable v_hash    : integer := 0;
        variable v_bytes   : integer := 0;
        variable v_done    : boolean;
        variable v_rnd     : integer := 1;
        variable v_wait    : integer := -1;

        impure function word(i : integer) return integer is
        begin
            return v_buf(i) * 256 + v_buf(i + 1);
        end function;

        -- ones' complement sum of the bytes first .. last (16 bit words, big endian)
        impure function csum(first : integer; last : integer; seed : integer) return integer is
            variable s : integer := seed;
            variable i : integer := first;
        begin
            while i <= last loop
                if i = last then
                    s := s + v_buf(i) * 256;
                else
                    s := s + word(i);
                end if;
                i := i + 2;
            end loop;
            while s > 65535 loop
                s := (s mod 65536) + (s / 65536);
            end loop;
            return s;
        end function;

        procedure fail(msg : string) is
        begin
            v_errors := v_errors + 1;
            report msg severity error;
        end procedure;

        procedure check_packet is
            variable v_iplen  : integer;
            variable v_udplen : integer;
            variable v_stream : integer;
            variable v_ts     : integer;
            variable v_seq    : integer;
            variable v_idx    : integer;
            variable v_exp    : std_logic_vector(SAMPLE_BITS_C - 1 downto 0);
            variable v_got    : std_logic_vector(SAMPLE_BITS_C - 1 downto 0);
            constant PAYLOAD  : integer := G_SPP * STREAM_CH_C * (SAMPLE_BITS_C / 8);
        begin
            if v_n < PKT_HEADER_C then
                fail("packet of only " & integer'image(v_n) & " bytes");
                return;
            end if;
            v_iplen  := word(16);
            v_udplen := word(38);
            v_stream := v_buf(33) - 1;
            if word(12) /= 16#0800# or v_buf(14) /= 16#45# or v_buf(23) /= 16#11#
               or word(30) /= 239 * 256 + 69 or v_buf(32) /= 2
               or v_stream < 0 or v_stream >= STREAMS_C then
                fail("not an RTP packet of one of the streams");
                return;
            end if;
            -- the capture holds the frame plus at most one byte after it
            if v_iplen /= 20 + 8 + 12 + PAYLOAD or v_udplen /= 8 + 12 + PAYLOAD
               or v_n < 14 + v_iplen or v_n > 14 + v_iplen + 1 then
                fail("stream " & integer'image(v_stream) & ": IP length " & integer'image(v_iplen)
                    & ", UDP length " & integer'image(v_udplen) & ", " & integer'image(v_n)
                    & " bytes sent, expected a payload of " & integer'image(PAYLOAD));
                return;
            end if;
            for i in 0 to 14 + v_iplen - 1 loop
                v_hash  := (v_hash * 31 + v_buf(i) + 1) mod 16777213;
                v_bytes := v_bytes + 1;
            end loop;

            -- addresses: destination MAC and port as configured
            if word(0) /= f_dst_mac(v_stream, 0) * 256 + f_dst_mac(v_stream, 1)
               or word(2) /= f_dst_mac(v_stream, 2) * 256 + f_dst_mac(v_stream, 3)
               or word(4) /= f_dst_mac(v_stream, 4) * 256 + f_dst_mac(v_stream, 5)
               or word(6) /= to_integer(unsigned(SRC_MAC_C(47 downto 32)))
               or word(8) /= to_integer(unsigned(SRC_MAC_C(31 downto 16)))
               or word(10) /= to_integer(unsigned(SRC_MAC_C(15 downto 0)))
               or word(26) /= to_integer(unsigned(SRC_IP_C(31 downto 16)))
               or word(28) /= to_integer(unsigned(SRC_IP_C(15 downto 0)))
               or word(36) /= f_dst_port(v_stream) then
                fail("stream " & integer'image(v_stream) & ": wrong MAC / IP address or UDP port");
            end if;
            if csum(14, 33, 0) /= 65535 then
                fail("stream " & integer'image(v_stream) & ": IP header checksum");
            end if;
            -- UDP: pseudo header (addresses, protocol, length) + UDP header + data
            if csum(34, 34 + v_udplen - 1, csum(26, 33, 16#11# + v_udplen)) /= 65535 then
                fail("stream " & integer'image(v_stream) & ": UDP checksum");
            end if;
            if v_buf(42) /= 16#80# or word(50) /= 16#A55A# or word(52) /= v_stream then
                fail("stream " & integer'image(v_stream) & ": RTP version / SSRC");
            end if;

            v_seq := word(44);
            v_ts  := word(46) * 65536 + word(48);
            if v_count(v_stream) > 0 then
                if v_seq /= (v_last_sq(v_stream) + 1) mod 65536 then
                    fail("stream " & integer'image(v_stream) & ": sequence number "
                        & integer'image(v_seq) & " after " & integer'image(v_last_sq(v_stream)));
                end if;
                if v_ts /= v_last_ts(v_stream) + G_SPP then
                    fail("stream " & integer'image(v_stream) & ": timestamp "
                        & integer'image(v_ts) & " after " & integer'image(v_last_ts(v_stream)));
                end if;
            end if;
            v_last_sq(v_stream) := v_seq;
            v_last_ts(v_stream) := v_ts;

            v_idx := PKT_HEADER_C;
            for s in 0 to G_SPP - 1 loop
                for k in 0 to STREAM_CH_C - 1 loop
                    v_exp := f_sample(v_ts + s + OFFSET_C, f_map(v_stream, k));
                    v_got := std_logic_vector(to_unsigned(v_buf(v_idx), 8))
                           & std_logic_vector(to_unsigned(v_buf(v_idx + 1), 8))
                           & std_logic_vector(to_unsigned(v_buf(v_idx + 2), 8));
                    if v_got /= v_exp then
                        fail("stream " & integer'image(v_stream) & " packet " & integer'image(v_count(v_stream))
                            & " sample " & integer'image(s) & " channel " & integer'image(k)
                            & " (input " & integer'image(f_map(v_stream, k)) & ")"
                            & ": expected " & to_hstring(v_exp) & " got " & to_hstring(v_got));
                    end if;
                    v_idx := v_idx + 3;
                end loop;
            end loop;
            v_count(v_stream) := v_count(v_stream) + 1;
        end procedure;
    begin
        if rising_edge(tx_clk) then
            -- MAC grant: at once, or after a wait that differs per packet
            if tx_req = '0' then
                tx_allow <= '0';
                v_wait   := -1;
            elsif tx_allow = '0' then
                if v_wait < 0 then
                    v_rnd  := (v_rnd * 75 + 74) mod 65537;
                    v_wait := v_rnd mod (G_MAC_HOLD + 1);
                end if;
                if v_wait = 0 then
                    tx_allow <= '1';
                else
                    v_wait := v_wait - 1;
                end if;
            end if;
            tx_byte_sent <= '0';
            if tx_en = '1' then
                if not v_phase then
                    if v_n <= t_buf'high then
                        v_buf(v_n) := to_integer(unsigned(tx_data));
                    end if;
                    v_n := v_n + 1;
                    tx_byte_sent <= '1';
                end if;
                v_phase := not v_phase;
            elsif v_n > 0 then
                check_packet;
                v_n     := 0;
                v_phase := false;

                v_done := true;
                for i in 0 to STREAMS_C - 1 loop
                    if v_count(i) < G_PACKETS then
                        v_done := false;
                    end if;
                end loop;
                if v_done or v_errors > 200 then
                    if v_errors = 0 then
                        report "tx_sample_buffer_tb PASS: " & integer'image(STREAMS_C) & " streams of "
                            & integer'image(STREAM_CH_C) & " channels x " & integer'image(G_SPP)
                            & " samples, " & integer'image(G_PACKETS) & " packets each clean; "
                            & integer'image(v_bytes) & " bytes, hash " & integer'image(v_hash)
                            severity note;
                        finish;
                    else
                        report "tx_sample_buffer_tb FAIL: " & integer'image(v_errors) & " errors; "
                            & integer'image(v_bytes) & " bytes, hash " & integer'image(v_hash)
                            severity failure;
                    end if;
                end if;
            end if;
        end if;
    end process;

    -- Safety net: the checker ends the run on its own.
    watchdog_proc : process
    begin
        wait for 30 ms;
        report "tx_sample_buffer_tb FAIL: timeout" severity failure;
    end process;

end architecture;
