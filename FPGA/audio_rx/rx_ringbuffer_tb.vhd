-- Testbench for rx_ringbuffer.vhd -- packet parser, sample RAM and both
-- playout paths (TDM serial and parallel).
--
-- Two DUTs share the same stimulus: one with PARALLEL_OUT=false (TDM serial
-- out on TDM_OUTPUTS pins) and one with PARALLEL_OUT=true (audio_out bus).
--
-- The output channels are split into streams of at most 8 channels (at least
-- two streams; 2 x 8 channels in the default TDM8 x 2 pins setup), subscribed
-- through the stream config RAM as 239.69.1.<1 + stream>:5004. Even streams
-- map their packet channels onto their output channels in order, odd streams
-- in reverse order:
--   stream 0: packet channel k -> output channel k
--   stream 1: packet channel k -> output channel 15 - k
-- RTP/L24 packets (16 samples per channel) are placed in a model of the
-- ethernet packet RAM (1-cycle synchronous read) and announced through the
-- packet_ready toggle, so every sample takes the real path: parser byte
-- assembly -> sample RAM -> playout. Every sample carries a value that is
-- unique per (ring position, output channel) with three different bytes, so
-- byte order, channel mapping and sample position errors all show up.
--
-- Two packets per stream are sent, back to back in time (timestamps M0 and
-- M0 + 16, link offset 4), which fills exactly one ring (depth 32) with the
-- positions M0+4 .. M0+35. Checked:
--
--  1. TDM: every bit of every channel slot on every pin for the frames that
--     play positions M0+4 .. M0+34: 24 bit sample MSB first, 8 pad bits zero.
--     (M0+35 is left out: the underrun mute cuts in during that frame.)
--     The TDM receiver samples on falling bclk (data is launched on rising
--     bclk), frame aligned to fsclk_i2s_tdm. The position a frame plays is
--     the media clock value at its fs edge: media_clock_i steps once per
--     sample right AFTER the fs edge (worst case, matching PTP lock where the
--     NCO is pulled onto the wallclock-derived media clock), so the DUT has to
--     latch its read pointer mid-frame. With many pins (e.g. TDM8 on 8 pins)
--     this also checks that channel 0 of every pin is on the wire with the
--     first bit clock of the frame, i.e. that it is preloaded before the
--     frame boundary and not read pin by pin after it.
--
--  2. Underrun mute: no packet follows, so the frames for M0+36 and M0+37
--     must be all zero although the ring still holds the (now stale) samples
--     of the first packet at those positions, and mute_channels_o is all ones.
--
--  3. Parallel: audio_out for the positions M0+4 .. M0+35.
--
-- bclk / fs clocks are generated the same way wallclock_clk_div.vhd generates
-- its clock sets: sys_clk-synchronous from an mclk counter. For the default
-- 256fs set: bclk = not mclk_cnt(0), fsclk_i2s_tdm high for the last bclk
-- period of the frame (mclk_cnt 510/511), fsclk_tdm high for the first one
-- (mclk_cnt 0/1), fsclk_i2s_50 high for the first half. media_clock
-- increments at the mclk_cnt 511->0 wrap, one bclk period after the fs edge.
--
-- Generics select the output format: G_BCLK_BIT = 0 / 1 / 2 gives the 256fs /
-- 128fs / 64fs clock set with 8 / 4 / 2 channel slots per pin (TDM8, TDM4,
-- I2S), G_TDM_OUTPUTS the number of pins.
--
-- Run:
--   ghdl -a --std=08 ../packages/audioclks_pkg.vhd rx_ringbuffer.vhd rx_ringbuffer_tb.vhd
--   ghdl -e --std=08 rx_ringbuffer_tb
--   ghdl -r --std=08 rx_ringbuffer_tb --ieee-asserts=disable
--   ghdl -r --std=08 rx_ringbuffer_tb -gG_BCLK_BIT=2 -gG_TDM_OUTPUTS=4 --ieee-asserts=disable
--   ghdl -r --std=08 rx_ringbuffer_tb -gG_BCLK_BIT=0 -gG_TDM_OUTPUTS=8 --ieee-asserts=disable

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use std.env.all;

use work.audioclks_pkg.all;

entity rx_ringbuffer_tb is
    generic (
        G_TDM_OUTPUTS : integer := 2; -- TDM pins
        G_BCLK_BIT    : integer := 0  -- 0: 256fs (TDM8), 1: 128fs (TDM4), 2: 64fs (I2S)
    );
end entity;

architecture sim of rx_ringbuffer_tb is

    constant TDM_OUTPUTS_C  : integer := G_TDM_OUTPUTS;
    constant BCLK_TICKS_C   : integer := 2 * 2**G_BCLK_BIT; -- mclk ticks per bclk period
    constant TDM_CHANNELS_C : integer := 512 / BCLK_TICKS_C / 32; -- channel slots per pin
    constant GLOBAL_CH_C    : integer := TDM_OUTPUTS_C * TDM_CHANNELS_C;
    constant SAMPLE_BITS_C  : integer := 24;
    constant FRAME_BITS_C   : integer := TDM_CHANNELS_C * 32;
    constant DEPTH_C        : integer := 32;  -- ring depth in samples
    -- at most 8 channels per stream (AES67), at least two streams
    function f_streams return integer is
    begin
        if GLOBAL_CH_C > 16 then
            return GLOBAL_CH_C / 8;
        end if;
        return 2;
    end function;
    constant STREAMS_C      : integer := f_streams;
    constant STREAM_CH_C    : integer := GLOBAL_CH_C / STREAMS_C; -- channels per stream

    constant TDM_CONFIG_C : t_audio_clock_io_cfg := (
        data_is_valid_on_rising_bclk_edge => true,
        bits_are_right_shifted_to_fs => true,
        fs_is_one_bclk_high => false,
        fs_high_is_channel_2 => false,
        tdm_channels => TDM_CHANNELS_C
    );
    constant SPC_C          : integer := 16;  -- samples per channel per packet
    constant DELAY_C        : integer := 4;   -- link offset in samples

    constant CLK_PERIOD : time    := 8 ns; -- 125 MHz sys_clk
    constant MCLK_DIV   : integer := 5;    -- sys_clk ticks per mclk tick (~24.6 MHz)

    -- Positions relative to M0 (timestamp of the first packet pair).
    constant FIRST_POS_C      : integer := DELAY_C;                 -- first written position
    constant LAST_POS_C       : integer := DELAY_C + 2 * SPC_C - 1; -- last written position
    constant LAST_MUTE_POS_C  : integer := LAST_POS_C + 2;          -- last frame checked for mute

    type t_ip is array (0 to 3) of integer range 0 to 255;
    -- destination address of a stream
    function f_ip(stream : natural) return t_ip is
    begin
        return (239, 69, 1, 1 + stream);
    end function;
    constant UDP_PORT_C   : integer := 5004;

    signal sys_clk : std_logic := '0';
    signal reset_n : std_logic := '0';

    signal audioclks   : t_audio_clocks_selected := AUDIO_CLOCKS_RESET_SELECTED;
    signal mclk_cnt    : unsigned(8 downto 0) := (others => '0');
    signal mclk_divcnt : integer range 0 to MCLK_DIV - 1 := 0;

    signal media_clock : std_logic_vector(31 downto 0) := x"000000FA";
    signal tdm_out     : std_logic_vector(TDM_OUTPUTS_C - 1 downto 0);
    signal audio_par   : std_logic_vector(SAMPLE_BITS_C * GLOBAL_CH_C - 1 downto 0);
    signal mute_tdm    : std_logic_vector(GLOBAL_CH_C - 1 downto 0);

    -- ethernet packet RAM model (one packet, 1-cycle synchronous read per DUT)
    type t_pkt_mem is array (0 to 2047) of std_logic_vector(7 downto 0);
    signal pkt_mem      : t_pkt_mem := (others => (others => '0'));
    signal packet_ready : std_logic := '0';
    signal eth_addr_tdm : unsigned(10 downto 0);
    signal eth_data_tdm : std_logic_vector(7 downto 0) := (others => '0');
    signal eth_addr_par : unsigned(10 downto 0);
    signal eth_data_par : std_logic_vector(7 downto 0) := (others => '0');

    signal cfg_wr_en   : std_logic := '0';
    signal cfg_wr_addr : std_logic_vector(9 downto 0) := (others => '0');
    signal cfg_wr_data : std_logic_vector(7 downto 0) := (others => '0');

    signal m0 : integer := -1; -- media clock value of the first packet pair, -1 = not sent yet

    signal par_errors : integer := 0;
    signal par_frames : integer := 0;

    -- Expected sample at ring position pos (taken modulo the ring depth) of
    -- output channel gch. Three different bytes, MSB first on the wire.
    function f_sample(pos : natural; gch : natural) return std_logic_vector is
        constant p : natural := pos mod DEPTH_C;
    begin
        return std_logic_vector(to_unsigned((p * 7 + gch * 3 + 1) mod 256, 8))
             & std_logic_vector(to_unsigned((p + 16 * gch + 16#55#) mod 256, 8))
             & std_logic_vector(to_unsigned((p * 5 + gch + 16#A0#) mod 256, 8));
    end function;

    -- output channel of packet channel k of a stream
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
    reset_n <= '1' after 10 * CLK_PERIOD;

    dut_tdm : entity work.rx_ringbuffer
        generic map (
            audio_buffer_sample_depth => DEPTH_C,
            global_channel_count      => GLOBAL_CH_C,
            bytes_per_sample          => SAMPLE_BITS_C / 8,
            max_streams               => STREAMS_C,
            ENABLE_METERING           => false,
            PARALLEL_OUT              => false,
            TDM_OUTPUTS               => TDM_OUTPUTS_C,
            TDM_CONFIG                => TDM_CONFIG_C
        )
        port map (
            sys_clk                => sys_clk,
            reset_n                => reset_n,
            audio_out              => open,
            tdm_out                => tdm_out,
            audioclocks_i          => audioclks,
            media_clock_i          => media_clock,
            eth_read_addr_o        => eth_addr_tdm,
            eth_read_data_i        => eth_data_tdm,
            packet_ready_i         => packet_ready,
            stream_config_wr_clk_i => sys_clk,
            stream_config_wr_en_i  => cfg_wr_en,
            stream_config_addr_i   => cfg_wr_addr,
            stream_config_data_i   => cfg_wr_data,
            metering_signal_o      => open,
            metering_clip_o        => open,
            metering_clear_i       => '0',
            mute_channels_o        => mute_tdm
        );

    dut_par : entity work.rx_ringbuffer
        generic map (
            audio_buffer_sample_depth => DEPTH_C,
            global_channel_count      => GLOBAL_CH_C,
            bytes_per_sample          => SAMPLE_BITS_C / 8,
            max_streams               => STREAMS_C,
            ENABLE_METERING           => true,
            PARALLEL_OUT              => true,
            TDM_OUTPUTS               => TDM_OUTPUTS_C,
            TDM_CONFIG                => TDM_CONFIG_C
        )
        port map (
            sys_clk                => sys_clk,
            reset_n                => reset_n,
            audio_out              => audio_par,
            tdm_out                => open,
            audioclocks_i          => audioclks,
            media_clock_i          => media_clock,
            eth_read_addr_o        => eth_addr_par,
            eth_read_data_i        => eth_data_par,
            packet_ready_i         => packet_ready,
            stream_config_wr_clk_i => sys_clk,
            stream_config_wr_en_i  => cfg_wr_en,
            stream_config_addr_i   => cfg_wr_addr,
            stream_config_data_i   => cfg_wr_data,
            metering_signal_o      => open,
            metering_clip_o        => open,
            metering_clear_i       => '0',
            mute_channels_o        => open
        );

    -- Ethernet packet RAM read ports (registered output, like the real RAM).
    eth_ram_proc : process (sys_clk)
    begin
        if rising_edge(sys_clk) then
            eth_data_tdm <= pkt_mem(to_integer(eth_addr_tdm));
            eth_data_par <= pkt_mem(to_integer(eth_addr_par));
        end if;
    end process;

    -- Audio clock generation, mirroring wallclock_clk_div.vhd (256fs set:
    -- mclk_cnt advances every MCLK_DIV sys_clks; bclk = not mclk_cnt(0);
    -- fsclk_i2s_tdm high while (mclk_cnt + 2) < 2, i.e. cnt 510 and 511).
    clkgen_proc : process (sys_clk)
        variable cntsub : unsigned(8 downto 0);
    begin
        if rising_edge(sys_clk) then
            if mclk_divcnt = MCLK_DIV - 1 then
                mclk_divcnt <= 0;
                mclk_cnt <= mclk_cnt + 1;
                -- Sample boundary: media clock steps one bclk period after
                -- the fs edge (worst case for a read pointer that follows
                -- media_clock_i combinationally).
                if mclk_cnt = 511 then
                    media_clock <= std_logic_vector(unsigned(media_clock) + 1);
                end if;
            else
                mclk_divcnt <= mclk_divcnt + 1;
            end if;

            audioclks.bclk <= not mclk_cnt(G_BCLK_BIT);

            if mclk_cnt = 0 then
                audioclks.fsclk_tdm <= '1';
            elsif mclk_cnt = BCLK_TICKS_C then
                audioclks.fsclk_tdm <= '0';
            end if;

            cntsub := mclk_cnt + BCLK_TICKS_C;
            if cntsub = 0 then
                audioclks.fsclk_i2s_tdm <= '1';
            elsif cntsub = BCLK_TICKS_C then
                audioclks.fsclk_i2s_tdm <= '0';
            end if;
            audioclks.fsclk_i2s_50 <= not cntsub(8);
        end if;
    end process;

    -- Stream configuration and packet stimulus.
    stim_proc : process
        variable v_m0 : integer;

        procedure cfg_write(slot : natural; offset : natural; value : natural) is
        begin
            cfg_wr_en   <= '1';
            cfg_wr_addr <= std_logic_vector(to_unsigned(slot * 32 + offset, cfg_wr_addr'length));
            cfg_wr_data <= std_logic_vector(to_unsigned(value, 8));
            wait until rising_edge(sys_clk);
            cfg_wr_en   <= '0';
        end procedure;

        procedure cfg_stream(slot : natural) is
            constant ip : t_ip := f_ip(slot);
        begin
            for i in 0 to 3 loop
                cfg_write(slot, i, ip(i));
            end loop;
            cfg_write(slot, 4, UDP_PORT_C / 256);
            cfg_write(slot, 5, UDP_PORT_C mod 256);
            for k in 0 to STREAM_CH_C - 1 loop -- unused map entries stay 0
                cfg_write(slot, 6 + k, f_map(slot, k));
            end loop;
            cfg_write(slot, 14, STREAM_CH_C);
            cfg_write(slot, 15, DELAY_C);
            cfg_write(slot, 16, SPC_C);
        end procedure;

        -- Build one RTP/L24 packet in the packet RAM (only the fields the
        -- parser looks at), announce it and give both parsers time to finish.
        procedure send_packet(stream : natural; timestamp : natural) is
            constant ip            : t_ip := f_ip(stream);
            constant PAYLOAD_BYTES : natural := SPC_C * STREAM_CH_C * (SAMPLE_BITS_C / 8);
            constant IP_LENGTH     : natural := 20 + 8 + 12 + PAYLOAD_BYTES;
            variable v_ts     : std_logic_vector(31 downto 0);
            variable v_sample : std_logic_vector(SAMPLE_BITS_C - 1 downto 0);
            variable v_idx    : natural;
        begin
            pkt_mem(16) <= std_logic_vector(to_unsigned(IP_LENGTH / 256, 8));
            pkt_mem(17) <= std_logic_vector(to_unsigned(IP_LENGTH mod 256, 8));
            for i in 0 to 3 loop
                pkt_mem(30 + i) <= std_logic_vector(to_unsigned(ip(i), 8));
            end loop;
            pkt_mem(36) <= std_logic_vector(to_unsigned(UDP_PORT_C / 256, 8));
            pkt_mem(37) <= std_logic_vector(to_unsigned(UDP_PORT_C mod 256, 8));
            v_ts := std_logic_vector(to_unsigned(timestamp, 32));
            for i in 0 to 3 loop
                pkt_mem(46 + i) <= v_ts(31 - i * 8 downto 24 - i * 8);
            end loop;
            v_idx := 54;
            for s in 0 to SPC_C - 1 loop
                for k in 0 to STREAM_CH_C - 1 loop
                    v_sample := f_sample(timestamp + DELAY_C + s, f_map(stream, k));
                    pkt_mem(v_idx)     <= v_sample(23 downto 16);
                    pkt_mem(v_idx + 1) <= v_sample(15 downto 8);
                    pkt_mem(v_idx + 2) <= v_sample(7 downto 0);
                    v_idx := v_idx + 3;
                end loop;
            end loop;
            wait until rising_edge(sys_clk);
            packet_ready <= not packet_ready;
            for i in 1 to 700 loop
                wait until rising_edge(sys_clk);
            end loop;
        end procedure;
    begin
        wait until reset_n = '1';
        wait until rising_edge(sys_clk);

        -- clear all slots, then subscribe the streams
        for slot in 0 to STREAMS_C - 1 loop
            for offset in 0 to 31 loop
                cfg_write(slot, offset, 0);
            end loop;
        end loop;
        for slot in 0 to STREAMS_C - 1 loop
            cfg_stream(slot);
        end loop;

        -- let the clocks run for a few frames, then start right after a
        -- media clock step
        for i in 1 to 3 loop
            wait on media_clock;
        end loop;
        wait until rising_edge(sys_clk);
        v_m0 := to_integer(unsigned(media_clock));
        m0 <= v_m0;

        for stream in 0 to STREAMS_C - 1 loop
            send_packet(stream, v_m0);
        end loop;

        wait until to_integer(unsigned(media_clock)) = v_m0 + 10;
        wait until rising_edge(sys_clk);
        for stream in 0 to STREAMS_C - 1 loop
            send_packet(stream, v_m0 + SPC_C);
        end loop;
        wait;
    end process;

    -- Parallel playout checker: mid-frame the audio_out bus must hold the
    -- samples of the position given by the current media clock value (the
    -- parallel path takes its read pointer at fsclk_tdm, after the step).
    par_check_proc : process (sys_clk)
        variable v_fs50_d : std_logic := '0';
        variable v_pos    : integer;
        variable v_got    : std_logic_vector(SAMPLE_BITS_C - 1 downto 0);
        variable v_errors : integer := 0;
    begin
        if rising_edge(sys_clk) then
            if audioclks.fsclk_i2s_50 = '0' and v_fs50_d = '1' and m0 >= 0 then
                v_pos := to_integer(unsigned(media_clock));
                if v_pos >= m0 + FIRST_POS_C and v_pos <= m0 + LAST_POS_C then
                    for g in 0 to GLOBAL_CH_C - 1 loop
                        v_got := audio_par((g + 1) * SAMPLE_BITS_C - 1 downto g * SAMPLE_BITS_C);
                        if v_got /= f_sample(v_pos, g) then
                            v_errors := v_errors + 1;
                            report "parallel: sample M0+" & integer'image(v_pos - m0)
                                & " ch " & integer'image(g)
                                & ": expected " & to_hstring(f_sample(v_pos, g))
                                & " got " & to_hstring(v_got)
                                severity error;
                        end if;
                    end loop;
                    par_frames <= par_frames + 1;
                    par_errors <= v_errors;
                end if;
            end if;
            v_fs50_d := audioclks.fsclk_i2s_50;
        end if;
    end process;

    -- TDM receiver + checker. Data is launched on rising bclk, so the
    -- receiver samples on falling bclk. The fs rising edge (seen on a
    -- falling bclk edge) marks the frame boundary: the *next* falling edge
    -- samples bit 0, and the fs edge itself samples the last bit of the frame
    -- just finished. The position a frame plays is the media clock value at
    -- the frame's fs edge (the DUT latched it mid-way through the previous
    -- frame; media_clock steps again only after this edge).
    tdm_check_proc : process (audioclks.bclk)
        type t_frame_bits is array (0 to TDM_OUTPUTS_C - 1)
            of std_logic_vector(0 to FRAME_BITS_C - 1);
        variable v_bits      : t_frame_bits;
        variable v_fs_d      : std_logic := '0';
        variable v_bitpos    : integer := 0;
        variable v_started   : boolean := false;
        variable v_pos       : integer := 0;
        variable v_rel       : integer;
        variable v_slot      : std_logic_vector(31 downto 0);
        variable v_exp       : std_logic_vector(31 downto 0);
        variable v_errors    : integer := 0;
        variable v_frames    : integer := 0;
        variable v_mute_frames : integer := 0;
    begin
        if falling_edge(audioclks.bclk) then
            if audioclks.fsclk_i2s_tdm = '1' and v_fs_d = '0' then
                if v_started and m0 >= 0 then
                    for i in 0 to TDM_OUTPUTS_C - 1 loop
                        v_bits(i)(FRAME_BITS_C - 1) := tdm_out(i);
                    end loop;

                    v_rel := v_pos - m0;
                    if (v_rel >= FIRST_POS_C and v_rel < LAST_POS_C)
                       or (v_rel > LAST_POS_C and v_rel <= LAST_MUTE_POS_C) then
                        for i in 0 to TDM_OUTPUTS_C - 1 loop
                            for c in 0 to TDM_CHANNELS_C - 1 loop
                                for j in 0 to 31 loop
                                    v_slot(31 - j) := v_bits(i)(c * 32 + j);
                                end loop;
                                if v_rel < LAST_POS_C then
                                    v_exp := f_sample(v_pos, i * TDM_CHANNELS_C + c) & x"00";
                                else
                                    v_exp := (others => '0'); -- underrun: muted
                                end if;
                                if v_slot /= v_exp then
                                    v_errors := v_errors + 1;
                                    report "tdm: sample M0+" & integer'image(v_rel)
                                        & " pin " & integer'image(i)
                                        & " ch " & integer'image(c)
                                        & ": expected " & to_hstring(v_exp)
                                        & " got " & to_hstring(v_slot)
                                        severity error;
                                end if;
                            end loop;
                        end loop;
                        if v_rel < LAST_POS_C then
                            v_frames := v_frames + 1;
                            if mute_tdm /= (mute_tdm'range => '0') then
                                v_errors := v_errors + 1;
                                report "tdm: sample M0+" & integer'image(v_rel)
                                    & ": channels muted while streams are running"
                                    severity error;
                            end if;
                        else
                            v_mute_frames := v_mute_frames + 1;
                            if mute_tdm /= (mute_tdm'range => '1') then
                                v_errors := v_errors + 1;
                                report "tdm: sample M0+" & integer'image(v_rel)
                                    & ": channels not muted after underrun"
                                    severity error;
                            end if;
                        end if;
                    end if;

                    if v_rel = LAST_MUTE_POS_C then
                        if v_errors = 0 and par_errors = 0
                           and v_frames = LAST_POS_C - FIRST_POS_C
                           and v_mute_frames = LAST_MUTE_POS_C - LAST_POS_C
                           and par_frames = LAST_POS_C - FIRST_POS_C + 1 then
                            report "rx_ringbuffer_tb PASS: "
                                & integer'image(v_frames) & " TDM frames on "
                                & integer'image(TDM_OUTPUTS_C) & " pins, "
                                & integer'image(v_mute_frames) & " muted frames, "
                                & integer'image(par_frames) & " parallel frames clean"
                                severity note;
                            finish;
                        else
                            report "rx_ringbuffer_tb FAIL: "
                                & integer'image(v_errors) & " TDM errors ("
                                & integer'image(v_frames) & " + "
                                & integer'image(v_mute_frames) & " frames), "
                                & integer'image(par_errors) & " parallel errors ("
                                & integer'image(par_frames) & " frames)"
                                severity failure;
                        end if;
                    end if;
                end if;
                v_started := true;
                v_bitpos  := 0;
                -- Position this new frame must play: media clock at the fs
                -- edge (it steps half a bclk period later).
                v_pos := to_integer(unsigned(media_clock));
            elsif v_started and v_bitpos < FRAME_BITS_C - 1 then
                for i in 0 to TDM_OUTPUTS_C - 1 loop
                    v_bits(i)(v_bitpos) := tdm_out(i);
                end loop;
                v_bitpos := v_bitpos + 1;
            end if;
            v_fs_d := audioclks.fsclk_i2s_tdm;
        end if;
    end process;

    -- Safety net: the checker ends the run on its own.
    watchdog_proc : process
    begin
        wait for 5 ms;
        report "rx_ringbuffer_tb FAIL: timeout" severity failure;
    end process;

end architecture;
