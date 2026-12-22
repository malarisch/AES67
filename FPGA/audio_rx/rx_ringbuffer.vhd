library ieee;
use ieee.std_logic_1164.all;
use IEEE.NUMERIC_STD.ALL;

use work.audioclks_pkg.all;
entity rx_ringbuffer is
    generic
    (
        audio_buffer_sample_depth : integer := 256; -- must be power of 2
        global_channel_count : integer := 16; -- must be power of 2
        bytes_per_sample : integer := 3;
        max_streams : integer := 8;
        ENABLE_METERING: BOOLEAN := true;
        PARALLEL_OUT: BOOLEAN := true;
        TDM_OUTPUTS:  integer := 2; -- amount of output pins
        TDM_CONFIG : t_audio_clock_io_cfg;


        SIM_SAMPLE_RAM_BACKDOOR : boolean := false

        

    );
	port
	(
        sys_clk                    : in std_logic;
        reset_n                    : in std_logic;

        audio_out :             out std_logic_vector(bytes_per_sample * 8 * global_channel_count - 1 downto 0);
        tdm_out : out std_logic_vector(TDM_OUTPUTS - 1 downto 0);
		
        audioclocks_i : in t_audio_clocks_selected;

		media_clock_i: in std_logic_vector(31 downto 0);

		eth_read_addr_o		: out unsigned(10 downto 0);
        eth_read_data_i		: in std_logic_vector(7 downto 0);

        packet_ready_i : in std_logic;

        stream_config_wr_clk_i: in std_logic;
        stream_config_wr_en_i: in std_logic;
        -- stream config bus address: slot * 32 + byte offset, up to 32 slots
        stream_config_addr_i: in std_logic_vector(9 downto 0);
        stream_config_data_i: in std_logic_vector(7 downto 0);
        metering_signal_o : out std_logic_vector(global_channel_count - 1 downto 0);
        metering_clip_o : out std_logic_vector(global_channel_count - 1 downto 0);
        metering_clear_i : in std_logic;


        mute_channels_o   : out std_logic_vector(global_channel_count - 1 downto 0);

        -- ===== Simulation backdoor into sample_ram (see SIM_SAMPLE_RAM_BACKDOOR) =====
        -- Synchronous, one whole sample per address (address = sample position *
        -- channel count + output channel). Read has 1-cycle latency like the
        -- real RAM. Tie off / leave open in synthesis.
        dbg_wr_en_i   : in  std_logic := '0';
        dbg_wr_addr_i : in  unsigned(13 downto 0) := (others => '0');
        dbg_wr_data_i : in  std_logic_vector(bytes_per_sample * 8 - 1 downto 0) := (others => '0');
        dbg_rd_addr_i : in  unsigned(13 downto 0) := (others => '0');
        dbg_rd_data_o : out std_logic_vector(bytes_per_sample * 8 - 1 downto 0)
	);
end entity;

architecture Behavioral of rx_ringbuffer is
    -- ceil(log2(n)) for computing address bits from generics
    function clog2(n : positive) return natural is
        variable result : natural := 0;
        variable val    : natural := n - 1;
    begin
        while val > 0 loop
            result := result + 1;
            val := val / 2;
        end loop;
        return result;
    end function;

    -- The sample RAM holds one whole sample per word (24 bit for L24), so a
    -- RAM address is just {sample position, output channel}.
    constant SAMPLE_BITS     : integer := bytes_per_sample * 8;
    constant SAMPLE_IDX_BITS : integer := clog2(audio_buffer_sample_depth); -- bits of sample position within buffer
    constant SAMPLE_SHIFT    : integer := clog2(global_channel_count);      -- bits of output channel within address
    constant ADDR_BITS       : integer := SAMPLE_IDX_BITS + SAMPLE_SHIFT;
    -- Buffer size in samples = channels * depth (each rounded up to a power of 2)
    constant AUDIO_BUFFER_LENGTH : integer := 2**ADDR_BITS;
    -- Width of an output channel index (channel map entries); at least 1 bit so a
    -- single-channel build still has a valid vector. The config RAM carries one
    -- byte per map entry, so up to 256 output channels are addressable.
    function f_ch_idx_bits return positive is
    begin
        if global_channel_count <= 2 then return 1; end if;
        return clog2(global_channel_count);
    end function;
    constant CH_IDX_BITS : integer := f_ch_idx_bits;

    -- RAM address of the sample at ring position pos for output channel ch
    function sample_addr(pos : unsigned; ch : natural) return unsigned is
    begin
        return shift_left(resize(pos, ADDR_BITS), SAMPLE_SHIFT) + to_unsigned(ch, ADDR_BITS);
    end function;

    type t_s_parsePacket is (s_Idle, s_readHeader, s_prepare, s_readSampleData_wait, s_readSampleData, s_End);
    signal packetParserState : t_s_parsePacket := s_Idle;

    type t_sample_ram is array (0 to AUDIO_BUFFER_LENGTH - 1) of std_logic_vector(SAMPLE_BITS - 1 downto 0);
    -- Stream config RAM: 32 bytes per slot, max_streams slots (rounded up to a
    -- power of two; at least one slot).
    constant CFG_ADDR_BITS : integer := 5 + clog2(max_streams);
    constant CFG_RAM_DEPTH : integer := 2**CFG_ADDR_BITS;
    type t_stream_ram is array (0 to CFG_RAM_DEPTH - 1) of std_logic_vector(7 downto 0);
    -- RAM read address from an integer byte address; the slot scan's final
    -- "one past the last slot" address simply wraps (it is never used).
    function cfg_addr(a : natural) return unsigned is
    begin
        return to_unsigned(a mod CFG_RAM_DEPTH, CFG_ADDR_BITS);
    end function;

    signal sample_ram : t_sample_ram := (others => (others => '0'));
    signal stream_ram : t_stream_ram;

    signal mute_channels : std_logic_vector(global_channel_count-1 downto 0);
    -- Per-output-channel underrun tracking: the parser reports every sample it writes
    -- (channel + sample position), the tracker mutes a channel as soon as the read
    -- pointer has passed its last written sample. There is no per-stream underrun
    -- flag in the gateware: the host derives it from the mute mask (a subscribed
    -- stream whose mapped channels are all muted has underrun).
    type t_ch_last_wr_ptr is array (0 to global_channel_count - 1) of unsigned(SAMPLE_IDX_BITS - 1 downto 0);
    signal ch_last_wr_ptr : t_ch_last_wr_ptr := (others => (others => '0'));
    signal ch_wr_stb : std_logic := '0';
    signal ch_wr_ch  : unsigned(CH_IDX_BITS - 1 downto 0) := (others => '0');
    signal ch_wr_pos : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');
    -- Synthesis attributes for Block RAM inference (Intel/Altera, Cyclone 10 LP = M9K blocks)
    attribute ramstyle : string;
    attribute ramstyle of stream_ram : signal is "no_rw_check";

    -- Synchronous read port for stream_ram
    -- Two-stage pipeline: stream_rd_data (RAM output reg) -> stream_rd_data_r (user reg)
    -- This breaks the timing path from RAM to comparison logic
    signal stream_rd_addr : unsigned(CFG_ADDR_BITS - 1 downto 0) := (others => '0');
    signal stream_rd_data : std_logic_vector(7 downto 0) := (others => '0'); -- RAM output register
    signal stream_rd_data_r : std_logic_vector(7 downto 0) := (others => '0'); -- Pipeline register for comparison

    -- Read pointer (sample position): derived from media_clock to maintain fixed offset from write pointer
    signal sample_rd_ptr_latch : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');
    signal sample_rd_ptr : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');


    -- Synchronous read port for sample_ram
    signal sample_rd_addr : unsigned(ADDR_BITS - 1 downto 0) := (others => '0');
    signal sample_rd_data : std_logic_vector(SAMPLE_BITS - 1 downto 0) := (others => '0');

    -- Write port signals for sample_ram
    signal sample_wr_addr : unsigned(ADDR_BITS - 1 downto 0) := (others => '0');
    signal sample_wr_data : std_logic_vector(SAMPLE_BITS - 1 downto 0) := (others => '0');
    signal sample_wr_en   : std_logic := '0';

    signal packet_ready_i_sync1 : std_logic := '0';
    signal packet_ready_i_sync2 : std_logic := '0';
    signal packet_ready_i_sync3 : std_logic := '0'; -- 3rd stage: toggle change detection
    signal zaudio_sync : std_logic := '0';
    signal zbclk : std_logic := '0';
    -- Parser sample assembly: the packet delivers a sample byte by byte (MSB
    -- first), the RAM takes it as one word with the last byte.
    signal byte_count_parser : integer range 0 to bytes_per_sample - 1 := 0;
    signal sample_asm : std_logic_vector(SAMPLE_BITS - 1 downto 0) := (others => '0');
    signal output_next_sample : std_logic := '0';

    -- Playout pipeline
    type t_playout_state is (ps_idle, ps_addr, ps_data);
    signal playout_state : t_playout_state := ps_idle;
    signal playout_channel_id : integer range 0 to global_channel_count - 1 := 0;
    signal playout_rd_pos : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');

    signal current_read_channel_index : integer range 0 to 7 := 0;
    signal current_stream_channel_count : integer range 0 to 8 := 0;
    signal media_clock_latch : std_logic_vector(31 downto 0) := (others => '0');
    signal packet_read_index : integer range 0 to 1500 := 0;

    signal current_packet_sample_index : integer range 0 to 255 := 0;
    signal current_packet_length : std_logic_vector(15 downto 0) := (others => '0');
    signal packet_end_index : integer range 0 to 2047 := 0;
    signal current_packet_dst_ip : std_logic_vector(31 downto 0) := (others => '0');
    signal current_packet_dst_port : std_logic_vector(15 downto 0) := (others => '0');
    signal current_packet_media_clock : std_logic_vector(31 downto 0) := (others => '0');
    signal current_packet_samples_per_channel : integer range 0 to 255 := 0;

    -- Ring position of the sample (all channels) the parser is currently writing
    signal wr_sample_pos : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');

    signal prepare_step : integer range 0 to 15 := 0;
    signal ram_read_wait : std_logic := '0'; -- Extra wait cycle for M10K RAM read latency
    signal config_ram_read_ptr : integer range 0 to max_streams*32 := 0;
    signal channel_map_idx : integer range 0 to 7 := 0;
    signal cached_delay : unsigned(7 downto 0) := (others => '0');

    -- Cached channel map from stream_ram (avoids repeated stream_ram reads during parsing)
    type t_channel_map is array (0 to 7) of unsigned(CH_IDX_BITS - 1 downto 0); -- hardcoded 8 channels per stream, as maximum per AES67 spec
    signal channel_map : t_channel_map := (others => (others => '0'));
    signal metering_clear_i_sync1 : std_logic := '0';
    signal metering_clear_i_sync2 : std_logic := '0';
    signal metering_clear_last : std_logic := '0';
    signal zfs50_tdm : std_logic := '0'; -- fsclk_i2s_50 edge detect (TDM read-pointer latch)
    

    -- tdm output signals
    type t_tdm_latch is array (0 to TDM_OUTPUTS - 1) of STD_LOGIC_VECTOR(SAMPLE_BITS - 1 downto 0);
    signal tdm_sample_latch  : t_tdm_latch := (others => (others => '0')); -- driving the serial output
    signal tdm_sample_shadow : t_tdm_latch := (others => (others => '0')); -- pre-fetched sample of the next channel slot
    signal tdm_channel_bit_counter : unsigned(4 downto 0) := (others => '0');
    signal tdm_channel_counter : unsigned(clog2(TDM_CONFIG.tdm_channels)-1 downto 0) := (others => '0');

    type t_tdm_fetch_state is (tfs_idle, tfs_addr_wait, tfs_capture);
    signal tdm_fetch_state    : t_tdm_fetch_state := tfs_idle;
    signal tdm_fetch_pin_idx  : integer range 0 to TDM_OUTPUTS := 0;

    -- Channel slot (within a pin) that the prefetch is currently building.
    signal tdm_fetch_ch       : unsigned(clog2(TDM_CONFIG.tdm_channels)-1 downto 0) := (others => '0');
    -- Sample position the prefetch in flight reads from.
    signal tdm_fetch_pos      : unsigned(SAMPLE_IDX_BITS - 1 downto 0) := (others => '0');
    -- Output channel of the RAM read in flight (selects its mute bit).
    signal tdm_fetch_ch_global : integer range 0 to global_channel_count - 1 := 0;
    signal tdm_fetch_tick   : std_logic := '0';  -- pulse: start prefetching the next channel slot
    signal tdm_commit_tick  : std_logic := '0';  -- pulse: copy shadow -> latch

    
    -- Metering

    -- Thresholds for clip/signal detection (signed audio, magnitude only = SAMPLE_BITS-1 wide)
    -- Clip:   0x640000 ≈ -2 dBFS
    -- Signal: 0x004000 ≈ -42 dBFS
    constant CLIP_THRESHOLD   : unsigned(SAMPLE_BITS - 2 downto 0) := to_unsigned(16#640000#, SAMPLE_BITS - 1);
    constant SIGNAL_THRESHOLD : unsigned(SAMPLE_BITS - 2 downto 0) := to_unsigned(16#004000#, SAMPLE_BITS - 1);
begin

    assert max_streams >= 1 and max_streams <= 32
        report "rx_ringbuffer: max_streams must be 1..32 (10-bit stream config address)"
        severity failure;

    mute_channels_o   <= mute_channels;

    -- Per-channel mute. A channel is muted once the read pointer (media clock) has
    -- passed the last sample written to it (modular distance, MSB set <=> write behind
    -- read), and stays muted until the parser writes the channel again. Every channel
    -- comes out of reset muted, so a channel that was never written (unused output, or
    -- a subscribed stream that has not delivered a packet yet) reports muted as well.
    ch_mute_proc: process (sys_clk, reset_n)
    begin
        if (reset_n = '0') then
            mute_channels <= (others => '1');
        elsif (rising_edge(sys_clk)) then
            for c in 0 to global_channel_count - 1 loop
                if (ch_wr_stb = '1' and to_integer(ch_wr_ch) = c) then
                    ch_last_wr_ptr(c) <= ch_wr_pos;
                    mute_channels(c)  <= '0';
                elsif (ch_last_wr_ptr(c) = unsigned(media_clock_i(SAMPLE_IDX_BITS-1 downto 0))) then
                    mute_channels(c) <= '1';
                end if;
            end loop;
        end if;
    end process;




    process(sys_clk, reset_n)
        variable comp_byte : integer range 0 to 32 := 0;
    begin
        if reset_n = '0' then
            eth_read_addr_o <= (others => '0');

            current_stream_channel_count <= 0;
            media_clock_latch <= (others => '0');
            config_ram_read_ptr <= 0;
            packetParserState <= s_Idle;
            wr_sample_pos <= (others => '0');
            prepare_step <= 0;
            ram_read_wait <= '0';
            channel_map_idx <= 0;
            cached_delay <= (others => '0');
            ch_wr_stb <= '0';
            
        elsif rising_edge(sys_clk) then
            sample_wr_en <= '0';
            ch_wr_stb <= '0';
            -- ======== Packet parser state machine ========
            case packetParserState is
                when s_Idle =>

                    if packet_ready_i_sync2 /= packet_ready_i_sync3 then
                        media_clock_latch <= media_clock_i;
                        packetParserState <= s_readHeader;
                        packet_read_index <= 13;
                        eth_read_addr_o <= to_unsigned(15, 11);
                    end if;

                when s_readHeader =>
                    packet_read_index <= packet_read_index + 1;
                    eth_read_addr_o <= to_unsigned(packet_read_index + 2, 11);
                    case packet_read_index is
                        when 16 =>
                            current_packet_length(15 downto 8) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(17, 11);
                        when 17 =>
                            current_packet_length(7 downto 0) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(30, 11);
                        when 30 =>
                            current_packet_dst_ip(31 downto 24) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(31, 11);
                        when 31 =>
                            current_packet_dst_ip(23 downto 16) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(32, 11);
                        when 32 =>
                            current_packet_dst_ip(15 downto 8) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(33, 11);
                        when 33 =>
                            current_packet_dst_ip(7 downto 0) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(36, 11);
                        when 36 =>
                            current_packet_dst_port(15 downto 8) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(37, 11);
                        when 37 =>
                            current_packet_dst_port(7 downto 0) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(46, 11);
                        when 46 =>
                            current_packet_media_clock(31 downto 24) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(47, 11);
                        when 47 =>
                            current_packet_media_clock(23 downto 16) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(48, 11);
                        when 48 =>
                            current_packet_media_clock(15 downto 8) <= eth_read_data_i;
                            --eth_read_addr_o <= to_unsigned(49, 11);
                        when 49 =>
                            current_packet_media_clock(7 downto 0) <= eth_read_data_i;
                            packetParserState <= s_prepare;
                        when others =>
                            null;
                    end case;

                when s_prepare =>
                    case prepare_step is
                        when 0 =>
                            config_ram_read_ptr <= 0;
                            comp_byte := 0;
                            -- Present first read address to stream_ram
                            stream_rd_addr <= cfg_addr(0);
                            prepare_step <= 1;

                        when 1 =>
                            -- Wait cycle for RAM read
                            if ram_read_wait = '0' then
                                ram_read_wait <= '1';
                            else
                                ram_read_wait <= '0';
                                prepare_step <= 2;
                            end if;

                        when 2 =>
                            -- Compare stream_rd_data against packet header
                            if config_ram_read_ptr >= max_streams * 32 then
                                packetParserState <= s_End;
                            else
                                if comp_byte < 4 then
                                    if stream_rd_data_r = current_packet_dst_ip(31 - comp_byte * 8 downto 24 - comp_byte * 8) then
                                        comp_byte := comp_byte + 1;
                                        stream_rd_addr <= cfg_addr(config_ram_read_ptr + comp_byte);
                                        prepare_step <= 1;
                                    else
                                        comp_byte := 0;
                                        config_ram_read_ptr <= config_ram_read_ptr + 32;
                                        stream_rd_addr <= cfg_addr(config_ram_read_ptr + 32);
                                        prepare_step <= 1;
                                    end if;
                                else
                                    -- comp_byte 4 or 5: check port
                                    if stream_rd_data_r = current_packet_dst_port(15 - (comp_byte - 4) * 8 downto 8 - (comp_byte - 4) * 8) then
                                        if comp_byte = 5 then
                                            -- Match found! Start caching channel map
                                            channel_map_idx <= 0;
                                            -- Present address for first channel map entry (offset +6)
                                            stream_rd_addr <= cfg_addr(config_ram_read_ptr + 6);
                                            prepare_step <= 3;
                                        else
                                            comp_byte := comp_byte + 1;
                                            stream_rd_addr <= cfg_addr(config_ram_read_ptr + comp_byte);
                                            prepare_step <= 1;
                                        end if;
                                    else
                                        comp_byte := 0;
                                        config_ram_read_ptr <= config_ram_read_ptr + 32;
                                        stream_rd_addr <= cfg_addr(config_ram_read_ptr + 32);
                                        prepare_step <= 1;
                                    end if;
                                end if;
                            end if;

                        when 3 =>
                            -- Wait for stream_rd_data for channel_map entry (2 cycles)
                            if ram_read_wait = '0' then
                                ram_read_wait <= '1';
                            else
                                ram_read_wait <= '0';
                                prepare_step <= 4;
                            end if;

                        when 4 =>
                            -- Latch channel map entry, advance to next
                            channel_map(channel_map_idx) <= unsigned(stream_rd_data_r(CH_IDX_BITS - 1 downto 0));
                            if channel_map_idx = 7 then
                                -- All 8 channel map entries cached, read channel_count (offset +14)
                                stream_rd_addr <= cfg_addr(config_ram_read_ptr + 14);
                                prepare_step <= 5;
                            else
                                channel_map_idx <= channel_map_idx + 1;
                                stream_rd_addr <= cfg_addr(config_ram_read_ptr + 6 + channel_map_idx + 1);
                                prepare_step <= 3;
                            end if;

                        when 5 =>
                            -- Wait for channel_count data (2 cycles)
                            if ram_read_wait = '0' then
                                ram_read_wait <= '1';
                            else
                                ram_read_wait <= '0';
                                prepare_step <= 6;
                            end if;

                        when 6 =>
                            -- Latch channel_count, read delay (offset +15)
                            current_stream_channel_count <= to_integer(unsigned(stream_rd_data_r));
                            
                            
                            stream_rd_addr <= cfg_addr(config_ram_read_ptr + 15);
                            prepare_step <= 7;

                        when 7 =>
                            -- Wait for delay data (2 cycles)
                            if ram_read_wait = '0' then
                                ram_read_wait <= '1';
                            else
                                ram_read_wait <= '0';
                                prepare_step <= 8;
                            end if;

                        when 8 =>
                            -- Latch delay, read samples_per_channel (offset +16)
                            cached_delay <= unsigned(stream_rd_data_r);
                            stream_rd_addr <= cfg_addr(config_ram_read_ptr + 16);
                            prepare_step <= 9;

                        when 9 =>
                            -- Wait for samples_per_channel data (2 cycles)
                            if ram_read_wait = '0' then
                                ram_read_wait <= '1';
                            else
                                ram_read_wait <= '0';
                                prepare_step <= 10;
                            end if;

                        when 10 =>
                            -- Latch samples_per_channel, compute write position
                            -- (ring position of the packet's first sample)
                            current_packet_samples_per_channel <= to_integer(unsigned(stream_rd_data_r));
                            packet_end_index <= to_integer(unsigned(current_packet_length(10 downto 0))) + 14;
                            wr_sample_pos <= unsigned(current_packet_media_clock(SAMPLE_IDX_BITS - 1 downto 0))
                                           + resize(cached_delay, SAMPLE_IDX_BITS);
                            -- Go through s_readSampleData_wait to absorb the
                            -- 1-cycle eth_ram read latency: addr 54 is being
                            -- registered now, its data is not valid until the
                            -- cycle after next. Skipping the wait state takes
                            -- the first payload byte from a stale address and
                            -- shifts every sample by one byte.
                            packetParserState <= s_readSampleData_wait;
                            packet_read_index <= 54;
                            eth_read_addr_o <= to_unsigned(54, 11);
                            byte_count_parser <= 0;
                            current_read_channel_index <= 0;
                            current_packet_sample_index <= 0;

                        when others =>
                            packetParserState <= s_Idle;
                    end case;
                 when s_readSampleData_wait =>
                    -- Pipeline fill for the 1-cycle eth_ram read latency.
                    -- prepare_step 10 registered the read address (54) last
                    -- cycle, so byte[54] appears at eth_read_data_i next cycle
                    -- (when s_readSampleData first runs). Pre-advance the read
                    -- address to 55 here so the read pointer stays exactly one
                    -- ahead of packet_read_index throughout the loop, keeping
                    -- the invariant "eth_read_data_i == byte[packet_read_index]".
                    eth_read_addr_o <= to_unsigned(packet_read_index + 1, 11);
                    packetParserState <= s_readSampleData;
                when s_readSampleData =>
                    if packet_read_index >= packet_end_index then
                        packetParserState <= s_End;
                    else
                        -- Advance ETH read: keep eth_read_addr_o one ahead of
                        -- packet_read_index (the wait state primed it to +1).
                        eth_read_addr_o <= to_unsigned(packet_read_index + 2, 11);
                        packet_read_index <= packet_read_index + 1;

                        -- Assemble the sample: the first byte from ETH is the
                        -- MSB (RFC 3190 L24 big-endian), so shift bytes in
                        -- from the right.
                        sample_asm <= sample_asm(SAMPLE_BITS - 9 downto 0) & eth_read_data_i;

                        if byte_count_parser < bytes_per_sample - 1 then
                            byte_count_parser <= byte_count_parser + 1;
                        else
                            byte_count_parser <= 0;
                            -- Last byte of this channel's sample: write the
                            -- whole sample to the mapped output channel ...
                            sample_wr_addr <= sample_addr(wr_sample_pos,
                                to_integer(channel_map(current_read_channel_index)));
                            sample_wr_data <= sample_asm(SAMPLE_BITS - 9 downto 0) & eth_read_data_i;
                            sample_wr_en <= '1';
                            -- ... and report channel + sample position to the
                            -- mute tracker.
                            ch_wr_stb <= '1';
                            ch_wr_ch  <= channel_map(current_read_channel_index);
                            ch_wr_pos <= wr_sample_pos + 1;
                            if current_read_channel_index < current_stream_channel_count - 1 then
                                current_read_channel_index <= current_read_channel_index + 1;
                            else
                                current_read_channel_index <= 0;
                                if current_packet_sample_index < current_packet_samples_per_channel - 1 then
                                    current_packet_sample_index <= current_packet_sample_index + 1;
                                    wr_sample_pos <= wr_sample_pos + 1;
                                else
                                    current_packet_sample_index <= 0;
                                    packetParserState <= s_End;
                                end if;
                            end if;
                        end if;
                    end if;

                when s_End =>
                    
                    byte_count_parser <= 0;
                    current_read_channel_index <= 0;
                    current_packet_sample_index <= 0;
                    prepare_step <= 0;
                    packetParserState <= s_Idle;

                when others =>
                    packetParserState <= s_End;
            end case;

        end if;
    end process;



    -- cdc process
    process(sys_clk)

    begin
        if (reset_n = '0') then
            zaudio_sync <= '0';
            packet_ready_i_sync1 <= '0';
            packet_ready_i_sync2 <= '0';
            packet_ready_i_sync3 <= '0';

            metering_clear_i_sync1 <= '0';
            metering_clear_i_sync2 <= '0';
            zbclk <= '0';
            zaudio_sync <= '0';
        elsif (rising_edge(sys_clk)) then
            metering_clear_i_sync1 <= metering_clear_i;
            metering_clear_i_sync2 <= metering_clear_i_sync1;

            zaudio_sync <= audioclocks_i.fsclk_i2s_tdm;
            zbclk <= audioclocks_i.bclk;
            

            -- CDC synchronizer for toggle signal from mac_rx_clock domain
            packet_ready_i_sync1 <= packet_ready_i;
            packet_ready_i_sync2 <= packet_ready_i_sync1;
            packet_ready_i_sync3 <= packet_ready_i_sync2;
        end if;

    end process;


parellel_out_proc_gen: if (PARALLEL_OUT = true) generate
    -- data playout
    process(sys_clk)

        variable v_sample_abs : unsigned(SAMPLE_BITS - 2 downto 0);
        variable v_playout_sample : std_logic_vector(SAMPLE_BITS - 1 downto 0);
    begin

        if rising_edge(sys_clk) then
            -- ======== Playout logic (pipelined for synchronous RAM read) ========



            if (metering_clear_i_sync2 /= metering_clear_last) then
                metering_clear_last <= metering_clear_i_sync2;
                metering_clip_o <= (others => '0');
                metering_signal_o <= (others => '0');
            end if;


            if zaudio_sync = '0' and audioclocks_i.fsclk_tdm = '1' then
                output_next_sample <= '1';
                -- Derive read pointer directly from media clock (same as write side, but without delay)
                -- This keeps read-write distance constant at exactly the configured delay
                sample_rd_ptr <= unsigned(media_clock_i(SAMPLE_IDX_BITS - 1 downto 0));
            end if;

            case playout_state is
                when ps_idle =>
                    if output_next_sample = '1' then
                        playout_state <= ps_addr;
                        playout_channel_id <= 0;
                        playout_rd_pos <= sample_rd_ptr;
                        -- Present first read address: channel 0
                        sample_rd_addr <= sample_addr(sample_rd_ptr, 0);
                    end if;

                when ps_addr =>
                    playout_state <= ps_data;

                when ps_data =>
                    -- The RAM delivers the whole sample of this channel
                    audio_out(((playout_channel_id + 1) * SAMPLE_BITS) - 1 downto playout_channel_id * SAMPLE_BITS)
                        <= sample_rd_data;

                    if (ENABLE_METERING = true) then
                        -- Metering: clip & signal detection on the sample
                        -- Use variable for combinational abs + compare in same cycle
                        v_playout_sample := sample_rd_data;
                        v_sample_abs := unsigned(v_playout_sample(SAMPLE_BITS - 2 downto 0));
                        if v_playout_sample(SAMPLE_BITS - 1) = '1' then
                            v_sample_abs := not v_sample_abs; -- one's complement ≈ abs (off by 1 LSB, fine for threshold)
                        end if;
                        -- Set sticky bits (cleared only by metering_clear toggle)
                        if v_sample_abs >= CLIP_THRESHOLD then
                            metering_clip_o(playout_channel_id) <= '1';
                        end if;
                        if v_sample_abs >= SIGNAL_THRESHOLD then
                            metering_signal_o(playout_channel_id) <= '1';
                        end if;
                    else
                        metering_clip_o <= (others => '0');
                        metering_signal_o <= (others => '0');
                    end if;

                    if playout_channel_id = global_channel_count - 1 then
                        -- All channels done
                        output_next_sample <= '0';
                        playout_state <= ps_idle;
                    else
                        playout_channel_id <= playout_channel_id + 1;
                        sample_rd_addr <= sample_addr(playout_rd_pos, playout_channel_id + 1);
                        playout_state <= ps_addr;
                    end if;
            end case;
        end if;
    
    end process;
end generate;

tdm_out_parallel_proc_gen: if (PARALLEL_OUT = false) generate

    -- Read-pointer latching. media_clock_i must NOT be used combinationally
    -- here: it is derived from the wallclock and steps once per sample right
    -- around the frame boundary (the NCO generating fs/bclk is servo-pulled
    -- onto it), i.e. in the middle of the reads that belong to one frame:
    -- channel 0 is prefetched before the frame-sync edge, the other channels
    -- after it. So: latch the pointer mid-frame (falling edge of the 50%-duty
    -- frame clock, half a frame away from the step). sample_rd_ptr_latch then
    -- is the sample of the *next* frame (used to preload its channel 0), and
    -- it is committed to sample_rd_ptr at the frame-sync edge, so one whole
    -- frame reads one consistent sample.
    process (sys_clk) begin
        if rising_edge(sys_clk) then
            zfs50_tdm <= audioclocks_i.fsclk_i2s_50;
            if audioclocks_i.fsclk_i2s_50 = '0' and zfs50_tdm = '1' then
                sample_rd_ptr_latch <= unsigned(media_clock_i(SAMPLE_IDX_BITS - 1 downto 0));
            elsif audioclocks_i.fsclk_i2s_tdm = '1' and zaudio_sync = '0' then
                sample_rd_ptr <= sample_rd_ptr_latch;
            end if;
        end if;
    end process;


    -- Counters and ticks. A channel slot is 32 bclk cycles: the sample MSB
    -- first, padded with zeros.
    --   tdm_fetch_tick in the middle of a slot (bit_counter = 15) -> start
    --     prefetching the samples of the following channel slot.
    --   tdm_commit_tick at the end of a slot (bit_counter = 31) -> copy
    --     shadow -> latch so the next bclk edge starts shifting the new
    --     sample.
    tdm_out_ctrl_proc: process (sys_clk)
    begin
        if rising_edge(sys_clk) then
            tdm_fetch_tick  <= '0';
            tdm_commit_tick <= '0';
            if (audioclocks_i.bclk = '1' and zbclk = '0') then
                tdm_channel_bit_counter <= tdm_channel_bit_counter + 1;

                if tdm_channel_bit_counter = to_unsigned(15, tdm_channel_bit_counter'length) then
                    tdm_fetch_tick <= '1';
                end if;

                if tdm_channel_bit_counter = to_unsigned(31, tdm_channel_bit_counter'length) then
                    tdm_commit_tick <= '1';
                    tdm_channel_counter <= tdm_channel_counter + 1;
                end if;
            end if;
            if (audioclocks_i.fsclk_i2s_tdm = '1' and zaudio_sync = '0') then
                tdm_channel_bit_counter <= (others => '0');
                tdm_channel_counter <= (others => '0');
            end if;
        end if;
    end process;

    -- Sample fetch FSM. The RAM delivers a whole sample per read, so every
    -- channel slot needs exactly one read per pin.
    --
    -- On tdm_fetch_tick, half-way through channel slot c, the samples of the
    -- following slot are read for all TDM_OUTPUTS pins into
    -- tdm_sample_shadow; the commit at the end of slot c copies shadow ->
    -- latch atomically for all pins.
    --
    -- The slot following the last one of a frame is channel 0 of the next
    -- frame: it is preloaded from the next sample (sample_rd_ptr_latch) and
    -- committed at the frame boundary, so every pin has its channel 0 on the
    -- wire with the first bit clock of the frame, however many pins there
    -- are. The frame-sync edge commits as well as the commit tick: both
    -- normally fall together, and after a frame clock realignment the
    -- frame-sync edge is the one that counts.
    --
    -- A muted (underrun) channel is replaced by zeros at capture time.
    tdm_fetch_proc: process(sys_clk)
        variable v_ch_global : integer range 0 to global_channel_count - 1;
        variable v_next_ch   : unsigned(clog2(TDM_CONFIG.tdm_channels)-1 downto 0);
        variable v_pos       : unsigned(SAMPLE_IDX_BITS - 1 downto 0);
    begin
        if rising_edge(sys_clk) then
            case tdm_fetch_state is
                when tfs_idle =>
                    if tdm_fetch_tick = '1' then
                        if to_integer(tdm_channel_counter) = TDM_CONFIG.tdm_channels - 1 then
                            -- last slot of the frame: preload channel 0 of the next frame
                            v_next_ch := (others => '0');
                            v_pos     := sample_rd_ptr_latch;
                        else
                            v_next_ch := tdm_channel_counter + 1;
                            v_pos     := sample_rd_ptr;
                        end if;
                        tdm_fetch_ch      <= v_next_ch;
                        tdm_fetch_pos     <= v_pos;
                        tdm_fetch_pin_idx <= 0;
                        v_ch_global := 0 * TDM_CONFIG.tdm_channels + to_integer(v_next_ch);
                        tdm_fetch_ch_global <= v_ch_global;
                        sample_rd_addr <= sample_addr(v_pos, v_ch_global);
                        tdm_fetch_state <= tfs_addr_wait;
                    end if;

                when tfs_addr_wait =>
                    tdm_fetch_state <= tfs_capture;

                when tfs_capture =>
                    tdm_sample_shadow(tdm_fetch_pin_idx) <= sample_rd_data;
                    if (mute_channels(tdm_fetch_ch_global) = '1') then
                        tdm_sample_shadow(tdm_fetch_pin_idx) <= (others => '0');
                    end if;
                    if tdm_fetch_pin_idx = TDM_OUTPUTS - 1 then
                        tdm_fetch_state <= tfs_idle;
                    else
                        tdm_fetch_pin_idx <= tdm_fetch_pin_idx + 1;
                        v_ch_global := (tdm_fetch_pin_idx + 1) * TDM_CONFIG.tdm_channels + to_integer(tdm_fetch_ch);
                        tdm_fetch_ch_global <= v_ch_global;
                        sample_rd_addr <= sample_addr(tdm_fetch_pos, v_ch_global);
                        tdm_fetch_state <= tfs_addr_wait;
                    end if;
            end case;

            if tdm_commit_tick = '1'
               or (audioclocks_i.fsclk_i2s_tdm = '1' and zaudio_sync = '0') then
                tdm_sample_latch <= tdm_sample_shadow;
            end if;
        end if;
    end process;

    -- Serial output: the sample MSB-first, then zeros up to the 32 bit slot.
    tdmoutgen : for i in 0 to TDM_OUTPUTS - 1 generate
            process (audioclocks_i.bclk)
            begin
                if (rising_edge(audioclocks_i.bclk) and TDM_CONFIG.data_is_valid_on_rising_bclk_edge = true) or (falling_edge(audioclocks_i.bclk) and TDM_CONFIG.data_is_valid_on_rising_bclk_edge = false) then
                    if to_integer(tdm_channel_bit_counter) < SAMPLE_BITS then
                        tdm_out(i) <= tdm_sample_latch(i)(SAMPLE_BITS - 1 - to_integer(tdm_channel_bit_counter));
                    else
                        tdm_out(i) <= '0';
                    end if;
                end if;
            end process;

    end generate;
end generate;


    process(sys_clk)
    begin
        if rising_edge(sys_clk) then
            if sample_wr_en = '1' then
                sample_ram(to_integer(sample_wr_addr)) <= sample_wr_data;
            end if;
            -- Simulation backdoor write (testbench only). Takes priority over
            -- the parser write port; disabled / optimized away in synthesis.
            if SIM_SAMPLE_RAM_BACKDOOR and dbg_wr_en_i = '1' then
                sample_ram(to_integer(dbg_wr_addr_i(ADDR_BITS - 1 downto 0))) <= dbg_wr_data_i;
            end if;
            sample_rd_data <= sample_ram(to_integer(sample_rd_addr));
        end if;
    end process;

    sim_backdoor_rd_gen : if SIM_SAMPLE_RAM_BACKDOOR generate
        process(sys_clk)
        begin
            if rising_edge(sys_clk) then
                dbg_rd_data_o <= sample_ram(to_integer(dbg_rd_addr_i(ADDR_BITS - 1 downto 0)));
            end if;
        end process;
    end generate;
    sim_backdoor_rd_off_gen : if not SIM_SAMPLE_RAM_BACKDOOR generate
        dbg_rd_data_o <= (others => '0');
    end generate;

    -- Stream config RAM Write Process (Port A - stream_config_wr_clk_i domain)
    process(stream_config_wr_clk_i)
    begin
        if rising_edge(stream_config_wr_clk_i) then
            -- writes beyond the implemented slots are ignored
            if stream_config_wr_en_i = '1'
               and to_integer(unsigned(stream_config_addr_i)) < CFG_RAM_DEPTH then
                stream_ram(to_integer(unsigned(stream_config_addr_i(CFG_ADDR_BITS - 1 downto 0)))) <= stream_config_data_i;
            end if;
        end if;
    end process;

    -- Stream config RAM Read Process (Port B - sys_clk domain)
    process(sys_clk)
    begin
        if rising_edge(sys_clk) then
            stream_rd_data <= stream_ram(to_integer(stream_rd_addr));
        end if;
    end process;

    process(sys_clk)
    begin
        if rising_edge(sys_clk) then
            stream_rd_data_r <= stream_rd_data;
        end if;
    end process;

end Behavioral;
