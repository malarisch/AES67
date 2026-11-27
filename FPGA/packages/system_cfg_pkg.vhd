library ieee;
use ieee.std_logic_1164.all;
use IEEE.NUMERIC_STD.ALL;
use work.audioclks_pkg.all;
use work.miim_types.all;

package system_cfg_pkg is
    constant USE_EXTERNAL_PLL : boolean := false;
    type t_mii_types is (MII, RMII, GMII, RGMII);
    type t_phy_names is (LAN8720A, LXT973, CORTINA, OTHER);
    -- EXTERNAL_WB: no bus master inside soc_top; the AES67 Wishbone slave is
    -- driven through the ext_wb_* ports by a master outside of the core (e.g.
    -- the SPIBone SoC of OpenAudioFPGA, which also serves other slaves).
    type t_soc_types is (LITEX_SPIBONE, LITEX_VEXRISCV_HRAM, LITEX_VEXRISCV_SDRAM, LITEX_UARTBONE, EXTERNAL_WB);
    type t_platforms is (ALTERA, GOWIN, LATTICE, XILINX);
    function platform_to_string (platform : in t_platforms) return string;
    
    type t_network_config is record
        MII_TYPE : t_mii_types;
        MII_WIDTH : integer;
        MII_CLK_NS_PER_TICK : integer;
        MIIM_CLOCK_DIVIDER : positive;
    end record;

    type t_phy_config is record
        MIIM_PHY_ADDRESS : t_phy_address;
        PHY_TYPE : t_phy_names;
        -- false: no MDC/MDIO (PHY strapped or managed elsewhere), link
        -- reported as always up; fixed-speed MII_TYPE (RMII / MII) only
        MIIM_ENABLE : boolean;
        NETWORK_CONFIG : t_network_config;
    end record;

    type t_audio_cfg is record
        MAX_STREAMS : natural;
        BUFFER_DEPTH : integer;
        CHANNELS : natural;
        TDM_PINS : integer;
        ADDA_CFG : t_audio_clock_io_cfg;
        
    end record;
    type t_global_audio_cfg is record
        USE_PARALLEL_INTERFACE : boolean;
        PARALLEL_BYTE_DEPTH : integer;
        MCLK_SPEED : audio_clock_speed;
        MCLK_SOURCE : t_mclk_source;
        -- MCLK_SRC_VCXO / MCLK_SRC_EXT_PLL only: pin BCLK/LRCK clocked by
        -- the external MCLK itself
        VCXO_DOMAIN_CLOCKS : boolean;
        BCLK_SPEED : audio_clock_speed;
        RX_DA_CFG : t_audio_cfg;
        TX_AD_CFG : t_audio_cfg;
    end record;
    type t_global_system_cfg is record
        -- board input clock [MHz]; sysclk_pll_gen derives sys_clk from it,
        -- or passes it straight through when it already is the sys_clk
        CLK_IN_SPEED : natural;
        -- sys_clk period [ns] (8 = 125 MHz, 10 = 100 MHz); must be an
        -- integer. Wallclock increment, timestamp latencies.
        SYS_CLK_NS_PER_TICK : natural;
        SOC_TYPE : t_soc_types;
        PLATFORM : t_platforms;
        PHY_CONFIG : t_phy_config;

        AUDIO_CONFIG : t_global_audio_cfg;
        STATIC_PTP_CONFIG : boolean;
        PTP_IN_SOFTWARE : boolean;
        PTP_MOVING_AVERAGE_DEPTH : natural;

        ENABLE_METERING : boolean;

        MCU_RX_RING_SIZE : natural;
    end record;
    function system_cfg_to_vector (cfg : in t_global_system_cfg) return std_logic_vector;    
    -- Same config with the MCLK taken from the board's VCXO instead of the
    -- NCO, e.g. syscfg => with_vcxo_mclk(global_system_cfg_rn2io).
    -- domain_clocks = true also clocks the pin BCLK/LRCK from the VCXO.
    function with_vcxo_mclk (cfg : in t_global_system_cfg;
                             domain_clocks : in boolean := false) return t_global_system_cfg;
    -- Same config with the MCLK from an external PLL / jitter cleaner (e.g.
    -- CS2000) that takes the NCO MCLK as reference (vcxo_pump_o.pll_ref)
    -- and returns its clean MCLK on vcxo_clk_i.
    -- domain_clocks = true also clocks the pin BCLK/LRCK from that MCLK.
    function with_ext_pll_mclk (cfg : in t_global_system_cfg;
                                domain_clocks : in boolean := false) return t_global_system_cfg;
    -- cfg with another SOC_TYPE (e.g. EXTERNAL_WB for a board that brings its
    -- own Wishbone master)
    function with_soc_type (cfg : in t_global_system_cfg;
                            soc_type : in t_soc_types) return t_global_system_cfg;
    constant std_mii_cfg : t_network_config := (
        MII_TYPE => MII,
        MII_WIDTH => 4,
        MII_CLK_NS_PER_TICK => 40,
        MIIM_CLOCK_DIVIDER => 25
    );
    constant std_rmii_cfg : t_network_config := (
        MII_TYPE => RMII,
        MII_WIDTH => 2,
        MII_CLK_NS_PER_TICK => 20,
        MIIM_CLOCK_DIVIDER => 50
    );
    constant std_rgmii_cfg : t_network_config := (
        MII_TYPE => RGMII,
        MII_WIDTH => 4,
        MII_CLK_NS_PER_TICK => 8,
        MIIM_CLOCK_DIVIDER => 125
    );
    constant std_lxt_cfg : t_phy_config := (
        PHY_TYPE => LXT973,
        MIIM_ENABLE => true,
        MIIM_PHY_ADDRESS => "00010",
        NETWORK_CONFIG => std_mii_cfg
    );
    constant std_lan8720a_cfg : t_phy_config := (
        PHY_TYPE => LAN8720A,
        MIIM_ENABLE => true,
        MIIM_PHY_ADDRESS => "00001",
        NETWORK_CONFIG => std_rmii_cfg
    );
    constant std_cortina_cfg : t_phy_config := (
        PHY_TYPE => CORTINA,
        MIIM_ENABLE => true,
        MIIM_PHY_ADDRESS => "00000",
        NETWORK_CONFIG => std_rgmii_cfg
    );
    -- RMII PHY without management interface (strapped, 100 Mbit/s)
    constant std_rmii_no_miim_cfg : t_phy_config := (
        PHY_TYPE => OTHER,
        MIIM_ENABLE => false,
        MIIM_PHY_ADDRESS => "00000",
        NETWORK_CONFIG => std_rmii_cfg
    );


    constant disable_audio_path : t_audio_cfg := (
        MAX_STREAMS => 0,
        BUFFER_DEPTH => 0,
        CHANNELS => 0,
        TDM_PINS => 4,
        ADDA_CFG => i2s_dac_config
    
    );
    constant two_i2s_outputs : t_audio_cfg := (
        MAX_STREAMS => 2,
        BUFFER_DEPTH => 256,
        CHANNELS => 2,
        TDM_PINS => 1,
        ADDA_CFG => i2s_dac_config
    );
    constant two_i2s_inputs : t_audio_cfg := (
        MAX_STREAMS => 2,
        BUFFER_DEPTH => 64,
        CHANNELS => 2,
        TDM_PINS => 1,
        ADDA_CFG => i2s_adc_config
    );
    constant two_i2s_inputs_bclkinv : t_audio_cfg := (
        MAX_STREAMS => 2,
        BUFFER_DEPTH => 64,
        CHANNELS => 2,
        TDM_PINS => 1,
        ADDA_CFG => i2s_esp_config
    );
    constant two_i2s_outputs_bclkinv : t_audio_cfg := (
        MAX_STREAMS => 2,
        BUFFER_DEPTH => 256,
        CHANNELS => 2,
        TDM_PINS => 1,
        ADDA_CFG => i2s_esp_config
    );
    constant four_i2s_outputs : t_audio_cfg := (
        MAX_STREAMS => 8,
        BUFFER_DEPTH => 256,
        CHANNELS => 8,
        TDM_PINS => 4,
        ADDA_CFG => i2s_dac_config
    );
    constant four_i2s_inputs : t_audio_cfg := (
        MAX_STREAMS => 4,
        BUFFER_DEPTH => 64,
        CHANNELS => 8,
        TDM_PINS => 4,
        ADDA_CFG => i2s_adc_config
    );
    constant eight_tdm8_outputs : t_audio_cfg := (
        MAX_STREAMS => 8,
        BUFFER_DEPTH => 256,
        CHANNELS => 8,
        TDM_PINS => 1,
        ADDA_CFG => tdm8_dac_config
    );
    constant fourpins_32_tdm8_outputs : t_audio_cfg := (
        MAX_STREAMS => 32,
        BUFFER_DEPTH => 128,
        CHANNELS => 32,
        TDM_PINS => 4,
        ADDA_CFG => tdm8_dac_config
    );
    constant eight_tdm8_inputs : t_audio_cfg := (
        MAX_STREAMS => 8,
        BUFFER_DEPTH => 64,
        CHANNELS => 8,
        TDM_PINS => 1,
        ADDA_CFG => tdm8_adc_config
    );
    constant fourpins_32_tdm8_inputs : t_audio_cfg := (
        MAX_STREAMS => 8,
        BUFFER_DEPTH => 64,
        CHANNELS => 32,
        TDM_PINS => 4,
        ADDA_CFG => tdm8_adc_config
    );
    constant single_lj_output : t_audio_cfg := (
        MAX_STREAMS => 2,
        BUFFER_DEPTH => 256,
        CHANNELS => 2,
        TDM_PINS => 1,
        ADDA_CFG => i2s_lj_dac_config
    );

    constant audio_config_lo : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_03_07,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => four_i2s_outputs,
        TX_AD_CFG => disable_audio_path
    );
    constant audio_config_2io : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_03_07,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => two_i2s_outputs_bclkinv,
        TX_AD_CFG => two_i2s_inputs_bclkinv
    );
    constant audio_config_mi : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_03_07,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => disable_audio_path,
        TX_AD_CFG => two_i2s_inputs
    );
    constant audio_config_cyc : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_03_07,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => single_lj_output,
        TX_AD_CFG => disable_audio_path
    );

    -- 8 in / 8 out, one TDM8 pin each (256fs BCLK)
    constant audio_config_tdm8_8io : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_12_28,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => eight_tdm8_outputs,
        TX_AD_CFG => eight_tdm8_inputs
    );
    constant audio_config_x32 : t_global_audio_cfg := (
        MCLK_SPEED => audio_clock_24_57,
        MCLK_SOURCE => MCLK_SRC_NCO,
        VCXO_DOMAIN_CLOCKS => false,
        BCLK_SPEED => audio_clock_12_28,
        USE_PARALLEL_INTERFACE => false,
        PARALLEL_BYTE_DEPTH => 3,
        RX_DA_CFG => fourpins_32_tdm8_outputs,
        TX_AD_CFG => fourpins_32_tdm8_inputs
    );

    constant global_system_cfg_mi : t_global_system_cfg := (
        CLK_IN_SPEED => 25,
        SYS_CLK_NS_PER_TICK => 8,
        SOC_TYPE => LITEX_SPIBONE,
        PLATFORM => ALTERA,
        PHY_CONFIG => std_lxt_cfg,
        AUDIO_CONFIG => audio_config_mi,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 2048
    );
    constant global_system_cfg_lo : t_global_system_cfg := (
        CLK_IN_SPEED => 25,
        SYS_CLK_NS_PER_TICK => 8,
        SOC_TYPE => LITEX_SPIBONE,
        PLATFORM => ALTERA,
        PHY_CONFIG => std_lxt_cfg,
        AUDIO_CONFIG => audio_config_lo,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 2048
    );
    constant global_system_cfg_rn2io : t_global_system_cfg := (
        CLK_IN_SPEED => 25,
        SYS_CLK_NS_PER_TICK => 8,
        SOC_TYPE => LITEX_SPIBONE,
        PLATFORM => ALTERA,
        PHY_CONFIG => std_lxt_cfg,
        AUDIO_CONFIG => audio_config_2io,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 4096
    );
    constant global_system_cfg_cyc : t_global_system_cfg := (
        CLK_IN_SPEED => 12,
        SYS_CLK_NS_PER_TICK => 8,
        SOC_TYPE => LITEX_VEXRISCV_SDRAM,
        PLATFORM => ALTERA,
        PHY_CONFIG => std_lan8720a_cfg,
        AUDIO_CONFIG => audio_config_cyc,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 2048
    );
    constant global_system_cfg_c006 : t_global_system_cfg := (
        CLK_IN_SPEED => 50,
        SYS_CLK_NS_PER_TICK => 8,
        SOC_TYPE => LITEX_SPIBONE,
        PLATFORM => ALTERA,
        PHY_CONFIG => std_lan8720a_cfg,
        AUDIO_CONFIG => audio_config_2io,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 2048
    );
    -- Integration core: 100 MHz sys_clk fed directly (no PLL), RMII
    -- without MIIM, 8 in / 8 out TDM8, spibone control. For an external
    -- PLL MCLK (e.g. CS2000): with_ext_pll_mclk(global_system_cfg_rmii_tdm8_100m, true)
    constant global_system_cfg_x32 : t_global_system_cfg := (
        CLK_IN_SPEED => 100,
        SYS_CLK_NS_PER_TICK => 10,
        SOC_TYPE => LITEX_SPIBONE,
        PLATFORM => LATTICE,
        PHY_CONFIG => std_rmii_no_miim_cfg,
        AUDIO_CONFIG => audio_config_x32,
        STATIC_PTP_CONFIG => true,
        PTP_IN_SOFTWARE => true,
        ENABLE_METERING => false,
        PTP_MOVING_AVERAGE_DEPTH => 4,
        MCU_RX_RING_SIZE => 2048
    );

end package;

package body system_cfg_pkg is
    -- A variable of unconstrained type string is not allowed; returning
    -- string literals directly sizes the (unconstrained) return type per call.
    function platform_to_string (platform : in t_platforms) return string is
        begin
            if (platform = ALTERA) then return "ALTERA";
            elsif platform = GOWIN then return "GOWIN";
            elsif platform = LATTICE then return "LATTICE";
            elsif platform = XILINX then return "XILINX";
            end if;
        return "UNKNOWN";
        end;
    
    function To_Std_Logic(L : boolean) return std_logic is
        begin
        if L then
            return('1');
        else
            return('0');
        end if;
    end function To_Std_Logic;
    
    function with_vcxo_mclk (cfg : in t_global_system_cfg;
                             domain_clocks : in boolean := false) return t_global_system_cfg is
        variable r : t_global_system_cfg;
    begin
        r := cfg;
        r.AUDIO_CONFIG.MCLK_SOURCE := MCLK_SRC_VCXO;
        r.AUDIO_CONFIG.VCXO_DOMAIN_CLOCKS := domain_clocks;
        return r;
    end;

    function with_ext_pll_mclk (cfg : in t_global_system_cfg;
                                domain_clocks : in boolean := false) return t_global_system_cfg is
        variable r : t_global_system_cfg;
    begin
        r := cfg;
        r.AUDIO_CONFIG.MCLK_SOURCE := MCLK_SRC_EXT_PLL;
        r.AUDIO_CONFIG.VCXO_DOMAIN_CLOCKS := domain_clocks;
        return r;
    end;

    function with_soc_type (cfg : in t_global_system_cfg;
                            soc_type : in t_soc_types) return t_global_system_cfg is
        variable r : t_global_system_cfg;
    begin
        r := cfg;
        r.SOC_TYPE := soc_type;
        return r;
    end;

    function system_cfg_to_vector (cfg : in t_global_system_cfg) return std_logic_vector is    
        variable vector : std_logic_vector(71 downto 0);
    begin
        vector := to_std_logic(cfg.PTP_IN_SOFTWARE) 
        & to_std_logic(cfg.STATIC_PTP_CONFIG) 
        & to_std_logic(cfg.ENABLE_METERING)
        & "00000"
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.RX_DA_CFG.MAX_STREAMS, 8))
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.RX_DA_CFG.CHANNELS, 8))
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.RX_DA_CFG.BUFFER_DEPTH, 16))
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.TX_AD_CFG.MAX_STREAMS, 8))
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.TX_AD_CFG.CHANNELS, 8))
        & std_logic_vector(to_unsigned(cfg.AUDIO_CONFIG.TX_AD_CFG.BUFFER_DEPTH, 16));
        return vector;
    end;
end;