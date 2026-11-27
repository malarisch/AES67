# Backend-neutral: system_cfg read + cache (built for every backend).
target_sources(app PRIVATE fpga_hal_syscfg.c)

if(CONFIG_FPGA_HAL_SPI OR CONFIG_FPGA_HAL_MOCK)
  target_sources_ifdef(CONFIG_FPGA_HAL_SPI  app PRIVATE fpga_hal_spi.c)
  target_sources_ifdef(CONFIG_FPGA_HAL_MOCK app PRIVATE fpga_hal_mock.c)

  # No CPU SoC (external MCU / mock): the register map comes straight from
  # the aes67_bridge LiteX build (the same absolute addresses every host
  # uses). The addresses shift with the generate.py CSR flags, so the
  # headers must be the ones of the bitstream this image is for:
  # -DAES67_BRIDGE_BUILD_DIR=<dir> selects another generate.py output
  # directory than litex_soc/build/aes67_bridge (relative to the app dir).
  if(AES67_BRIDGE_BUILD_DIR)
    get_filename_component(_bridge_dir "${AES67_BRIDGE_BUILD_DIR}" ABSOLUTE
                           BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../..")
  else()
    set(_bridge_dir "${CMAKE_CURRENT_SOURCE_DIR}/../../../../litex_soc/build/aes67_bridge")
  endif()
  set(LITEX_BRIDGE_INC "${_bridge_dir}/software/include")
  message(STATUS "AES67: aes67_bridge CSR headers from ${LITEX_BRIDGE_INC}")
  if(NOT EXISTS "${LITEX_BRIDGE_INC}/generated/csr.h")
    message(FATAL_ERROR
      "aes67_bridge generated headers not found at ${LITEX_BRIDGE_INC}.\n"
      "Run: cd litex_soc && python generate.py --target aes67_bridge")
  endif()
  # LiteX stubs must come before the generated directory.
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../eth_litex/litex_stubs)
  target_include_directories(app PRIVATE ${LITEX_BRIDGE_INC})
endif()

if(CONFIG_FPGA_HAL_SHELL)
  target_sources(app PRIVATE fpga_hal_shell.c)
endif()

if(CONFIG_FPGA_HAL_LITEX)
  target_sources(app PRIVATE fpga_hal_litex.c)

  # `_litex_target` is set in the top-level CMakeLists.txt based on BOARD.
  if(NOT _litex_target)
    message(FATAL_ERROR
      "CONFIG_FPGA_HAL_LITEX=y but no LiteX target resolved from BOARD=${BOARD}")
  endif()

  # LiteX stubs must come before the generated directory.
  target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../eth_litex/litex_stubs)
  # Merged CPU + aes67_bridge generated headers (see top-level CMakeLists).
  if(NOT DEFINED LITEX_GENERATED_INC)
    message(FATAL_ERROR "LITEX_GENERATED_INC is not set — expected from top-level app CMakeLists")
  endif()
  target_include_directories(app PRIVATE ${LITEX_GENERATED_INC})
endif()
