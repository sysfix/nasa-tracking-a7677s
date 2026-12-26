# Source list for the NASA Tracking application.
#
# The original SDK CMakeLists.txt only needs one line:
#     INCLUDE(${CMAKE_SOURCE_DIR}/app/app_sources.cmake)
# When upgrading the SDK, overwrite with the new CMakeLists.txt then add that line back on the
# CONFIG_SIMCOM_PROTOCOL_V1 branch, instead of SET(app_src sc_application.c).
# The SDK entry point (userSpaceEntry) is in port/simcom_a7677s/port_entry.c.
#
#   app/                  application logic + peripheral drivers (call only hal/*.h)
#   hal/                  HAL interfaces (*.h)
#   port/simcom_a7677s/   HAL implementation for SIMCom A7677S (the only place that calls sAPI_*),
#                         board_pins.h (module pins / channels)

SET(NASA_APP_DIR  ${CMAKE_CURRENT_LIST_DIR})
SET(NASA_ROOT_DIR ${CMAKE_CURRENT_LIST_DIR}/..)
SET(NASA_PORT_DIR ${NASA_ROOT_DIR}/port/simcom_a7677s)

SET(app_src
    ${NASA_APP_DIR}/app_main.c
    ${NASA_APP_DIR}/app_indication.c
    ${NASA_APP_DIR}/drv_en25qh64a.c
    ${NASA_APP_DIR}/drv_lis3dsh.c
    ${NASA_APP_DIR}/app_nasa.c
    ${NASA_APP_DIR}/app_park_rules.c
    ${NASA_APP_DIR}/app_lxlt_rules.c
    ${NASA_APP_DIR}/app_network.c
    ${NASA_APP_DIR}/app_gps.c
    ${NASA_APP_DIR}/app_sms.c
    ${NASA_APP_DIR}/app_cmd.c
    ${NASA_APP_DIR}/app_com.c
    ${NASA_APP_DIR}/app_fota.c
    ${NASA_APP_DIR}/app_sim.c
    ${NASA_APP_DIR}/app_cfg.c
    ${NASA_APP_DIR}/app_backup.c
    ${NASA_APP_DIR}/app_utils.c
    # SDK-dependent files: change these only when changing chip / SDK
    ${NASA_PORT_DIR}/port_entry.c
    ${NASA_PORT_DIR}/port_log.c
    ${NASA_PORT_DIR}/port_os.c
    ${NASA_PORT_DIR}/port_periph.c
    ${NASA_PORT_DIR}/port_net.c
    ${NASA_PORT_DIR}/port_gnss.c
    ${NASA_PORT_DIR}/port_sms.c
    ${NASA_PORT_DIR}/port_fs_fota.c
)

# Older SDK CMakeLists.txt added this flag automatically when scfw_socket_errno.h was present; SDK 11/2024 dropped it.
# Keep it here so socket errno codes stay the same (and to avoid the "EDEADLK redefined" warning...).
if (EXISTS ${CMAKE_SOURCE_DIR}/sc_lib/${SCMODULE}/inc/scfw_socket_errno.h)
    ADD_DEFINITIONS(-DUSE_LWIP_ERRNO)
endif()

# NASA_ROOT_DIR: for #include "hal/hal_xxx.h"; hal/: for #include "hal_xxx.h" in the port;
# NASA_PORT_DIR: for #include "board_pins.h" (app_config.h) and "port_sdk.h"
INCLUDE_DIRECTORIES(
    ${NASA_APP_DIR}
    ${NASA_ROOT_DIR}
    ${NASA_ROOT_DIR}/hal
    ${NASA_PORT_DIR}
)
