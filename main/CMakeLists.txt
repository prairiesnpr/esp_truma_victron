set(bridge_srcs
    "main.c"
    "app_config.c"
    "board_hw.c"
    "event_log.c"
    "truma_lin.c"
    "shelly_rpc.c"
    "web_ui.c"
    "diagnostics.c"
    "crash_log.c"
    "storage_sleep.c"
    "notifications.c"
)

set(bridge_reqs
    nvs_flash
    esp_netif
    esp_event
    esp_http_server
    app_update
    esp_app_format
    driver
    lwip
    json
    mdns
    esp_driver_rmt
    esp_driver_uart
    esp_timer
    bt
    mbedtls
)

if(CONFIG_BRIDGE_NET_USB_NIC)
    list(APPEND bridge_srcs "usb_nic.c")
    list(APPEND bridge_reqs esp_tinyusb)
else()
    list(APPEND bridge_srcs "wifi_mgr.c")
    list(APPEND bridge_reqs esp_wifi)
endif()

if(CONFIG_BRIDGE_ENABLE_IDEALLED)
    list(APPEND bridge_srcs "idealled_ble.c")
endif()

idf_component_register(
    SRCS ${bridge_srcs}
    INCLUDE_DIRS "."
    REQUIRES ${bridge_reqs}
    EMBED_TXTFILES
        "../gx/install.sh"
        "../gx/uninstall.sh"
        "../gx/dbus_truma.py"
        "../gx/service_run.sh"
)

# Always regenerate the commit before compiling, even for incremental builds.
set(version_dir "${CMAKE_BINARY_DIR}/generated_version")
set(version_header "${version_dir}/build_version.h")
set(version_cmd ${PYTHON} "${CMAKE_CURRENT_LIST_DIR}/../tools/gen_build_version.py"
                "${CMAKE_CURRENT_LIST_DIR}/.." "${version_header}")
execute_process(COMMAND ${version_cmd} COMMAND_ERROR_IS_FATAL ANY)
add_custom_target(update_build_version ALL
    COMMAND ${version_cmd}
    BYPRODUCTS "${version_header}"
    VERBATIM)
add_dependencies(${COMPONENT_LIB} update_build_version)
target_include_directories(${COMPONENT_LIB} PRIVATE "${version_dir}")

# Record crashes in RTC memory and NVS; the existing OTA partition table stays unchanged.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler")

# Refuse a build whose generated sdkconfig disagrees with sdkconfig.defaults on LIN pins.
# sdkconfig is gitignored and keeps old values even when sdkconfig.defaults changes.
set(_pin_defaults "${CMAKE_SOURCE_DIR}/sdkconfig.defaults")
set(_pin_sdkconfig "${CMAKE_SOURCE_DIR}/sdkconfig")
foreach(_pin CONFIG_TRUMA_LIN_TX_GPIO CONFIG_TRUMA_LIN_RX_GPIO CONFIG_TRUMA_LIN_ENABLE_GPIO CONFIG_TRUMA_LIN_FAULT_GPIO)
    file(STRINGS "${_pin_defaults}" _want REGEX "^${_pin}=")
    file(STRINGS "${_pin_sdkconfig}" _got REGEX "^${_pin}=")
    if(NOT _want STREQUAL _got)
        message(FATAL_ERROR "${_pin} mismatch: sdkconfig.defaults has '${_want}' but sdkconfig has '${_got}'. Delete sdkconfig and rebuild.")
    endif()
endforeach()
