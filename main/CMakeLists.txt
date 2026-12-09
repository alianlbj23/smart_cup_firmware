idf_component_register(SRCS "boot_log.c" "main.c" "cup_state.c" "ble_gatt_svr.c" "drink_log.c" "tool_cmd.c" "ota_proto.c" "ble_ota.c" "led_status.c" "boot_log.c"
                    INCLUDE_DIRS "."
                    # ESP-IDF v6 的驅動拆成獨立元件，這裡明確列出用到的：
                    #   esp_driver_i2c  → driver/i2c_master.h（新版 I2C 主機驅動）
                    #   esp_driver_gpio → driver/gpio.h（IRQ / INT 計數）
                    #   esp_adc         → esp_adc/adc_oneshot.h、adc_cali（電池電壓）
                    #   esp_timer       → esp_timer_get_time()（即時顯示的時間欄）
                    #   bt              → NimBLE（ble_gatt_svr.c）
                    #   nvs_flash       → 喝水事件（drink_log.c）、BLE 控制器存 PHY 校正資料
                    #   esp_driver_usb_serial_jtag → usb_serial_jtag_is_connected()（接電腦時不進深度睡眠）、校正工具的序列埠指令（tool_cmd.c）
                    #   esp_pm          → 自動淺眠（休眠時 BLE 連線保持）；藍牙更新時鎖住 CPU 全速
                    #   app_update      → esp_ota_*（藍牙更新韌體，ble_ota.c）
                    #   mbedtls         → PSA 的 SHA-256（比對藍牙收到的韌體）
                    PRIV_REQUIRES esp_driver_i2c esp_driver_gpio esp_driver_ledc esp_adc esp_timer bt nvs_flash esp_driver_usb_serial_jtag esp_pm app_update mbedtls)
