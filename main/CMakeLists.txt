idf_component_register(
    SRCS "motor_control.c" "azimuth_tracker.c" "tracker_console.c" "solar_calc.c" "gps.c" "main.c"
        
        
        
        
    INCLUDE_DIRS "."
    REQUIRES
        esp_common
        console
        esp_driver_gpio
        esp_driver_rmt
        esp_driver_uart
        esp_rom
        esp_timer
        freertos
        log
        minmea
        nvs_flash
    
)
