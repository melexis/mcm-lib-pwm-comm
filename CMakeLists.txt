idf_component_register(
    SRCS "src/pwm_comm.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "src"
    REQUIRES
    PRIV_REQUIRES driver
                  esp_driver_ledc
                  esp_driver_gpio
                  esp_driver_mcpwm
                  esp_timer
)
