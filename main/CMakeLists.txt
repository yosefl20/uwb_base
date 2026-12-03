idf_component_register(SRCS
                          main.cpp
                          ble_module.cpp
                          battery.cpp
                          dw3000.cpp
                          uwb_ranging.cpp
                      INCLUDE_DIRS "."
                          REQUIRES decadriver esp-nimble-cpp esp_adc)

set(COMPONENT_ADD_INCLUDEDIRS
    )


set(COMPONENT_ADD_INCLUDEDIRS
    )
