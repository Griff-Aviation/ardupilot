#pragma once

#include <AP_HAL/AP_HAL.h>
#include "AP_ESC_Telem.h"
#include <SITL/SITL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

class AP_ESC_Telem_SITL : public AP_ESC_Telem_Backend {
public:
    AP_ESC_Telem_SITL();

    void update();

protected:

private:
#if HAL_WITH_ESC_TELEM
    // each ESC's temperature wanders between these, toward a target
    // re-picked at random every few seconds
    static constexpr float temp_min_c = 25.0f;
    static constexpr float temp_max_c = 30.0f;
    static constexpr float temp_tau_s = 20.0f;

    float update_temperature(uint8_t esc, uint32_t now_ms);

    struct {
        float temp_c;
        float target_c;
        uint32_t next_target_ms;
        uint32_t last_ms;
    } esc_temp[ESC_TELEM_MAX_ESCS];
#endif
};

#endif
