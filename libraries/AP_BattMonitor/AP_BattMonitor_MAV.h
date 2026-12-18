/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include "AP_BattMonitor_Backend.h"

#if AP_BATTERY_MAV_ENABLED

class AP_BattMonitor_MAV : public AP_BattMonitor_Backend {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_BattMonitor_MAV(AP_BattMonitor &mon,
                       AP_BattMonitor::BattMonitor_State &mon_state,
                       AP_BattMonitor_Params &params);

    void read() override;
    AP_BattMonitor::Failsafe update_failsafes() override;

    bool handle_battery_status(const mavlink_message_t &msg, const mavlink_battery_status_t &battery_status);

    bool has_voltage() const override { return _voltage_valid; }
    bool has_current() const override { return _fresh && _status.current_battery != -1; }
    bool has_temperature() const override { return _fresh && _status.temperature != INT16_MAX; }
    bool has_consumed_charge() const override { return _fresh && _status.current_consumed >= 0; }
    bool has_consumed_energy() const override { return _fresh && _status.energy_consumed >= 0; }
    bool has_time_remaining() const override { return _fresh && _status.time_remaining > 0; }
    bool has_cell_voltages() const override { return _have_cells; }
    bool reset_remaining(float percentage) override { return false; }
    uint32_t get_mavlink_fault_bitmask() const override { return _status.fault_bitmask; }
    const mavlink_battery_status_t &status() const { return _status; }

    bool capacity_remaining_pct(uint8_t &percentage) const override;

    int16_t configured_sysid() const { return _sysid.get(); }
    int16_t configured_compid() const { return _compid.get(); }
    int16_t configured_battery_id() const { return _battery_id.get(); }

private:
    bool matches_identity(const mavlink_message_t &msg, const mavlink_battery_status_t &battery_status) const;
    bool identity_is_configured() const;
    void update_voltage();
    void report_status(bool first_contact, bool transient_fault);

    AP_Int16 _sysid;
    AP_Int16 _compid;
    AP_Int16 _battery_id;

    // Only the receive buffer is shared with the MAVLink thread.
    struct Sample {
        mavlink_battery_status_t packet;
        uint32_t received_ms;
        uint32_t voltage_ms;
        uint8_t sysid;
        uint8_t compid;
        bool received;
        bool first_contact;
        bool voltage_valid;
        bool fault_seen;
        bool reset_estimate;
    };
    HAL_Semaphore _sem;
    Sample _pending {};
    bool source_changed(const Sample &sample) const;

    // Published by read() at the same time as the frontend state.
    mavlink_battery_status_t _status {};
    bool _fresh = false;
    bool _voltage_valid = false;
    bool _have_cells = false;
    uint8_t _last_report = UINT8_MAX;
    uint32_t _last_fault_mask = 0;
};

#endif // AP_BATTERY_MAV_ENABLED
