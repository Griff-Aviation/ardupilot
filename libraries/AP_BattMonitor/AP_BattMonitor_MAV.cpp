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
#include "AP_BattMonitor_config.h"

#if AP_BATTERY_MAV_ENABLED

#include "AP_BattMonitor_MAV.h"

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>

const AP_Param::GroupInfo AP_BattMonitor_MAV::var_info[] = {
    // @Param: MAV_SYS
    // @DisplayName: MAVLink battery source system id
    // @Description: Exact MAVLink system id this battery monitor accepts BATTERY_STATUS messages from. Set to -1 to leave the backend unconfigured.
    // @Range: -1 255
    // @User: Advanced
    AP_GROUPINFO("MAV_SYS", 31, AP_BattMonitor_MAV, _sysid, -1),

    // @Param: MAV_CMP
    // @DisplayName: MAVLink battery source component id
    // @Description: Exact MAVLink component id this battery monitor accepts BATTERY_STATUS messages from. Set to -1 to leave the backend unconfigured.
    // @Range: -1 255
    // @User: Advanced
    AP_GROUPINFO("MAV_CMP", 32, AP_BattMonitor_MAV, _compid, -1),

    // @Param: MAV_ID
    // @DisplayName: MAVLink battery source battery id
    // @Description: Exact BATTERY_STATUS id this battery monitor accepts. Set to -1 to leave the backend unconfigured.
    // @Range: -1 255
    // @User: Advanced
    AP_GROUPINFO("MAV_ID", 33, AP_BattMonitor_MAV, _battery_id, -1),

    // CHECK/UPDATE INDEX TABLE IN AP_BattMonitor_Backend.cpp WHEN CHANGING OR ADDING PARAMETERS

    AP_GROUPEND
};

AP_BattMonitor_MAV::AP_BattMonitor_MAV(AP_BattMonitor &mon,
                                       AP_BattMonitor::BattMonitor_State &mon_state,
                                       AP_BattMonitor_Params &params) :
    AP_BattMonitor_Backend(mon, mon_state, params)
{
    AP_Param::setup_object_defaults(this, var_info);
    _state.var_info = var_info;
    _state.healthy = false;
}

bool AP_BattMonitor_MAV::capacity_remaining_pct(uint8_t &percentage) const
{
    if (!_fresh || _status.battery_remaining < 0 || _status.battery_remaining > 100) {
        return false;
    }
    percentage = _status.battery_remaining;
    return true;
}

bool AP_BattMonitor_MAV::identity_is_configured() const
{
    return _sysid >= 0 && _compid >= 0 && _battery_id >= 0;
}

bool AP_BattMonitor_MAV::matches_identity(const mavlink_message_t &msg, const mavlink_battery_status_t &battery_status) const
{
    return identity_is_configured() && msg.sysid == _sysid &&
           msg.compid == _compid && battery_status.id == _battery_id;
}

static bool battery_fault(const mavlink_battery_status_t &packet)
{
    return packet.fault_bitmask != 0 ||
           packet.charge_state == MAV_BATTERY_CHARGE_STATE_FAILED ||
           packet.charge_state == MAV_BATTERY_CHARGE_STATE_UNHEALTHY;
}

bool AP_BattMonitor_MAV::source_changed(const Sample &sample) const
{
    return sample.received && (sample.sysid != _sysid || sample.compid != _compid || sample.packet.id != _battery_id);
}

bool AP_BattMonitor_MAV::handle_battery_status(const mavlink_message_t &msg, const mavlink_battery_status_t &battery_status)
{
    if (!matches_identity(msg, battery_status)) {
        return false;
    }

    WITH_SEMAPHORE(_sem);
    const uint32_t now = AP_HAL::millis();
    Sample &s = _pending;
    if (source_changed(s)) {
        // A new configuration must never inherit another battery's voltage.
        s = {};
        s.reset_estimate = true;
    }
    s.sysid = msg.sysid;
    s.compid = msg.compid;
    s.first_contact |= !s.received || now - s.received_ms > AP_BATT_MONITOR_TIMEOUT;
    s.received_ms = now;
    s.received = true;
    s.fault_seen |= battery_fault(battery_status);

    // Keep the last measured voltage through short gaps, even if two messages
    // arrive between reads. Other optional fields describe the latest frame.
    mavlink_battery_status_t packet = battery_status;
    bool measured = false;
    for (uint8_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN; i++) {
        measured |= packet.voltages[i] != UINT16_MAX;
    }
    if (s.voltage_valid && now - s.voltage_ms > AP_BATT_MONITOR_TIMEOUT) {
        s.voltage_valid = false;
        s.reset_estimate = true;
    }
    if (measured) {
        s.voltage_ms = now;
        s.voltage_valid = true;
    } else if (s.voltage_valid) {
        memcpy(packet.voltages, s.packet.voltages, sizeof(packet.voltages));
        memcpy(packet.voltages_ext, s.packet.voltages_ext, sizeof(packet.voltages_ext));
    }
    s.packet = packet;
    return true;
}

void AP_BattMonitor_MAV::update_voltage()
{
    auto &cells = _state.cell_voltages.cells;
    memset(cells, 0xff, sizeof(cells));
    _have_cells = false;
    if (!_voltage_valid) {
        return;
    }

    constexpr uint8_t base_len = MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN;
    constexpr uint8_t ext_len = MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN;
    uint32_t total_mv = 0;
    uint8_t count = 0;
    bool contiguous = true;
    bool full_base = true;
    for (uint8_t i = 0; i < base_len + ext_len; i++) {
        const bool ext = i >= base_len;
        if (ext && !full_base) {
            break;
        }
        const uint16_t mv = ext ? _status.voltages_ext[i-base_len] : _status.voltages[i];
        if (mv == UINT16_MAX || (ext && mv == 0)) {
            if (!ext) {
                full_base = false;
            }
            continue;
        }
        total_mv += mv;
        // Split pack totals start with 65534. Zero padding and gaps are
        // ambiguous, so only expose an unambiguous, complete cell list.
        contiguous &= count == i && mv != 0 && mv != UINT16_MAX - 1;
        if (i < ARRAY_SIZE(cells)) {
            cells[i] = mv;
        }
        count++;
    }
    _state.voltage = total_mv * 0.001f;
    _have_cells = contiguous && count > 1 && count <= ARRAY_SIZE(cells);
    if (!_have_cells) {
        memset(cells, 0xff, sizeof(cells));
    }
}

void AP_BattMonitor_MAV::read()
{
    Sample sample;
    {
        WITH_SEMAPHORE(_sem);
        const uint32_t now = AP_HAL::millis();
        if (source_changed(_pending) || (_pending.received && now - _pending.received_ms > AP_BATT_MONITOR_TIMEOUT)) {
            _pending = {};
            _pending.reset_estimate = true;
        } else if (_pending.voltage_valid && now - _pending.voltage_ms > AP_BATT_MONITOR_TIMEOUT) {
            _pending.voltage_valid = false;
            _pending.reset_estimate = true;
        }
        sample = _pending;
        _pending.first_contact = false;
        _pending.fault_seen = false;
        _pending.reset_estimate = false;
    }

    if (sample.reset_estimate) {
        reset_resistance_estimate();
        _state.low_voltage_start_ms = 0;
        _state.critical_voltage_start_ms = 0;
    }
    _fresh = sample.received;
    _voltage_valid = sample.voltage_valid;
    _status = sample.packet;
    if (!_voltage_valid) {
        memset(_status.voltages, 0xff, sizeof(_status.voltages));
        memset(_status.voltages_ext, 0, sizeof(_status.voltages_ext));
    }
    if (!_fresh) {
        _status.temperature = INT16_MAX;
        _status.current_battery = -1;
        _status.current_consumed = -1;
        _status.energy_consumed = -1;
        _status.battery_remaining = -1;
    }
    if (_status.charge_state >= MAV_BATTERY_CHARGE_STATE_ENUM_END) {
        _status.charge_state = MAV_BATTERY_CHARGE_STATE_UNDEFINED;
    }
    if (_status.battery_function >= MAV_BATTERY_FUNCTION_ENUM_END) {
        _status.battery_function = MAV_BATTERY_FUNCTION_UNKNOWN;
    }
    if (_status.type >= MAV_BATTERY_TYPE_ENUM_END) {
        _status.type = MAV_BATTERY_TYPE_UNKNOWN;
    }
    if (_status.mode >= MAV_BATTERY_MODE_ENUM_END) {
        _status.mode = MAV_BATTERY_MODE_UNKNOWN;
    }
    _state.healthy = _fresh && _voltage_valid && !battery_fault(_status);
    update_voltage();
    _state.last_time_micros = sample.voltage_ms * 1000U;
    _state.current_amps = has_current() ? _status.current_battery * 0.01f : 0;
    // The common estimator only updates with a positive discharge current.
    // Do not carry an older corrected voltage across a missing current sample.
    if (_voltage_valid && !is_positive(_state.current_amps)) {
        _state.voltage_resting_estimate = _state.voltage;
    }
    _state.consumed_mah = has_consumed_charge() ? _status.current_consumed : 0;
    _state.consumed_wh = has_consumed_energy() ? _status.energy_consumed / 36.0f : 0;
    _state.has_time_remaining = has_time_remaining();
    _state.time_remaining = _state.has_time_remaining ? _status.time_remaining : 0;
    if (has_temperature()) {
        _state.temperature = _status.temperature * 0.01f;
        _state.temperature_time = sample.received_ms;
    }
    report_status(sample.first_contact, sample.fault_seen && !battery_fault(_status));
}

void AP_BattMonitor_MAV::report_status(bool first_contact, bool transient_fault)
{
    if (GCS::get_singleton() == nullptr) {
        return;
    }
    const unsigned instance = _state.instance + 1;
    if (first_contact) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Battery %u MAV source %d/%d/%d", instance,
                      int(_sysid.get()), int(_compid.get()), int(_battery_id.get()));
    }
    const bool was_fault = _last_fault_mask != 0 || _last_report == MAV_BATTERY_CHARGE_STATE_FAILED ||
                           _last_report == MAV_BATTERY_CHARGE_STATE_UNHEALTHY;
    if (transient_fault && !was_fault) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Battery %u transient fault", instance);
    }
    // Reserve two values outside the charge-state enum for local timeouts.
    const uint8_t reason = !_fresh ? 255 : (!_voltage_valid && !battery_fault(_status)) ? 254 : _status.charge_state;
    if (reason == _last_report && _last_fault_mask == _status.fault_bitmask) {
        return;
    }
    _last_report = reason;
    _last_fault_mask = _status.fault_bitmask;
    if (battery_fault(_status)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "Battery %u state %u fault 0x%08lx", instance,
                      unsigned(_status.charge_state), (unsigned long)_status.fault_bitmask);
    } else if (!_fresh) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Battery %u MAVLink timeout", instance);
    } else if (!_voltage_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Battery %u voltage unavailable", instance);
    } else if (reason == MAV_BATTERY_CHARGE_STATE_LOW) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Battery %u reports low", instance);
    } else if (reason == MAV_BATTERY_CHARGE_STATE_CRITICAL) {
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Battery %u reports critical", instance);
    } else if (reason == MAV_BATTERY_CHARGE_STATE_EMERGENCY) {
        GCS_SEND_TEXT(MAV_SEVERITY_EMERGENCY, "Battery %u reports emergency", instance);
    } else if (was_fault) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Battery %u fault cleared", instance);
    }
}

AP_BattMonitor::Failsafe AP_BattMonitor_MAV::update_failsafes()
{
    const auto local = AP_BattMonitor_Backend::update_failsafes();
    if (!_state.healthy && local == AP_BattMonitor::Failsafe::None) {
        return AP_BattMonitor::Failsafe::Unhealthy;
    }
    return local;
}

#endif // AP_BATTERY_MAV_ENABLED
