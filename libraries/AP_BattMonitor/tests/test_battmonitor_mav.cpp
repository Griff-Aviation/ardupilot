#include <AP_gtest.h>
#include <AP_BattMonitor/AP_BattMonitor_MAV.h>

#if AP_BATTERY_MAV_ENABLED

const AP_HAL::HAL &hal = AP_HAL::get_HAL();
static AP_BattMonitor monitor(0, {}, nullptr);

class MAVBattery : public ::testing::Test {
protected:
    AP_BattMonitor::BattMonitor_State state {};
    AP_BattMonitor_Params params;
    AP_BattMonitor_MAV driver {monitor, state, params};
    mavlink_message_t msg {};
    mavlink_battery_status_t packet {};

    void SetUp() override
    {
        state.type = AP_BattMonitor::Type::Mavlink;
        ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_SYS", 1));
        ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_CMP", 25));
        ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_ID", 1));
        msg.sysid = 1;
        msg.compid = 25;
        packet.id = 1;
        memset(packet.voltages, 0xff, sizeof(packet.voltages));
    }

    void publish()
    {
        ASSERT_TRUE(driver.handle_battery_status(msg, packet));
        driver.read();
    }
};

TEST_F(MAVBattery, PackVoltage)
{
    const struct {
        uint16_t values[3];
        float volts;
    } cases[] = {
        {{56000, UINT16_MAX, UINT16_MAX}, 56},
        {{65534, UINT16_MAX, UINT16_MAX}, 65.534f},
        {{65534, 6, UINT16_MAX}, 65.540f},
        {{65534, 2466, UINT16_MAX}, 68},
        {{65534, 14466, UINT16_MAX}, 80},
        {{65534, 65534, 932}, 132},
        {{4000, UINT16_MAX, 4100}, 8.1f},
        {{56000, UINT16_MAX, UINT16_MAX}, 56},
        {{UINT16_MAX, UINT16_MAX, UINT16_MAX}, 56},
        {{0, UINT16_MAX, UINT16_MAX}, 0},
    };
    for (const auto &c : cases) {
        memcpy(packet.voltages, c.values, sizeof(c.values));
        publish();
        EXPECT_NEAR(state.voltage, c.volts, 0.0005f);
    }
}

TEST_F(MAVBattery, Cells)
{
    for (uint8_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN; i++) {
        packet.voltages[i] = 4000;
    }
    for (uint8_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN; i++) {
        packet.voltages_ext[i] = 4000;
    }
    publish();
    EXPECT_NEAR(state.voltage, 56, 0.0005f);
    EXPECT_EQ(driver.has_cell_voltages(), ARRAY_SIZE(state.cell_voltages.cells) >= 14);
    for (const uint16_t mv : state.cell_voltages.cells) {
        EXPECT_EQ(mv, driver.has_cell_voltages() ? 4000 : UINT16_MAX);
    }
    packet.voltages_ext[1] = UINT16_MAX;
    packet.voltages_ext[2] = 1;
    packet.voltages_ext[3] = 0;
    publish();
    EXPECT_NEAR(state.voltage, 44.001f, 0.0005f);
    EXPECT_FALSE(driver.has_cell_voltages());
    packet.voltages[9] = UINT16_MAX;
    publish();
    EXPECT_NEAR(state.voltage, 36, 0.0005f);
    EXPECT_TRUE(driver.has_cell_voltages());
    EXPECT_EQ(state.cell_voltages.cells[9], UINT16_MAX);

    packet.voltages[0] = 65534;
    packet.voltages[1] = 14466;
    memset(&packet.voltages[2], 0xff, sizeof(packet.voltages) - 2 * sizeof(uint16_t));
    publish();
    EXPECT_FALSE(driver.has_cell_voltages());
    EXPECT_EQ(state.cell_voltages.cells[0], UINT16_MAX);
    EXPECT_NEAR(state.voltage, 80, 0.0005f);
    memset(packet.voltages, 0, sizeof(packet.voltages));
    memset(packet.voltages_ext, 0, sizeof(packet.voltages_ext));
    packet.voltages[0] = 56000;
    publish();
    EXPECT_FALSE(driver.has_cell_voltages());
    EXPECT_NEAR(state.voltage, 56, 0.0005f);
    for (uint8_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_LEN; i++) {
        packet.voltages[i] = 65534;
    }
    for (uint8_t i = 0; i < MAVLINK_MSG_BATTERY_STATUS_FIELD_VOLTAGES_EXT_LEN; i++) {
        packet.voltages_ext[i] = 65534;
    }
    publish();
    EXPECT_NEAR(state.voltage, 917.476f, 0.0005f);
}

TEST_F(MAVBattery, ExactSource)
{
    packet.voltages[0] = 10000;
    publish();
    packet.voltages[0] = 20000;
    msg.sysid = 2;
    EXPECT_FALSE(driver.handle_battery_status(msg, packet));
    msg.sysid = 1;
    msg.compid = 26;
    EXPECT_FALSE(driver.handle_battery_status(msg, packet));
    msg.compid = 25;
    packet.id = 0;
    EXPECT_FALSE(driver.handle_battery_status(msg, packet));
    driver.read();
    EXPECT_FLOAT_EQ(state.voltage, 10);
    ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_ID", -1));
    EXPECT_FALSE(driver.handle_battery_status(msg, packet));
    driver.read();
    EXPECT_FALSE(driver.has_voltage());
    ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_ID", 0));
    ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_SYS", 2));
    msg.sysid = 2;
    publish();
    EXPECT_FLOAT_EQ(state.voltage, 20);
    ASSERT_TRUE(AP_Param::set_object_value(&driver, driver.var_info, "MAV_CMP", 26));
    msg.compid = 26;
    packet.voltages[0] = UINT16_MAX;
    publish();
    EXPECT_FALSE(driver.has_voltage());
    EXPECT_FALSE(state.healthy);
}

TEST_F(MAVBattery, Freshness)
{
    const uint64_t start = (uint64_t(UINT32_MAX) - 1000) * 1000;
    hal.scheduler->stop_clock(start);
    publish();
    EXPECT_FALSE(state.healthy);
    packet.voltages[0] = 56000;
    ASSERT_TRUE(driver.handle_battery_status(msg, packet));
    packet.voltages[0] = UINT16_MAX;
    hal.scheduler->stop_clock(start + 5000000);
    publish();
    EXPECT_TRUE(state.healthy);
    EXPECT_NEAR(state.voltage, 56, 0.0005f);
    const uint32_t measured = state.last_time_micros;
    hal.scheduler->stop_clock(start + 5001000);
    publish();
    EXPECT_FALSE(state.healthy);
    EXPECT_FALSE(driver.has_voltage());
    EXPECT_TRUE(driver.has_current());
    EXPECT_EQ(state.last_time_micros, measured);
    packet.voltages[0] = 0;
    publish();
    EXPECT_TRUE(state.healthy);
    EXPECT_FLOAT_EQ(state.voltage, 0);
    hal.scheduler->stop_clock(start + 10001000);
    driver.read();
    EXPECT_TRUE(state.healthy);
    hal.scheduler->stop_clock(start + 10002000);
    driver.read();
    EXPECT_FALSE(state.healthy);
    EXPECT_FALSE(driver.has_current());
    EXPECT_FALSE(driver.has_temperature());
    EXPECT_FALSE(driver.has_consumed_charge());
    EXPECT_EQ(driver.get_mavlink_fault_bitmask(), 0U);
    packet.voltages[0] = 56000;
    publish();
    EXPECT_TRUE(state.healthy);
    hal.scheduler->stop_clock(0);
}

TEST_F(MAVBattery, IndependentMeasurements)
{
    packet.voltages[0] = 56000;
    packet.current_battery = -250;
    packet.temperature = -1234;
    packet.current_consumed = 4321;
    packet.energy_consumed = 3600;
    packet.time_remaining = 90;
    publish();
    uint8_t percent = 100;
    ASSERT_TRUE(driver.capacity_remaining_pct(percent));
    EXPECT_EQ(percent, 0);
    EXPECT_NEAR(state.current_amps, -2.5f, 0.001f);
    EXPECT_NEAR(state.temperature, -12.34f, 0.001f);
    EXPECT_FLOAT_EQ(state.consumed_mah, 4321);
    EXPECT_FLOAT_EQ(state.consumed_wh, 100);
    EXPECT_EQ(state.time_remaining, 90U);
    EXPECT_FALSE(driver.reset_remaining(100));
    state.voltage_resting_estimate = 60;
    packet.temperature = INT16_MAX;
    packet.current_battery = -1;
    packet.energy_consumed = -1;
    packet.time_remaining = INT32_MIN;
    packet.battery_remaining = 100;
    publish();
    EXPECT_TRUE(driver.capacity_remaining_pct(percent));
    EXPECT_EQ(percent, 100);
    EXPECT_FALSE(driver.has_time_remaining());
    EXPECT_EQ(state.time_remaining, 0U);
    EXPECT_FALSE(driver.has_temperature());
    EXPECT_FALSE(driver.has_current());
    EXPECT_FLOAT_EQ(driver.voltage_resting_estimate(), state.voltage);
    EXPECT_FALSE(driver.has_consumed_energy());
    EXPECT_TRUE(driver.has_consumed_charge());
    EXPECT_FLOAT_EQ(state.consumed_mah, 4321);
    packet.current_battery = 0;
    packet.temperature = 0;
    packet.current_consumed = -1;
    packet.energy_consumed = 36;
    packet.time_remaining = 0;
    for (int value : {-128, -1, 101, 127}) {
        packet.battery_remaining = value;
        publish();
        EXPECT_FALSE(driver.capacity_remaining_pct(percent));
    }
    EXPECT_TRUE(driver.has_current());
    EXPECT_TRUE(driver.has_temperature());
    EXPECT_FALSE(driver.has_consumed_charge());
    EXPECT_TRUE(driver.has_consumed_energy());
    EXPECT_FLOAT_EQ(state.consumed_wh, 1);
    EXPECT_FALSE(driver.has_time_remaining());

    packet.current_battery = -1;
    packet.current_consumed = INT32_MAX;
    packet.energy_consumed = INT32_MAX;
    publish();
    EXPECT_EQ(driver.status().current_consumed, INT32_MAX);
    EXPECT_EQ(driver.status().energy_consumed, INT32_MAX);
    packet.current_consumed = 20;
    packet.energy_consumed = 72;
    publish();
    publish();
    EXPECT_FLOAT_EQ(state.consumed_mah, 20);
    EXPECT_FLOAT_EQ(state.consumed_wh, 2);
    packet.current_consumed = 0;
    packet.energy_consumed = 0;
    publish();
    EXPECT_TRUE(driver.has_consumed_charge());
    EXPECT_TRUE(driver.has_consumed_energy());
    EXPECT_FLOAT_EQ(state.consumed_mah, 0);
    EXPECT_FLOAT_EQ(state.consumed_wh, 0);
}

TEST_F(MAVBattery, LocalVoltageDelay)
{
    using Failsafe = AP_BattMonitor::Failsafe;
    params._critical_voltage.set(50);
    params._low_voltage_timeout.set(6);
    packet.voltages[0] = 48000;
    hal.scheduler->stop_clock(1000000);
    publish();
    EXPECT_EQ(driver.update_failsafes(), Failsafe::None);
    state.resistance = 0.2f;
    state.voltage_resting_estimate = 51;
    hal.scheduler->stop_clock(8000000);
    driver.read();
    EXPECT_EQ(driver.update_failsafes(), Failsafe::Unhealthy);
    EXPECT_EQ(state.critical_voltage_start_ms, 0U);
    EXPECT_FLOAT_EQ(state.resistance, 0);
    EXPECT_FLOAT_EQ(state.voltage_resting_estimate, 0);

    // A new sample must start the full delay again, even during a source fault.
    packet.charge_state = MAV_BATTERY_CHARGE_STATE_FAILED;
    publish();
    EXPECT_EQ(driver.update_failsafes(), Failsafe::Unhealthy);
    hal.scheduler->stop_clock(12000000);
    publish();
    EXPECT_EQ(driver.update_failsafes(), Failsafe::Unhealthy);
    hal.scheduler->stop_clock(14001000);
    driver.read();
    EXPECT_EQ(driver.update_failsafes(), Failsafe::Critical);
    hal.scheduler->stop_clock(0);
}

TEST_F(MAVBattery, FaultsAndCapacity)
{
    packet.voltages[0] = 56000;
    for (uint8_t charge = 0; charge < MAV_BATTERY_CHARGE_STATE_ENUM_END; charge++) {
        packet.charge_state = charge;
        publish();
        EXPECT_EQ(state.healthy, charge != MAV_BATTERY_CHARGE_STATE_FAILED &&
                                 charge != MAV_BATTERY_CHARGE_STATE_UNHEALTHY);
    }
    packet.charge_state = MAV_BATTERY_CHARGE_STATE_OK;
    packet.fault_bitmask = 0x80000004U;
    publish();
    EXPECT_FALSE(state.healthy);
    EXPECT_EQ(driver.get_mavlink_fault_bitmask(), 0x80000004U);
    EXPECT_EQ(driver.update_failsafes(), AP_BattMonitor::Failsafe::Unhealthy);
    char reason[64];
    EXPECT_FALSE(driver.arming_checks(reason, sizeof(reason)));
    EXPECT_STREQ(reason, "unhealthy");
    ASSERT_TRUE(driver.handle_battery_status(msg, packet));
    packet.fault_bitmask = 0;
    packet.charge_state = MAV_BATTERY_CHARGE_STATE_CHARGING;
    packet.mode = MAV_BATTERY_MODE_HOT_SWAP;
    publish();
    EXPECT_TRUE(state.healthy);
    EXPECT_EQ(driver.status().mode, MAV_BATTERY_MODE_HOT_SWAP);
    EXPECT_EQ(driver.get_mavlink_fault_bitmask(), 0U);
    packet.battery_function = UINT8_MAX;
    packet.type = UINT8_MAX;
    packet.mode = UINT8_MAX;
    packet.charge_state = UINT8_MAX;
    publish();
    EXPECT_EQ(driver.status().battery_function, MAV_BATTERY_FUNCTION_UNKNOWN);
    EXPECT_EQ(driver.status().type, MAV_BATTERY_TYPE_UNKNOWN);
    EXPECT_EQ(driver.status().mode, MAV_BATTERY_MODE_UNKNOWN);
    EXPECT_EQ(driver.status().charge_state, MAV_BATTERY_CHARGE_STATE_UNDEFINED);
    EXPECT_TRUE(state.healthy);
    packet.fault_bitmask = 4;
    params._pack_capacity.set(1000);
    params._critical_capacity.set(250);
    packet.current_battery = -1;
    packet.current_consumed = 800;
    publish();
    EXPECT_EQ(driver.update_failsafes(), AP_BattMonitor::Failsafe::Critical);
    packet.current_consumed = -1;
    packet.fault_bitmask = 0;
    publish();
    EXPECT_TRUE(state.healthy);
    params._arming_minimum_capacity.set(100);
    EXPECT_FALSE(driver.arming_checks(reason, sizeof(reason)));
    packet.current_consumed = 0;
    publish();
    EXPECT_TRUE(driver.arming_checks(reason, sizeof(reason)));
}

#endif
AP_GTEST_MAIN()
