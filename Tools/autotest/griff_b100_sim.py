#!/usr/bin/env python3
"""Simulate the Griff B100 payload/power module as MAVLink component 25.

Runs as a separate process alongside SITL -- it touches neither sim_vehicle.py
nor the firmware. SITL flies the airframe; this plays the part of the B100
bridge board that SITL has no model of, so GriffGroundControl sees a vehicle
that behaves like a real hybrid Griff.

Behaviour is taken from the real firmware (G135-B100-2022, branch nval-slimming:
v1.6.3 plus 0257a52 and d42e386):
  Project_files/GA_mavlink.cpp                -- command dispatch and ACK rules
  Project_files/griff/services/nval_status_encoding.hpp -- GFSTATUS, PWRSTAT
                                                 and BATSER packing
  Project_files/battery.cpp                   -- battery power-up state machine
  Project_files/griff/services/freja_*.{cpp,hpp} -- Freja CAN -> TUNNEL bridge
  docs/MavlinkNamedValueFloatFields.md        -- field catalog, rates, packing
  docs/GriffControlsCommandDebugAndAck.md     -- debug/ACK contract
  docs/FREJA_MAVLINK_TUNNEL_V1.md             -- TUNNEL payload wire format

which means, faithfully:
  * NAMED_VALUE telemetry from sysid 1 / compid 25. Normal mode is only
    GFSTATUS and PWRSTAT at 1 Hz, BATSER on change (checked at 1 Hz) and at
    least every 60 s, CANBO every 10 s and the claw pair at 5 Hz
  * everything else -- heartbeat, UART7 and parser diagnostics, the command
    debug block including GFCMDCNT, PDINSTAT, the rest of the CAN block and
    GXVER -- stays silent until Griff command 6250 param1=1
  * Griff commands are the range 6200..6251; 6200/6210/6220 are explicit
    set-state on param1, NOT toggles, and DENY any other param1
  * COMMAND_ACK is sent only for commands in the Griff range -- anything else
    aimed at compid 25 is answered with silence. The ACK is the only place a
    command's result appears: there is no result field any more
  * a Griff command whose target is not sysid 1 / compid 25 is counted in the
    debug block (GFCMDTGT=0) and never acked
  * COMMAND_INT is ignored outright, as handle_command_int() is a no-op
  * GFSTATUS packs H*1000000 + CCCC*100 + QQ: H 1 for a fresh Cube heartbeat
    or 2 for none in 5 s (counted from boot until the first one), CCCC the
    last Griff command, QQ 9*MAIN + 3*NAV + PLD with 0 OFF, 1 ON, 2 unknown --
    1000026 at boot
  * PWRSTAT packs 100*M + 10*B1 + B2: M counts controllers with a voltage
    frame under 2 s old reading over 20.00 V, and each battery digit is that
    pack's transistor feedback -- 0 none, 1 fresh OFF, 2 ON but stale, 4 fresh
    ON, 9 fresh but unusable. On Griff30 a power-on reads 11, then 411 through
    the 10 s B103 precharge, then 444; the hybrid's battery digits stay 0
  * BATSER packs the low 12 bits of both pack serials, serial1 << 12 | serial2
  * CLAWSTAT/CLAWLDKG go out only while a Griff Claw is announced on CAN;
    6220 latches a command the claw then follows (or not -- disarmed, absent,
    mid-travel) over its travel time, PD11 commands it too, and a silent claw
    reads -999 after 5 s and disappears after the 200 s payload timeout
  * on a hybrid airframe, the Freja EMU's telemetry leaves the board as two
    private MAVLink TUNNEL payloads every 200 ms -- 0x8001 HybridStatus (22 B)
    and 0x8002 Operator (29 B), broadcast to 0/0, unsigned big-endian, with
    B100's bridge state in byte 1 and the unavailable sentinels intact
  * BATTERY_STATUS for the two propulsion packs every 500 ms, ids 1 and 2,
    pack voltage in voltages[0] and zeros (not UINT16_MAX) in voltages[1..9],
    charge_state always OK -- getBatteryStatus() and the batteryTimer loop in
    GA_mavlink.cpp. The packs behind it are a plant model, not B100 behaviour.

That TUNNEL pair is how the shipping board actually delivers hybrid data, so it
is what this simulator publishes by default. The older NAMED_VALUE hybrid block
(ENGRPM, ENGTEMP, GENTEMP, BATTRSV, HYBSTAT, HYBREASON, HYBFLTIME) is NOT in the
B100 firmware and never was: per GriffCustomTelemetry.json those fields come from
the separate Griff_Hybrid_Telemetry draft. They are still available for the GCS
work that reads them -- --hybrid-transport nval sends them instead of the tunnel,
and "both" sends each -- but "tunnel" is the default because it is the truth.
Either way --no-hybrid omits the whole hybrid side.

Bridge state is B100's own namespace and never replaces a Freja ReasonCode. It
is 0 when a CAN cycle has been accepted within 500 ms, 1 when none ever has, and
2 once the last accepted cycle ages out; 1 and 2 both publish Freja status
INVALID (10) with reason 0 and the unavailable sentinels, rather than a stale but
plausible reading. A rejected frame never refreshes the sample, so an integrity
or source-id fault ages out to state 2 exactly as a silent bus does.

Usage -- pick the topology that matches what you are testing:

  1. Behind the autopilot, the way the real B100 sits on the Cube's UART7.
     The autopilot learns a route to 1/25, forwards Griff commands out to us
     and relays our telemetry back, so ANY GCS reaches us and the autopilot
     stops answering 6200 itself:

        term 1:  sim_vehicle.py -v ArduCopter --console --map \
                     -A "--serial5 tcp:5765"
                 (once, then restart: param set SERIAL5_PROTOCOL 2)
        term 2:  python3 Tools/autotest/griff_b100_sim.py \
                     --connect tcp:127.0.0.1:5765 -v

  2. Straight at QGC, for a quick telemetry-only demo. We only ever send, so
     QGC's UDP link adds us as a session target on our first packet and its
     commands come back to us -- but nothing else can reach us, and the
     autopilot answers Griff commands itself with MAV_RESULT_UNSUPPORTED:

        term 1:  sim_vehicle.py -v ArduCopter --console --map
        term 2:  python3 Tools/autotest/griff_b100_sim.py -v

Either way the GCS must address 1/25. A Griff command sent to the autopilot's
own component is answered by the autopilot, not by us: MAVLink_routing.cpp
rule 1e has it process anything for its system id whose target component it
has never seen, and no handler for 6200 means MAV_RESULT_UNSUPPORTED.

Modes:
    --mode sim    (default) coupled plant, real command semantics
    --mode sweep  ramp every ranged value through its range and cycle every
                  coded value, to check that dials and enum readouts render
    --faults      sim mode: lose the generator once running, to exercise the
                  degraded HYBSTAT/HYBREASON states

While it runs, the terminal is a console: type "help" for the command list.
Two ways to reach a state, because they prove different things --

    inject <stimulus>   feed the underlying condition (generator lost, EMU
                        stale, CAN integrity fail) and let the priority table
                        in GRIFF-HYB-SM-001 s2 pick the status, which is what
                        the HST-EMU cases in GRIFF-HYB-VER-001 actually verify
    force <FIELD> <v>   pin a published value outright, for the states Draft
                        0.1 defines but gives no stimulus for (DEGRADED_*,
                        UNKNOWN) and for showing a GCS every enum in turn

    scenario <name>     play a canned timeline of the above; "scenario list"

Commands are read line by line, so stdin can also be piped or scripted:

    echo "scenario gen-loss" | python3 Tools/autotest/griff_b100_sim.py -v

The default target (14550) is the port QGC listens on for SITL. This process
only sends -- it never binds a port -- so it does not fight MAVProxy's link,
and QGC's UDP link adds it as a session target on our first packet, which is
how the COMMAND_LONGs reach us.
"""

import argparse
import math
import os
import queue
import random
import select
import sys
import threading
import time

# COMMAND_ACK's target_system/target_component/progress fields are MAVLink 2
# extensions, and the real board acks with them populated, so ask pymavlink for
# the v2 dialect before it builds the MAVLink class.
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402  (must follow the MAVLINK20 setenv)
from pymavlink.mavutil import mavlink as mav1  # noqa: E402

# ------------------------------------------------------------ Griff MAV_CMDs

CMD_MAIN_POWER = 6200
CMD_NAV_LIGHTS = 6210
CMD_PAYLOAD = 6220
CMD_GIMBAL_HORIZON = 6230
CMD_GIMBAL_NADIR = 6231
CMD_GIMBAL_OBLIQUE = 6232
CMD_CAN_RESET = 6240
CMD_ETH_RESET = 6241        # in range, unimplemented -> UNSUPPORTED
CMD_VERBOSE_NVAL = 6250
CMD_UART7_RESTART_TEST = 6251

GRIFF_CMD_MIN = CMD_MAIN_POWER
GRIFF_CMD_MAX = CMD_UART7_RESTART_TEST
GIMBAL_CMDS = (CMD_GIMBAL_HORIZON, CMD_GIMBAL_NADIR, CMD_GIMBAL_OBLIQUE)

B100_SYSID = 1
B100_COMPID = 25            # MAV_COMP_ID_USER1
CUBE_COMPID = 1

UART7_TEST_MAX_COUNT = 100
UART7_TEST_MIN_INTERVAL_MS = 500
UART7_TEST_MAX_INTERVAL_MS = 60000
UART7_TEST_DEFAULT_INTERVAL_MS = 2000

# firmware packs GXVER as major*1000000 + minor*10000 + patch*100 + build;
# nval-slimming still carries version.h 1.6.3+0
GX_VERSION = 1 * 1000000 + 6 * 10000 + 3 * 100 + 0   # 1.6.3+0 -> 1060300

STALE_S = 5.0               # Cube heartbeat / parser / claw staleness threshold

# ------------------------------------------------------------- hybrid states

HYB_UNKNOWN, HYB_NOT_READY, HYB_READY, HYB_STARTING, HYB_NORMAL = 0, 1, 2, 3, 4
HYB_DEGRADED, HYB_LAND_SOON, HYB_GEN_LOST, HYB_RSV_LOW, HYB_EMERGENCY = 5, 6, 7, 8, 9
HYB_INVALID = 10

RSN_NONE, RSN_EMU_INVALID, RSN_EMU_STALE, RSN_EMU_MISSING = 0, 1, 2, 3
RSN_CAN_FAIL, RSN_GX_FAULT, RSN_MAV_STALE, RSN_SRC_INVALID = 4, 5, 6, 7

HYB_NAMES = {
    HYB_UNKNOWN: "UNKNOWN", HYB_NOT_READY: "NOT_READY", HYB_READY: "READY",
    HYB_STARTING: "STARTING", HYB_NORMAL: "NORMAL",
    HYB_DEGRADED: "DEGRADED_CONTINUE", HYB_LAND_SOON: "DEGRADED_LAND_SOON",
    HYB_GEN_LOST: "GENERATOR_LOST", HYB_RSV_LOW: "FORCED_LANDING_RESERVE_LOW",
    HYB_EMERGENCY: "EMERGENCY_POWER_ONLY", HYB_INVALID: "INVALID",
}
RSN_NAMES = {
    RSN_NONE: "NONE", RSN_EMU_INVALID: "EMU_DECLARED_INVALID",
    RSN_EMU_STALE: "EMU_STATUS_STALE", RSN_EMU_MISSING: "EMU_STATUS_MISSING",
    RSN_CAN_FAIL: "CAN_INTEGRITY_FAIL", RSN_GX_FAULT: "GX_BRIDGE_FAULT",
    RSN_MAV_STALE: "MAVLINK_STATUS_STALE", RSN_SRC_INVALID: "SOURCE_ID_INVALID",
}

# GRIFF-HYB-VER-001 s2 assumptions and GRIFF-HYB-SM-001 s4 thresholds
GEN_LOSS_DEBOUNCE_S = 0.5   # loss must persist this long before it may publish
RESERVE_LOW_S = 90.0        # below this -> RESERVE_LOW, or EMERGENCY if gen lost
RESERVE_NORMAL_S = 120.0    # needed to enter NORMAL out of STARTING
# GRIFF-HYB-ICD-001 s6 specifies 10 Hz nominal on all three segments, including
# autopilot -> CU, with a 1.0 s staleness timeout at the CU. That is the spec
# default here. It costs 7 msg/s per field on the GCS link, so --hybrid-rate
# lowers it when the extra traffic is not wanted.
HYB_PUBLISH_HZ = 10.0

# --------------------------------------------------- Freja MAVLink TUNNEL v1
# G135-B100-2022 docs/FREJA_MAVLINK_TUNNEL_V1.md, implemented in
# Project_files/griff/services/freja_mavlink_payload.cpp. The board forwards the
# Freja EMU's CAN cycle as two private TUNNEL payloads every 200 ms while the
# hybrid system is installed. Multibyte fields are unsigned big-endian and every
# unused payload byte is zero.

TUNNEL_HYBRID_TYPE = 0x8001
TUNNEL_HYBRID_LEN = 22
TUNNEL_OPERATOR_TYPE = 0x8002
TUNNEL_OPERATOR_LEN = 29
TUNNEL_PAYLOAD_BYTES = 128      # mavlink_tunnel_t.payload is fixed width
TUNNEL_VERSION = 1              # byte 0 of both payloads
TUNNEL_PUBLISH_HZ = 5.0         # the firmware's 200 ms FrejaTunnelTimer

U8_NA = 0xFF                    # "unavailable", not a measurement of zero
U16_NA = 0xFFFF

# Byte 1 of both payloads: B100's view of the CAN link, in its own namespace.
BRIDGE_FRESH, BRIDGE_NEVER, BRIDGE_STALE = 0, 1, 2
FREJA_CAN_HZ = 10.0             # Freja publishes its cycle at 10 Hz
FREJA_CAN_TIMEOUT_S = 0.5       # Receiver::hybrid() / operator_telemetry()
AGE_NEVER = 0xFFFF              # received_age_ms with no accepted cycle ever
AGE_MAX = 0xFFFE                # everything older saturates here
FREJA_REASON_MAX = 12           # the validator accepts 0..12; the drafts name 0..7
FREJA_MODEL_REVISION = 1

# Validity and state bits in the HybridStatus payload. B100's frame validator
# rejects a cycle with reserved bits set, so the sim must stay inside the same
# masks: input <= 0x7F, status <= 0x1F, reserve <= 0x3F, latch <= 0x07.
IN_BUS, IN_GEN, IN_ENGINE, IN_FUEL, IN_RESERVE = 0x01, 0x02, 0x04, 0x08, 0x40
ST_ENGINE_RUN, ST_GEN_ONLINE, ST_CHARGING, ST_FUEL_LOW = 0x01, 0x02, 0x04, 0x08
RSV_ESTIMATED, RSV_LOW, RSV_CRITICAL = 0x01, 0x02, 0x04
LATCH_GEN_LOST, LATCH_RESERVE_LOW = 0x01, 0x02

# Criteria flags: which NORMAL-entry tests the EMU implements, which of those are
# configured on this airframe, and which are satisfied right now.
CRIT_RESERVE, CRIT_GEN, CRIT_ENGINE, CRIT_THERMAL = 0x01, 0x02, 0x04, 0x08
CRIT_IMPLEMENTED = CRIT_RESERVE | CRIT_GEN | CRIT_ENGINE | CRIT_THERMAL
CRIT_CONFIGURED = CRIT_RESERVE | CRIT_GEN | CRIT_ENGINE

# Operator payload flags. Each value is replaced by its unavailable sentinel
# when the matching bit is clear, even if the raw reading looks plausible.
PWR_VBUS, PWR_GEN = 0x01, 0x02
NRG_SOC, NRG_SOC_ESTIMATED, NRG_BAT12, NRG_BAT34 = 0x01, 0x02, 0x04, 0x08
PRP_RPM, PRP_FUEL1, PRP_FUEL2 = 0x01, 0x04, 0x08
THM_GEN_MOTOR, THM_GEN_CTRL, THM_CHT, THM_BATTERY = 0x01, 0x02, 0x04, 0x08

BRIDGE_NAMES = {BRIDGE_FRESH: "FRESH", BRIDGE_NEVER: "NO_CYCLE",
                BRIDGE_STALE: "STALE"}

AMBIENT_C = 15.0
IDLE_RPM = 2400.0
CRUISE_RPM = 6200.0
ENG_RUN_C = 96.0
GEN_RUN_C = 74.0
RESERVE_FULL_S = 300.0      # BATTRSV is seconds of reserve, not capacity
FLT_TIME_NOMINAL_S = 180.0  # HYBFLTIME is "Forced Landing Time"
CLAW_LOAD_KG = 12.4
STALE_SENTINEL = -999.0     # CLAWLDKG / CLAWSTAT stale marker

# ------------------------------------------------------------- Griff Claw
# What B100 knows and publishes is from G135-B100-2022 v1.6.3: payload.{hpp,cpp}
# (type detection, status word, 200 s timeout, command re-sent every 100 ms),
# GA_mavlink.cpp (the 5 Hz ClawLoadCellBroadcastTimer block and 6220) and
# project_main.cpp (PD11). The physical claw -- travel time, its own arm switch,
# load in kg x10 -- is from the claw MCU firmware, GRIFF-CLAW Core/Src/main.c
# and stm32f0xx_it.c, used only where B100 says nothing.
PAYLOAD_NONE, PAYLOAD_CLAW = 0, 1   # payload::payloadNone / payload::griffClaw
PAYLOAD_TIMEOUT_S = 200.0   # payloadTimeout: no payload CAN for this long -> none
CLAW_ANNOUNCE_S = 2.0       # claw power-up until its first CAN frame reaches B100
# The claw's TIM3 interrupt (16 MHz / 320 / 10001 = 5 Hz) sends the type
# announce and the status frame back to back on every tick.
CLAW_CAN_HZ = 5.0
# ACTUATOR_SHUTOFF = 15: the motor is cut when the 200 ms tick counter, started
# at 0 by the command, passes 15 -- 16 ticks, 3.0-3.2 s depending on the phase
# of the first one. The claw ignores every command while that counter runs.
CLAW_TRAVEL_S = 3.2
CLAW_RELEASE_TAU_S = 0.3    # load cell settling once the jaws let go
CLAW_KGX10_MAX = 0xFFFF     # status[1] is uint16 kg x10

# The status word: STATUS_BYTE_2 is the high byte, STATUS_BYTE_1 the low byte.
# Only bit 8 is relied on (by B100's naming and by GGC). Bits 9..12 carry the
# names payload.hpp gives them, but their polarity is unconfirmed, so they stay
# 0 unless --claw-status-bits asks for them. The low byte is unknown: always 0.
CLAW_POSITION_BIT = 1 << 8  # actuator_position: 1 open, 0 closed
CLAW_COMMAND_BIT = 1 << 9   # actuator_command  (provisional)
CLAW_POWER_BIT = 1 << 10    # actuator_power    (provisional)
CLAW_ARMED_BIT = 1 << 11    # armed_state       (provisional)
CLAW_RX_OK_BIT = 1 << 12    # rx_message_status (provisional)

# ------------------------------------------------------------- nav lights
# handle_command_navLigthsOnOff sets or clears B103 digital outputs 5 and 6 --
# board 1 (CAN 0xC1), bits 5 and 6 -- and b103.cpp writeOutputs() sends that
# output byte in ONE CAN frame, never repeated. B103's status frames carry no
# output state and B100 publishes none, so nothing confirms the lamps: GFNAV and
# the NAV trit of GFSTATUS are only the latched command. The lamp state below is
# what the sim knows and the GCS cannot.
NAV_LIGHT_BITS = (1 << 5) | (1 << 6)

# Freja operator-telemetry plant. None of these are B100 fields either; they are
# the quantities the 0x8002 payload carries, modelled plausibly so that a CU
# decoder has something with the right shape and units to render.
BUS_NOMINAL_V = 53.2        # generator online
BUS_RESERVE_V = 47.5        # flying on the battery reserve
# Pack voltage is measured at the batteries, so it does not follow the bus: the
# packs read their state of charge whether or not main power is closed.
BAT_EMPTY_V = 45.0
BAT_FULL_V = 54.6
BAT_SAG_V = 1.5             # under reserve-only load
GEN_FULL_W = 19000.0        # aggregate generator output at cruise
BATT_RUN_C = 32.0
FUEL_BURN_PCT_S = 0.012     # per tank, per second, at cruise rpm
FUEL_LOW_PCT = 15.0
RESERVE_CRITICAL_S = 30.0

# ------------------------------------------------------- propulsion packs
# What B100 sends is GA_mavlink.cpp getBatteryStatus(), called for each of
# Battery.hpp's numBatteries packs from the 500 ms batteryTimer loop and
# encoded from 1/25 like everything else on UART7: id = index + 1, so the packs
# are ids 1 and 2 -- not 0 and 1, which are the autopilot's own monitors.
PACK_COUNT = 2                  # Battery.hpp numBatteries
PACK_PUBLISH_HZ = 2.0           # batteryTimer(500)
# The packs themselves are a plant model; none of this is B100 behaviour. Pack
# voltage tops out at the 60 V that models/griff-60v.json gives the physics
# battery, and follows a Li-ion rest-voltage curve (per cell, 4.20 V full)
# scaled to it.
#
# Load, sag and capacity are fitted to a real flight log (CubeOrangePlus,
# ~5 min mission, two packs). B100 can't see the load, but the plant can: the
# sim reads SITL's throttle (VFR_HUD) and MOT_THST_HOVER over its own SERIAL5
# link, purely as a plant input, and draws per pack
#     PACK_HOVER_A * (throttle / MOT_THST_HOVER) ** PACK_THR_EXP,
# which the log fits at 101 A and 1.36 (88-132 A per pack in flight). A slow
# random wander stands in for wind and manoeuvring (the log's +-15 %). Without
# throttle data the packs fall back to PACK_HOVER_A whenever armed.
#
# Sag is a series resistance plus one polarisation branch: the log drops
# 2.9 V on the 132 A takeoff step (~22 mOhm) and recovers 16 mOhm worth within
# 2 s of landing and ~20 mOhm by 15 s. The packs hold about 60 Ah each (16 %
# of SoC for ~9.3 Ah drawn).
PACK_FULL_V = 60.0
PACK_CELL_OCV = ((0.0, 3.00), (5.0, 3.30), (10.0, 3.45), (20.0, 3.55),
                 (40.0, 3.65), (60.0, 3.78), (80.0, 3.95), (100.0, 4.20))
PACK_R0_OHM = 0.016             # instant sag, per pack
PACK_R1_OHM = 0.005             # polarisation, settles over PACK_R1_TAU_S
PACK_R1_TAU_S = 10.0
PACK_IDLE_A = 1.2               # avionics only, disarmed
PACK_HOVER_A = 101.0            # per pack, at MOT_THST_HOVER
PACK_THR_EXP = 1.36
PACK_WANDER = 0.08              # 1-sigma load wander, fraction of the load
PACK_WANDER_TAU_S = 8.0
PACK_THROTTLE_STALE_S = 2.0     # no VFR_HUD for this long: armed = hover
PACK_SPOOL_TAU_S = 0.8          # BMS current filter
PACK_CAPACITY_AH = 60.0
# The BMS reports discharge as negative amps (int16 on CAN), battery.cpp keeps
# them in a uint16, and getBatteryStatus() multiplies by 100, which wraps back
# to the same negative cA: the real log shows BAT.Curr down to -132 A. That
# also leaves the autopilot's resistance estimate (BAT.VoltR/Res) at 0, since
# it ignores non-positive current. --pack-current-positive flips it.
PACK_CURRENT_SIGN = -1
PACK_SOC_DEFAULT = (80.0, 60.0) # visibly different, so a mix-up shows in a GCS
PACK_TEMP_TAU_S = 300.0
# Nothing in either repo gives a real pack serial; these are the firmware doc's
# own BATSER example, so the packed value can be checked against it (4219911).
PACK_SERIAL_DEFAULT = (1030, 1031)

# ------------------------------------------------- PWRSTAT, BATSER, power-up
# nval_status_encoding.hpp on nval-slimming, fed by battery.cpp (the BMS
# frames B100 records) and motor_controller_service.cpp (the controllers'
# voltage frames). Times are kept in ms, as the board does, so that "stale at
# exactly 2000 ms" means what it says.
POWER_STATUS_TIMEOUT_MS = 2000  # kPowerStatusTimeoutMs: fresh is < 2000 ms
POWER_VOLTAGE_MIN_CV = 2000     # kPowerVoltageThresholdCv: strictly > 20.00 V
BATSER_PERIOD_MS = 60000        # kBatterySerialPublishPeriodMs
CUBE_HB_TIMEOUT_MS = 5000       # kCubeHeartbeatTimeoutMs
# 0x021 transistor status, bits 0-5 (Akku CAN-Messages V0.5): 0x10 is HCFET
# alone, both FETs off under host control; 0x23 is FET request + DSG + CHG.
# Anything else is unknown to B100. 0x21 -- requested, but only the charge FET
# closed -- is the sim's choice of one for "inject bat-fault".
TRANSISTOR_MASK = 0x003F
TRANSISTOR_OFF = 0x0010
TRANSISTOR_ON = 0x0023
TRANSISTOR_FAULT = 0x0021
BMS_DISCOVERY_S = 5.0           # PollConnectedTime: serials re-read every 5 s
BMS_TLM_WINDOW_S = 5.0          # tlmTime: a pack silent for a whole window is zeroed
# BatteryManager::StateMachine() runs a 50 ms step. States 1-5 (broadcast on,
# both packs heard, 200 ms, BMS error and pack-voltage checks) take about
# 0.4 s; state 10 sends the B103 precharge command and state 11 then waits 200
# steps -- 10 s for anything but HerSi -- before prechargeDone() decides
# whether the packs are told to switch on. States 21 and 30 hold 3 s more
# before the machine is idle and takes another request. The checks in states
# 2-5 always pass here: note that the default packs (80/60 %) are 2.4 V apart,
# which the board's 1.00 V limit (maxVoltageDiff) would refuse.
PRECHARGE_START_S = 0.4
PRECHARGE_WAIT_S = 10.0
POWER_VERIFY_S = 3.0
# The controllers: a G30 has four SiliXcon FALCONs (MCONEXP 4), and both sim
# frames are quads. Each sends its 0x620 battery frame, which carries the
# DC-link voltage PWRSTAT counts, every tick here; online for prechargeDone()
# means any frame within 1 s. The FALCONs are taken to run off the link they
# measure, so they are silent below MC_BOOT_V -- an assumption, as is the
# link's time constant through the precharge resistor and on bleed-down.
MC_COUNT = 4
MC_ONLINE_TIMEOUT_MS = 1000     # check_online() default timeout
MC_BOOT_V = 10.0
LINK_TAU_S = 1.0

# --------------------------------------------------------------- field sets
# Grouped by publish schedule, in the order GA_mavlink.cpp sends them on
# nval-slimming. CUBEHBTO, GFCMDID, GFCMDRES and GFSTATE are gone altogether,
# verbose included; GFSTATUS carries what the first, second and fourth said.
#
# The verbose set skips the precharge block (PCHSTAT, AIRFRAME, MCONEXP,
# MCONCNT, MCONMASK, PCHSM, PCHSTEP, PCHCMD, PCHFAIL) that the board sends
# between GFSTATUS/PWRSTAT and CMDLGCNT: the sim does not model the B103 or
# the state-machine counters behind it.

NORMAL_1HZ = ("GFSTATUS", "PWRSTAT")
VERBOSE_1HZ = (
    # publish_cube_heartbeat_debug_telemetry_1hz
    "HBPKTCNT", "CUBEHBCN", "HBID", "HBAUTO",
    # publish_uart7_mavlink_parse_debug_telemetry_1hz
    "U7RXCNT", "U7RXAGE", "U7BACKLG", "U7DRNTO",
    "MVPKTCNT", "MVPKTAGE", "MVMSGID", "MVSTATE", "MVPERR", "MVOVR", "MVPARSETO",
    "U7ERR", "U7RXSTA", "U7TXSTA", "U7HALRC",
    "U7ARMCNT", "U7RSTCNT", "U7TSTCNT", "U7TSTREM",
    # publish_griff_command_debug_telemetry_1hz, after GFSTATUS and PWRSTAT
    "CMDLGCNT", "CMDLGID", "CMDLGTGT", "PDINSTAT",
    "GFCMDP1", "GFCMDTGT", "GFCMDSYS", "GFCMDCMP", "GFCMDSEQ", "GFCMDCNT",
    "GFMAIN", "GFNAV", "GFPLD", "GFGIMBAL", "GFRESET", "GFCMDAGE",
)
# publish_battery_serial_telemetry_1hz: checked every second, sent on the first
# check, on change, and otherwise every 60 s
BATSER_ON_CHANGE = ("BATSER",)
CLAW_5HZ = ("CLAWLDKG", "CLAWSTAT")
CAN_10S_NORMAL = ("CANBO",)
CAN_10S_VERBOSE = ("CANERRHI", "CANERRLO", "CANRA", "CANRS", "CANEV", "CANLEC")
VERSION_60S_VERBOSE = ("GXVER",)   # publish_version_telemetry_60s returns early
HYBRID_FIELDS = ("ENGRPM", "ENGTEMP", "GENTEMP", "BATTRSV",
                 "HYBSTAT", "HYBREASON", "HYBFLTIME")

# Sent as NAMED_VALUE_INT; everything else goes as NAMED_VALUE_FLOAT.
# The real board sends all of these as NAMED_VALUE_FLOAT, but QGC's fact group
# handles both and the shipped JSON types many of them "int", so integral
# fields go out as INT here to exercise the 252 path too. --all-float matches
# the firmware byte-for-byte instead.
INT_VALUES = frozenset((
    "HBPKTCNT", "CUBEHBCN", "HBID", "HBAUTO",
    "U7RXCNT", "U7BACKLG", "U7ERR", "U7RXSTA", "U7TXSTA", "U7HALRC",
    "U7ARMCNT", "U7RSTCNT", "U7TSTCNT", "U7TSTREM", "U7DRNTO",
    "MVPKTCNT", "MVMSGID", "MVSTATE", "MVPERR", "MVOVR", "MVPARSETO",
    "CMDLGCNT", "CMDLGID", "CMDLGTGT",
    "GFCMDCNT", "GFCMDTGT", "GFCMDSYS", "GFCMDCMP",
    "GFCMDSEQ", "GFMAIN", "GFNAV", "GFPLD", "GFGIMBAL", "GFRESET",
    "GFSTATUS", "PWRSTAT", "BATSER", "PDINSTAT",
    "CANBO", "CANERRHI", "CANERRLO", "CANRA", "CANRS", "CANEV", "CANLEC",
    "GXVER", "HYBSTAT", "HYBREASON",
))
# CLAWSTAT is deliberately not in INT_VALUES: it is a status word carried as a
# float, and the GCS decodes it from NAMED_VALUE_FLOAT exactly as B100 sends it.
# GFSTATUS (at most 2999926) and BATSER (at most 0xFFFFFF) are sized by the
# firmware to stay exact in a float, so --all-float loses nothing on them.

SWEEP_RANGES = (
    ("ENGRPM", 0.0, 8000.0),
    ("ENGTEMP", -20.0, 150.0),
    ("GENTEMP", -20.0, 150.0),
    ("BATTRSV", 0.0, 300.0),
    ("HYBFLTIME", 0.0, 180.0),
    ("CLAWLDKG", 0.0, 99.9),    # GGC renders "xx.x kg"
)
SWEEP_ENUMS = (
    # off; precharging; on; packs' 0x021 stale; pack 2 unknown; one controller
    # silent; the hybrid, whose battery digits are always 0
    ("PWRSTAT", (11, 411, 444, 422, 449, 344, 400)),
    ("HYBSTAT", tuple(range(11))),
    ("HYBREASON", tuple(range(8))),
    # boot; no Cube heartbeat at boot; Main ON after 6200; the firmware doc's
    # 6220 example; that with the heartbeat lost; everything ON after 6210
    ("GFSTATUS", (1000026, 2000026, 1620017, 1622010, 2622010, 1621013)),
    ("BATSER", (0, 4219911, 0xFFFFFF)),
    ("GFMAIN", (-1, 0, 1)),
    ("GFNAV", (-1, 0, 1)),
    ("GFPLD", (-1, 0, 1)),
    ("GFGIMBAL", (-1, 6230, 6231, 6232)),
    ("CMDLGTGT", (-1, 0, 1)),
    ("PDINSTAT", (0, 1, 10, 11)),
    ("U7RXSTA", (32, 34)),
    ("U7TXSTA", (32, 33)),
    ("U7HALRC", (0, 1, 2, 3)),
    ("CLAWSTAT", (0, CLAW_POSITION_BIT, -999)),    # closed, open, stale
)


def lag(current, target, dt, tau):
    """First-order approach of current toward target with time constant tau."""
    return current + (target - current) * (1.0 - math.exp(-dt / tau))


# ------------------------------------------------ NAMED_VALUE packing
# nval_status_encoding.hpp, function for function, with the same integer
# arguments and ms times, so that the firmware's own test vectors apply as-is.


def griff_state_trit(latched):
    """GA_mavlink.cpp griff_state_trit(): 0 OFF, 1 ON, 2 unknown (-1)."""
    if latched < 0:
        return 2
    return 1 if latched >= 0.5 else 0


def pack_griff_status(heartbeat_timed_out, command_id, main, nav, payload):
    """GFSTATUS = H*1000000 + CCCC*100 + QQ, QQ = 9*MAIN + 3*NAV + PAYLOAD."""
    heartbeat = 2 if heartbeat_timed_out else 1
    return heartbeat * 1000000 + command_id * 100 + main * 9 + nav * 3 + payload


def is_recent(seen, now_ms, last_seen_ms, timeout_ms):
    return seen and (now_ms - last_seen_ms) < timeout_ms


def battery_power_state(battery_can_recent, transistor_status_seen, now_ms,
                        transistor_status_last_seen_ms, transistor_status):
    """One PWRSTAT battery digit: 0 no usable status and not last ON, 1 fresh
    OFF, 2 last ON but stale, 4 fresh ON, 9 fresh but unknown/unusable."""
    status = transistor_status & TRANSISTOR_MASK
    if is_recent(transistor_status_seen, now_ms, transistor_status_last_seen_ms,
                 POWER_STATUS_TIMEOUT_MS):
        if status == TRANSISTOR_OFF:
            return 1
        if status == TRANSISTOR_ON:
            return 4
        return 9
    if transistor_status_seen and status == TRANSISTOR_ON:
        return 2
    return 9 if battery_can_recent else 0


def pack_power_status(motor_count, battery1, battery2):
    """PWRSTAT = 100*M + 10*B1 + B2."""
    return motor_count * 100 + battery1 * 10 + battery2


def pack_battery_serials(serial1, serial2):
    """BATSER: the low 12 bits of each serial, serial1 in the upper half."""
    return ((serial1 & 0x0FFF) << 12) | (serial2 & 0x0FFF)


def should_publish_battery_serials(has_published, last_value, value, now_ms,
                                   last_publish_ms):
    return (not has_published or value != last_value
            or now_ms - last_publish_ms >= BATSER_PERIOD_MS)


def count_recent_voltage_above(samples, now_ms, min_voltage_cv, timeout_ms):
    """MotorControllerService::count_recent_voltage_above() over (seen,
    last_seen_ms, voltage_cv) samples, one per configured controller."""
    return sum(1 for seen, last_seen_ms, voltage_cv in samples
               if is_recent(seen, now_ms, last_seen_ms, timeout_ms)
               and voltage_cv > min_voltage_cv)


# ------------------------------------------------ TUNNEL payload encoding
# Byte-for-byte freja_mavlink_payload.cpp. Keep the two in step: the CU decoder
# this exercises is written against the table in FREJA_MAVLINK_TUNNEL_V1.md, so
# a field that moves here without moving there is a silent wire break.


def _u8(value):
    return int(max(0, min(0xFF, round(value))))


def _u16(value):
    return int(max(0, min(0xFFFF, round(value))))


def _put_u16(buf, offset, value):
    buf[offset] = (value >> 8) & 0xFF
    buf[offset + 1] = value & 0xFF


def _put_u32(buf, offset, value):
    value &= 0xFFFFFFFF
    buf[offset] = (value >> 24) & 0xFF
    buf[offset + 1] = (value >> 16) & 0xFF
    buf[offset + 2] = (value >> 8) & 0xFF
    buf[offset + 3] = value & 0xFF


def encode_hybrid_tunnel(f, tick_ms):
    """22-byte payload type 0x8001.

    A nonzero bridge state publishes INVALID with reason 0 and leaves the rest
    zero, rather than a stale but plausible status -- that distinction is the
    whole point of the bridge-state byte, so it is not a shortcut here either.
    """
    b = bytearray(TUNNEL_PAYLOAD_BYTES)
    b[0] = TUNNEL_VERSION
    b[1] = f["bridge"]
    if f["bridge"] == BRIDGE_FRESH:
        b[2] = f["sequence"]
        b[3] = f["status"]
        b[4] = f["reason"]
        b[5] = f["input_flags"]
        b[6] = f["status_flags"]
        _put_u16(b, 7, _u16(f["reserve_s"])
                 if f["input_flags"] & IN_RESERVE else U16_NA)
        _put_u16(b, 9, _u16(f["model_revision"]))
        b[11] = f["reserve_flags"]
        b[12] = f["implemented_flags"]
        b[13] = f["configured_flags"]
        b[14] = f["satisfied_flags"]
        b[15] = f["latch_flags"]
    else:
        b[3] = HYB_INVALID
        _put_u16(b, 7, U16_NA)
    _put_u16(b, 16, f["age_ms"])
    _put_u32(b, 18, tick_ms)
    return b


def encode_operator_tunnel(f, tick_ms):
    """29-byte payload type 0x8002."""
    b = bytearray(TUNNEL_PAYLOAD_BYTES)
    b[0] = TUNNEL_VERSION
    b[1] = f["bridge"]
    if f["bridge"] == BRIDGE_FRESH:
        pwr = f["power_flags"]
        nrg = f["energy_flags"]
        prp = f["propulsion_flags"]
        thm = f["thermal_flags"]
        b[2] = f["sequence"]
        _put_u16(b, 3, _u16(f["bus_v"] * 10.0) if pwr & PWR_VBUS else U16_NA)
        _put_u16(b, 5, _u16(f["gen_w"] / 100.0) if pwr & PWR_GEN else U16_NA)
        b[7] = pwr
        _put_u16(b, 8, _u16(f["soc_pct"] * 10.0) if nrg & NRG_SOC else U16_NA)
        b[10] = _u8(f["bat12_v"] * 2.0) if nrg & NRG_BAT12 else U8_NA
        b[11] = _u8(f["bat34_v"] * 2.0) if nrg & NRG_BAT34 else U8_NA
        b[12] = nrg
        _put_u16(b, 13, _u16(f["rpm"]) if prp & PRP_RPM else U16_NA)
        b[15] = _u8(f["fuel1_pct"]) if prp & PRP_FUEL1 else U8_NA
        b[16] = _u8(f["fuel2_pct"]) if prp & PRP_FUEL2 else U8_NA
        b[17] = prp
        b[18] = _u8(f["gen_motor_c"]) if thm & THM_GEN_MOTOR else U8_NA
        b[19] = _u8(f["gen_ctrl_c"]) if thm & THM_GEN_CTRL else U8_NA
        b[20] = _u8(f["cht_c"]) if thm & THM_CHT else U8_NA
        b[21] = _u8(f["batt_c"]) if thm & THM_BATTERY else U8_NA
        b[22] = thm
    else:
        _put_u16(b, 3, U16_NA)
        _put_u16(b, 5, U16_NA)
        _put_u16(b, 8, U16_NA)
        b[10] = U8_NA
        b[11] = U8_NA
        _put_u16(b, 13, U16_NA)
        b[15] = U8_NA
        b[16] = U8_NA
        b[18] = U8_NA
        b[19] = U8_NA
        b[20] = U8_NA
        b[21] = U8_NA
    _put_u16(b, 23, f["age_ms"])
    _put_u32(b, 25, tick_ms)
    return b


TUNNEL_PAYLOADS = ((TUNNEL_HYBRID_TYPE, TUNNEL_HYBRID_LEN, encode_hybrid_tunnel),
                   (TUNNEL_OPERATOR_TYPE, TUNNEL_OPERATOR_LEN, encode_operator_tunnel))


class Pack:
    """One propulsion pack, as B100's battery manager reads it off CAN."""

    def __init__(self, soc_pct, capacity_ah=PACK_CAPACITY_AH, serial=0):
        self.soc_pct = soc_pct
        self.capacity_ah = capacity_ah
        self.current_a = PACK_IDLE_A
        self.polar_v = PACK_IDLE_A * PACK_R1_OHM    # polarisation branch
        self.temp_c = AMBIENT_C
        # the BMS itself: its identity (0x010) and its FETs (0x021 bytes 2-3)
        self.serial = serial
        self.transistor = TRANSISTOR_OFF
        # B100's battery::battery record of those frames, which is all that
        # PWRSTAT and BATSER are computed from
        self.can_status_seen = False
        self.last_seen_ms = 0
        self.transistor_status_seen = False
        self.transistor_status_last_seen_ms = 0
        self.transistor_status = 0
        self.known_serial = 0           # serialNo; 0 until discovery answers
        # the BMS has gone quiet (battery unplugged, or bench power with no
        # battery): it sends no status and does not answer discovery
        self.lost = False
        self.tlm_received = False       # tlmMsgRecived, for the current window
        self.record_zeroed = False      # Battery[i] = {} after a silent window
        self.held_fields = None         # what B100 still sends until then

    def record_status(self, now_ms, frame_0x021=True, transistor=None):
        """BatteryManager::newStatus() for this pack's 100 ms broadcast. The
        0x020/0x022 frames refresh lastSeen only; 0x021 also carries the
        transistor status."""
        self.can_status_seen = True
        self.last_seen_ms = now_ms
        self.tlm_received = True
        self.record_zeroed = False
        if frame_0x021:
            self.transistor_status = self.transistor if transistor is None else transistor
            self.transistor_status_last_seen_ms = now_ms
            self.transistor_status_seen = True

    def zero_record(self):
        """batteryhandler(): Battery[i] = {} once a tlmTime window passes with
        no status from this pack. Everything B100 reports about it reads 0."""
        self.can_status_seen = False
        self.last_seen_ms = 0
        self.transistor_status_seen = False
        self.transistor_status_last_seen_ms = 0
        self.transistor_status = 0
        self.known_serial = 0
        self.record_zeroed = True

    def power_state(self, now_ms):
        """GA_mavlink.cpp battery_power_state(): this pack's PWRSTAT digit."""
        can_recent = is_recent(self.can_status_seen, now_ms, self.last_seen_ms,
                               POWER_STATUS_TIMEOUT_MS)
        return battery_power_state(can_recent, self.transistor_status_seen, now_ms,
                                   self.transistor_status_last_seen_ms,
                                   self.transistor_status)

    def rest_v(self):
        """Open-circuit voltage at the present state of charge."""
        soc = max(0.0, min(100.0, self.soc_pct))
        for (s0, v0), (s1, v1) in zip(PACK_CELL_OCV, PACK_CELL_OCV[1:]):
            if soc <= s1:
                cell = v0 + (v1 - v0) * (soc - s0) / (s1 - s0)
                break
        return PACK_FULL_V * cell / PACK_CELL_OCV[-1][1]

    def voltage(self):
        return max(0.0, self.rest_v() - self.current_a * PACK_R0_OHM - self.polar_v)

    def step(self, dt, load_a, flying):
        self.current_a = max(0.0, lag(self.current_a, load_a, dt, PACK_SPOOL_TAU_S)
                             + (random.uniform(-0.15, 0.15) if flying else 0.0))
        self.polar_v = lag(self.polar_v, self.current_a * PACK_R1_OHM, dt,
                           PACK_R1_TAU_S)
        used_pct = 100.0 * self.current_a * dt / 3600.0 / self.capacity_ah
        self.soc_pct = max(0.0, self.soc_pct - used_pct)
        self.temp_c = lag(self.temp_c, BATT_RUN_C if flying else AMBIENT_C,
                          dt, PACK_TEMP_TAU_S)


def battery_status_fields(index, pack):
    """getBatteryStatus(index), field for field.

    The board fills voltages[1..9] and voltages_ext with 0 rather than the
    UINT16_MAX the MAVLink spec asks for, never sets time_remaining or a
    consumption estimate, and always reports charge_state OK. temperature is
    the BMS cellTemp passed straight through; it is sent here in cdegC, which
    is what the field means, but the BMS's own unit is unconfirmed.

    A lost pack keeps its last values until B100 zeroes its record, and is
    then sent as 0 V, 0 A, 0 %, 0 degC -- still OK, and still every 500 ms.
    """
    if pack.lost and not pack.record_zeroed and pack.held_fields is not None:
        return pack.held_fields
    if pack.record_zeroed:
        fields = _battery_status_fields(index, pack)
        fields.update(temperature=0, voltages=[0] * 10, current_battery=0,
                      battery_remaining=0)
        return fields
    pack.held_fields = _battery_status_fields(index, pack)
    return pack.held_fields


def _battery_status_fields(index, pack):
    return dict(
        id=index + 1,
        battery_function=mav1.MAV_BATTERY_FUNCTION_PROPULSION,
        type=mav1.MAV_BATTERY_TYPE_LION,
        temperature=int(round(pack.temp_c * 100.0)),
        voltages=[int(round(pack.voltage() * 1000.0))] + [0] * 9,
        current_battery=PACK_CURRENT_SIGN * int(round(pack.current_a * 100.0)),
        current_consumed=-1,
        energy_consumed=-1,
        battery_remaining=int(round(pack.soc_pct)),
        time_remaining=0,
        charge_state=mav1.MAV_BATTERY_CHARGE_STATE_OK,
        voltages_ext=[0, 0, 0, 0],
        mode=mav1.MAV_BATTERY_MODE_UNKNOWN,
        fault_bitmask=0,
    )


class B100:
    """State of the simulated payload/power module."""

    def __init__(self, faults=False, fault_after=45.0, fault_duration=60.0,
                 hybrid=True, reserve_s=RESERVE_FULL_S, claw_fitted=True,
                 claw_load_kg=CLAW_LOAD_KG, claw_travel_s=CLAW_TRAVEL_S,
                 claw_announce_s=CLAW_ANNOUNCE_S,
                 payload_timeout_s=PAYLOAD_TIMEOUT_S, claw_status_bits=False,
                 pack_soc=PACK_SOC_DEFAULT, pack_capacity_ah=PACK_CAPACITY_AH,
                 pack_serial=PACK_SERIAL_DEFAULT):
        self.t = 0.0
        self.faults = faults
        self.fault_after = fault_after
        self.fault_duration = fault_duration
        self.hybrid = hybrid

        # latched command state; -1 is "unknown", as the board reports before
        # it has seen a command for that function
        self.main = -1
        self.nav = -1
        self.payload = -1
        self.gimbal = -1
        self.reset = -1
        self.verbose = False

        # COMMAND_LONG / Griff command debug block
        self.cmd_long_count = 0
        self.last_cmd_long = 0
        self.last_cmd_target = -1       # -1 before any command is received
        self.griff_cmd_count = 0
        self.last_griff_cmd = 0         # 0 until the first, as GFSTATUS CCCC
        self.last_griff_p1 = 0.0
        self.last_griff_tgt = 0
        self.last_griff_sys = 0
        self.last_griff_comp = 0
        self.last_griff_seq = 0
        self.last_griff_time = None

        # main power. On Griff30 BatteryManager::StateMachine() takes a 6200
        # request only when idle, precharges through the B103 for 10 s and then
        # switches the packs' transistors. On the hybrid it never runs: Freja
        # owns the bus and B100 only forwards the request (hybridhandler).
        self.main_on = False            # hybrid: None while Freja switches
        self.main_settle_at = None
        self._pending_main = False
        self.power_request = None       # smState.powerOn / powerOff
        self.power_phase = "idle"       # idle | precharge | verify
        self.power_phase_end = None
        self.precharge_from = None      # B103 precharge path live from here
        self.discovery_next = 0.0       # GetIdAll(), at boot and every 5 s
        self.tlm_window_next = BMS_TLM_WINDOW_S
        # the DC link and the controllers on it: per controller, the (seen,
        # last_seen_ms, voltage_cv) of its last voltage frame, and the time of
        # any frame at all for check_online()
        self.link_v = 0.0
        self.mc_voltage = [(False, 0, 0)] * MC_COUNT
        self.mc_last_ms = [None] * MC_COUNT

        # engine / hybrid plant
        self.rpm = 0.0
        self.eng_c = AMBIENT_C
        self.gen_c = AMBIENT_C
        self.reserve_s = reserve_s
        self.flt_time_s = FLT_TIME_NOMINAL_S
        self.hyb = HYB_NOT_READY
        self.reason = RSN_NONE
        self.powered_at = None
        self.normal_entered = False
        self.phase = "off"          # last phase _step_hybrid resolved
        self.gen_lost = False       # ... and its debounced generator verdict

        # Freja operator telemetry, carried by TUNNEL 0x8002
        self.bus_v = 0.0
        self.gen_w = 0.0
        self.soc_pct = 100.0 * reserve_s / RESERVE_FULL_S
        self.fuel1_pct = 100.0
        self.fuel2_pct = 100.0
        self.batt_c = AMBIENT_C

        # the propulsion packs B100 reads on battery CAN and republishes as
        # BATTERY_STATUS ids 1 and 2; on both airframes, hybrid or not
        self.packs = [Pack(soc, pack_capacity_ah, serial)
                      for soc, serial in zip(pack_soc, pack_serial)]

        # the Freja CAN cycle as Receiver tracks it: only an accepted cycle
        # refreshes the sample, and only a fresh sample makes the bridge valid
        self.freja_seq = 0
        self.freja_accepted = None  # sim time of the last accepted cycle
        self.freja_rejected = 0
        self.freja_next = 0.0

        # live fault injection: name -> None (until cleared) or expiry time
        self.inj = {}
        self.forced = {}            # field -> pinned published value
        self.degrade = None         # None | "continue" | "land-soon"
        self.gen_off_since = None   # start of the current generator dropout
        self.gen_latched = False    # GENERATOR_LOST latches in flight
        self.fault_fired = False    # legacy --faults one-shot
        self.reserve_hold = False   # stop the generator charging the reserve back
        self.hb_armed = False       # armed bit from the Cube heartbeat
        self.armed_forced = None    # console override for the armed bit
        self.can_lec = 0
        # plant inputs for the pack load, read from SITL (not B100 data)
        self.plant_throttle = None      # VFR_HUD.throttle, 0..1
        self.plant_throttle_t = None    # sim time it arrived
        self.plant_hover = None         # MOT_THST_HOVER
        self.load_override = None       # console 'load <A>', per pack
        self.load_spike = None          # console 'load <A> <s>': (A, until)
        self.load_wander = 1.0
        self.load_source = "disarmed"

        # UART7 / parser / CAN counters
        self.rx_bytes = 0
        self.last_rx = None
        self.mav_pkts = 0
        self.last_msgid = 0
        self.last_pkt = None
        self.hb_pkts = 0
        self.cube_hbs = 0
        self.last_cube_hb = None
        self.last_hb_id = -1
        self.cube_autopilot = -1
        self.uart7_restarts = 0
        self.uart7_test_count = 0
        self.uart7_test_remaining = 0
        self.uart7_test_interval_ms = UART7_TEST_DEFAULT_INTERVAL_MS
        self.uart7_test_next = None
        self.can_bus_off = 0
        self.can_restart_attempts = 0
        self.can_restart_ok = 0
        self.can_last_event = -1

        # Griff Claw, the physical side (claw MCU)
        self.claw_fitted = claw_fitted
        self.claw_powered_at = 0.0 if claw_fitted else None
        self.claw_open = False          # actuator position, status bit 8
        self.claw_move_to = None        # travel in progress, toward this...
        self.claw_move_end = None       # ...until this time
        self.claw_armed = True          # the claw's own arm switch
        self.claw_attached = True       # a payload is in the jaws
        self.claw_load_kg = claw_load_kg
        self.claw_kg = claw_load_kg     # what the load cell reads
        self.claw_travel_s = claw_travel_s
        self.claw_announce_s = claw_announce_s
        self.claw_status_bits = claw_status_bits
        self.claw_can_next = 0.0

        # Griff Claw, as B100 sees it. command[0] is 0 at boot, so B100 sends
        # "close" every 100 ms from the moment it knows a claw is there, even
        # though GFPLD still reads -1 (unknown).
        self.claw_cmd = 0               # payload.command[0]: 6220 or PD11
        self.pd11 = 0                   # Claw_Command_Input level
        self.payload_type = PAYLOAD_NONE
        self.payload_can_at = None      # last payload CAN frame of any kind
        self.payload_timeout_s = payload_timeout_s
        self.claw_valid = False         # payload.claw.valid
        self.claw_updated = None        # payload.claw.updated_ms
        self.claw_word = 0              # payload.status[0]
        self.claw_kgx10 = 0             # payload.status[1]

        # nav lights: B100's idea of board 1's output byte, and what board 1
        # actually drives. They part company when a frame is lost.
        self.b103_board1_online = True
        self.b103_out_cmd = 0           # g_b103_service.board_output(0)
        self.b103_out_actual = 0        # the outputs board 1 really drives
        self.nav_frames_lost = 0

    # -------------------------------------------------------------- injection

    @property
    def armed(self):
        """In flight, as far as the latching rules are concerned."""
        if self.armed_forced is not None:
            return self.armed_forced
        return self.hb_armed

    def set_inj(self, name, duration=None):
        self.inj[name] = None if duration is None else self.t + duration

    def clear_inj(self, name=None):
        if name is None:
            self.inj.clear()
        else:
            self.inj.pop(name, None)

    def injected(self, name):
        if name not in self.inj:
            return False
        expiry = self.inj[name]
        return expiry is None or self.t < expiry

    def _expire_injections(self):
        for name in [n for n, e in self.inj.items() if e is not None and self.t >= e]:
            del self.inj[name]

    # ----------------------------------------------------------- rx / commands

    def note_packet(self, msg):
        """Count a MAVLink packet the way the UART7 parser would."""
        self.rx_bytes = (self.rx_bytes + len(msg.get_msgbuf())) & 0x7FFFFFFF
        self.last_rx = self.t
        self.mav_pkts += 1
        self.last_msgid = msg.get_msgId()
        self.last_pkt = self.t
        if msg.get_type() == "HEARTBEAT":
            self.hb_pkts += 1
            self.last_hb_id = msg.get_srcSystem() * 1000 + msg.get_srcComponent()
            if msg.get_srcSystem() == B100_SYSID and msg.get_srcComponent() == CUBE_COMPID:
                self.cube_hbs += 1
                self.last_cube_hb = self.t
                self.cube_autopilot = msg.autopilot
                # the armed bit decides whether GENERATOR_LOST latches, so take
                # it from SITL rather than guessing
                self.hb_armed = bool(msg.base_mode & mav1.MAV_MODE_FLAG_SAFETY_ARMED)

    def handle_command_long(self, msg, compid):
        """Mirror GA_mavlink.cpp handle_command_long.

        Returns the MAV_RESULT to ack, or None to stay silent.
        """
        cmd = msg.command
        griff = GRIFF_CMD_MIN <= cmd <= GRIFF_CMD_MAX
        target_match = (msg.target_system == B100_SYSID
                        and msg.target_component == compid)

        # update_command_long_rx_debug runs for every COMMAND_LONG parsed
        self.cmd_long_count += 1
        self.last_cmd_long = cmd
        self.last_cmd_target = 1 if target_match else 0

        if not target_match:
            if griff:
                self._note_griff(msg, target_match=0.0)
            return None

        if cmd == CMD_MAIN_POWER:
            result = self._cmd_main_power(msg)
        elif cmd == CMD_NAV_LIGHTS:
            result = self._cmd_set_state(msg, "nav")
            if result == mav1.MAV_RESULT_ACCEPTED:
                self._write_nav_outputs()
        elif cmd == CMD_PAYLOAD:
            # ACCEPTED means B100 latched it, nothing more: the claw may be
            # absent, disarmed or mid-travel and never move
            result = self._cmd_set_state(msg, "payload")
            if result == mav1.MAV_RESULT_ACCEPTED:
                self.claw_cmd = self.payload
        elif cmd in GIMBAL_CMDS:
            self.gimbal = cmd
            result = mav1.MAV_RESULT_ACCEPTED
        elif cmd == CMD_CAN_RESET:
            # firmware acks 6240 before performing the reset
            self.reset = cmd
            result = mav1.MAV_RESULT_ACCEPTED
            self._note_griff(msg, 1.0)
            self.can_restart_attempts += 1
            self.can_restart_ok += 1
            self.can_last_event = 1
            return result
        elif cmd == CMD_VERBOSE_NVAL:
            result = self._cmd_verbose(msg)
        elif cmd == CMD_UART7_RESTART_TEST:
            result = self._cmd_uart7_test(msg)
        else:
            # in the Griff range but not implemented (e.g. 6241 Ethernet reset)
            result = mav1.MAV_RESULT_UNSUPPORTED

        if griff:
            self._note_griff(msg, 1.0)
            return result
        # Non-Griff command aimed at us: firmware computes a result but never
        # sends an ACK.
        return None

    def _note_griff(self, msg, target_match):
        """update_griff_command_debug(). The result is no longer recorded
        (GFCMDRES is gone); it leaves only in the COMMAND_ACK."""
        self.griff_cmd_count += 1
        self.last_griff_cmd = msg.command
        self.last_griff_p1 = msg.param1
        self.last_griff_tgt = int(target_match)
        self.last_griff_sys = msg.get_srcSystem()
        self.last_griff_comp = msg.get_srcComponent()
        self.last_griff_seq = msg.get_seq()
        self.last_griff_time = self.t

    def _cmd_main_power(self, msg):
        if msg.param1 in (0, 1):
            self.command_main_power(msg.param1 == 1)
            return mav1.MAV_RESULT_ACCEPTED
        if msg.param1 == 3 and msg.param2 == 0:      # "Power On Freja"
            return mav1.MAV_RESULT_ACCEPTED
        if msg.param1 == 4 and msg.param2 == 0:      # "Precharge Controllers"
            return mav1.MAV_RESULT_ACCEPTED
        return mav1.MAV_RESULT_DENIED

    def _cmd_set_state(self, msg, which):
        """6210 / 6220: explicit set-state on param1, deny anything else."""
        if msg.param1 == 1:
            setattr(self, which, 1)
            return mav1.MAV_RESULT_ACCEPTED
        if msg.param1 == 0:
            setattr(self, which, 0)
            return mav1.MAV_RESULT_ACCEPTED
        return mav1.MAV_RESULT_DENIED

    def _cmd_verbose(self, msg):
        if msg.param1 == 1:
            self.verbose = True
            return mav1.MAV_RESULT_ACCEPTED
        if msg.param1 == 0:
            self.verbose = False
            return mav1.MAV_RESULT_ACCEPTED
        return mav1.MAV_RESULT_DENIED

    def _cmd_uart7_test(self, msg):
        if msg.param1 < 0 or msg.param1 > UART7_TEST_MAX_COUNT:
            return mav1.MAV_RESULT_DENIED
        count = int(msg.param1)
        if count == 0:
            self.uart7_test_remaining = 0
            self.uart7_test_next = None
            return mav1.MAV_RESULT_ACCEPTED
        interval_ms = UART7_TEST_DEFAULT_INTERVAL_MS
        if msg.param2 > 0:
            interval_ms = int(msg.param2 * 1000.0)
        if not (UART7_TEST_MIN_INTERVAL_MS <= interval_ms <= UART7_TEST_MAX_INTERVAL_MS):
            return mav1.MAV_RESULT_DENIED
        self.uart7_test_remaining = count
        self.uart7_test_interval_ms = interval_ms
        self.uart7_test_next = self.t
        return mav1.MAV_RESULT_ACCEPTED

    # ------------------------------------------------------------ main power

    def ms(self):
        """HAL_GetTick(): sim time in whole ms, as the board compares it."""
        return int(round(self.t * 1000.0))

    def command_main_power(self, on):
        """6200 param1=1/0 as handle_command_powerOnOff applies it: latch
        GFMAIN and hand the request to whatever owns the bus. The board
        refuses a power-off while armed (state 99, and hybridhandler checks
        the armed bit too); the sim does not model that refusal."""
        self.main = 1 if on else 0
        if self.hybrid:
            # forwarded to Freja every 500 ms; the bus follows once it switches
            self.main_on = None
            self.main_settle_at = self.t + 1.5
            self._pending_main = on
        else:
            # batteryControl() only sets a flag, which the state machine takes
            # when idle: the latest request wins, and a power-off sent during
            # the precharge waits until the packs have switched on and settled
            self.power_request = on

    def boot_powered(self):
        """--power-on: as if main power had been switched on before boot."""
        self.main = 1
        if self.hybrid:
            self._main_switched(True)
        else:
            self._switch_packs(True)
            self.link_v = sum(p.voltage() for p in self.packs) / len(self.packs)

    def _main_switched(self, on):
        self.main_on = on
        if on:
            self.powered_at = self.t
        else:
            self.powered_at = None
            self.normal_entered = False

    def _switch_packs(self, on):
        """powerOnMessage()/powerOffMessage() to both packs. Each BMS acts on
        it, and its next 100 ms 0x021 frame says so."""
        for pack in self.packs:
            pack.transistor = TRANSISTOR_ON if on else TRANSISTOR_OFF
        self._main_switched(on)

    def controllers_online(self):
        """How many FALCONs check_online() passes: any frame within 1 s."""
        now_ms = self.ms()
        return sum(1 for last_ms in self.mc_last_ms
                   if last_ms is not None and now_ms - last_ms < MC_ONLINE_TIMEOUT_MS)

    def _step_battery_manager(self):
        """BatteryManager::StateMachine(), reduced to what PWRSTAT can see."""
        if self.power_phase == "idle":
            if self.power_request is None:
                return
            on, self.power_request = self.power_request, None
            if on:
                # states 1-5, then 10: the B103 starts charging the link
                self.power_phase = "precharge"
                self.precharge_from = self.t + PRECHARGE_START_S
                self.power_phase_end = self.precharge_from + PRECHARGE_WAIT_S
            else:
                self._switch_packs(False)       # states 50-55
            return
        if self.t < self.power_phase_end:
            return
        if self.power_phase == "precharge":
            self.precharge_from = None
            # state 12: prechargeDone() wants every controller online (and the
            # B103 "on", which it always is here); otherwise state 50 powers off
            if self.controllers_online() == MC_COUNT:
                self._switch_packs(True)        # states 20-22
                self.power_phase = "verify"
                self.power_phase_end = self.t + POWER_VERIFY_S
                return
            self._switch_packs(False)
        self.power_phase = "idle"

    def _step_power_feedback(self, dt):
        """The DC link, then the frames B100 records from it: each controller's
        voltage frame and each pack's status broadcast."""
        now_ms = self.ms()
        if self.hybrid:
            self.link_v = self.bus_v            # Freja's bus is the link
        else:
            live = (any(p.transistor == TRANSISTOR_ON for p in self.packs)
                    or (self.precharge_from is not None
                        and self.t >= self.precharge_from))
            target = sum(p.voltage() for p in self.packs) / len(self.packs) if live else 0.0
            self.link_v = lag(self.link_v, target, dt, LINK_TAU_S)
        if self.link_v >= MC_BOOT_V:
            voltage_cv = int(round(self.link_v * 100.0))
            for i in range(MC_COUNT):
                if i == MC_COUNT - 1 and self.injected("mc-dropout"):
                    continue
                self.mc_voltage[i] = (True, now_ms, voltage_cv)
                self.mc_last_ms[i] = now_ms

        if self.hybrid:
            # batteryhandler() empties Battery[] on every pass once Freja is
            # installed, so B100 holds no pack status and no serial there
            return
        if self.t >= self.discovery_next:
            self.discovery_next = self.t + BMS_DISCOVERY_S
            for pack in self.packs:
                if not pack.lost:
                    pack.known_serial = pack.serial
        if self.t >= self.tlm_window_next:
            self.tlm_window_next = self.t + BMS_TLM_WINDOW_S
            for pack in self.packs:
                if not pack.tlm_received:
                    pack.zero_record()
                pack.tlm_received = False
        # StayAlive and broadcastOn every 500 ms keep both packs broadcasting
        # whether or not main power is on
        for i, pack in enumerate(self.packs):
            if pack.lost:
                continue
            pack.record_status(
                now_ms, frame_0x021=not self.injected("bat-stale"),
                transistor=(TRANSISTOR_FAULT
                            if i == 1 and self.injected("bat-fault") else None))

    def power_status(self):
        """PWRSTAT as get_power_status_telemetry_value() packs it."""
        now_ms = self.ms()
        motors = count_recent_voltage_above(self.mc_voltage, now_ms,
                                            POWER_VOLTAGE_MIN_CV,
                                            POWER_STATUS_TIMEOUT_MS)
        return pack_power_status(motors, self.packs[0].power_state(now_ms),
                                 self.packs[1].power_state(now_ms))

    def battery_serials(self):
        """BATSER as publish_battery_serial_telemetry_1hz() packs it."""
        return pack_battery_serials(self.packs[0].known_serial,
                                    self.packs[1].known_serial)

    def cube_heartbeat_timed_out(self):
        """GA_mavlink.cpp cube_heartbeat_timed_out(): none for 5 s, counting
        from boot until the first one arrives."""
        if self.injected("cube-loss"):
            return True
        if self.last_cube_hb is None:
            return self.ms() >= CUBE_HB_TIMEOUT_MS
        return self.ms() - int(round(self.last_cube_hb * 1000.0)) >= CUBE_HB_TIMEOUT_MS

    def griff_status(self):
        """GFSTATUS as get_griff_status_telemetry_value() packs it."""
        return pack_griff_status(self.cube_heartbeat_timed_out(), self.last_griff_cmd,
                                 griff_state_trit(self.main),
                                 griff_state_trit(self.nav),
                                 griff_state_trit(self.payload))

    def power_summary(self):
        """Main power as the board sees it, digit by digit."""
        now_ms = self.ms()
        if self.hybrid:
            seq = "Freja %s" % {True: "ON", False: "off", None: "switching"}[self.main_on]
        elif self.power_phase == "idle":
            seq = "idle"
        else:
            seq = "%s %.1fs left" % (self.power_phase, self.power_phase_end - self.t)
        codes = "/".join(str(p.power_state(now_ms)) for p in self.packs)
        return ("power: PWRSTAT=%03d | %s%s | link %.1fV, %d/%d controllers online"
                " | battery digits %s | BATSER=%d (%d/%d)"
                % (self.power_status(), seq,
                   ", request %s queued" % ("on" if self.power_request else "off")
                   if self.power_request is not None else "",
                   self.link_v, self.controllers_online(), MC_COUNT, codes,
                   self.battery_serials(), self.packs[0].known_serial,
                   self.packs[1].known_serial))

    # ------------------------------------------------------------------ plant

    def step(self, dt):
        self.t += dt

        if self.hybrid:
            if self.main_settle_at is not None and self.t >= self.main_settle_at:
                self.main_settle_at = None
                self._main_switched(self._pending_main)
        else:
            self._step_battery_manager()

        # command-driven UART7 restart test
        if self.uart7_test_remaining > 0 and self.uart7_test_next is not None:
            if self.t >= self.uart7_test_next:
                self.uart7_test_remaining -= 1
                self.uart7_test_count += 1
                self.uart7_restarts += 1
                self.uart7_test_next = self.t + self.uart7_test_interval_ms / 1000.0

        self._step_claw(dt)
        self._step_packs(dt)
        if self.hybrid:
            self._step_hybrid(dt)
        self._step_power_feedback(dt)

    # ---------------------------------------------------- propulsion packs

    def plant_load_a(self, dt):
        """Per-pack draw the plant wants: a console spike or override, else
        SITL's throttle against its hover throttle, else hover when armed."""
        if self.load_spike is not None and self.t >= self.load_spike[1]:
            self.load_spike = None
        if self.load_spike is not None:
            return self.load_spike[0], "load %g A spike (console)" % self.load_spike[0]
        if self.load_override is not None:
            return self.load_override, "load %g A (console)" % self.load_override
        if not self.armed:
            self.load_wander = 1.0
            if self.plant_throttle is None or not self.plant_hover:
                return PACK_IDLE_A, "disarmed; no throttle from SITL yet"
            return PACK_IDLE_A, "disarmed; SITL hover throttle %.0f%%" % (
                100.0 * self.plant_hover)
        # Ornstein-Uhlenbeck wander around 1, for wind and manoeuvring
        a = min(1.0, dt / PACK_WANDER_TAU_S)
        self.load_wander += (-(self.load_wander - 1.0) * a
                             + PACK_WANDER * math.sqrt(2.0 * a) * random.gauss(0.0, 1.0))
        fresh = (self.plant_throttle is not None
                 and self.t - self.plant_throttle_t < PACK_THROTTLE_STALE_S)
        if fresh and self.plant_hover:
            ratio = self.plant_throttle / self.plant_hover
            load = PACK_HOVER_A * ratio ** PACK_THR_EXP * self.load_wander
            return max(PACK_IDLE_A, load), "throttle %.0f%% / hover %.0f%%" % (
                100.0 * self.plant_throttle, 100.0 * self.plant_hover)
        return PACK_HOVER_A * self.load_wander, "armed, no throttle: hover"

    def _step_packs(self, dt):
        """Draw the packs down. They share the load by rest voltage, the
        fuller pack carrying more."""
        per_pack, self.load_source = self.plant_load_a(dt)
        flying = per_pack > PACK_IDLE_A
        total_a = per_pack * len(self.packs)
        rest = [p.rest_v() for p in self.packs]
        for pack, v in zip(self.packs, rest):
            pack.step(dt, total_a * v / sum(rest), flying)

    def packs_summary(self):
        return "packs (%s): " % self.load_source + "  ".join(
            "id%d %.2fV (rest %.2fV) %.1fA %.1f%%%s"
            % (i + 1, p.voltage(), p.rest_v(), p.current_a, p.soc_pct,
               (" (lost, zeroed)" if p.record_zeroed else " (lost)") if p.lost else "")
            for i, p in enumerate(self.packs))

    # ------------------------------------------------------------ nav lights

    def command_nav(self, on):
        """6210 param1=1/0 as handle_command_navLigthsOnOff applies it."""
        self.nav = 1 if on else 0
        self._write_nav_outputs()

    def _write_nav_outputs(self):
        """Update the output byte and send it once. If board 1 is not there
        to hear it, or the frame is lost, nobody finds out: there is no retry
        and no feedback, and GFNAV already says the new state."""
        if self.nav == 1:
            self.b103_out_cmd |= NAV_LIGHT_BITS
        else:
            self.b103_out_cmd &= ~NAV_LIGHT_BITS
        if self.b103_board1_online and not self.injected("nav-frame-lost"):
            self.b103_out_actual = self.b103_out_cmd
        else:
            self.nav_frames_lost += 1

    def nav_lights_on(self):
        return (self.b103_out_actual & NAV_LIGHT_BITS) == NAV_LIGHT_BITS

    def nav_summary(self):
        lamps = "ON" if self.nav_lights_on() else "off"
        cmd = {1: "ON", 0: "off"}.get(self.nav, "unknown")
        mismatch = ((self.nav == 1) != self.nav_lights_on()
                    and self.nav != -1)
        return ("nav lights: cmd %s (GFNAV=%d) | lamps %s%s | B103 board 1 %s"
                " | frames lost %d"
                % (cmd, self.nav, lamps,
                   "  <-- GCS cannot see this mismatch" if mismatch else "",
                   "online" if self.b103_board1_online else "OFFLINE",
                   self.nav_frames_lost))

    # ------------------------------------------------------------ Griff Claw

    def command_payload(self, on):
        """6220 param1=1/0 as handle_command_payload applies it."""
        self.payload = 1 if on else 0
        self.claw_cmd = self.payload

    def set_pd11(self, high):
        """The PD11 level input. Only a change commands the claw (last change
        wins against 6220), and it moves command[0] without touching GFPLD:
        handleExternalCommandInputs never writes griffCommandDebug."""
        level = 1 if high else 0
        if level != self.pd11:
            self.pd11 = level
            self.claw_cmd = level

    def fit_claw(self, is_open=False):
        """Plug a claw in. It reaches B100 after the announce delay."""
        if self.claw_fitted:
            return False
        self.claw_fitted = True
        self.claw_powered_at = self.t
        self.claw_open = is_open
        if is_open:
            self.claw_attached = False      # open jaws hold nothing
        self.claw_kg = self.claw_target_kg()
        self.claw_can_next = self.t + self.claw_announce_s
        return True

    def unplug_claw(self):
        """Pull the claw. B100 holds its last reading for 5 s, publishes -999
        until payloadTimeout expires, then forgets the claw altogether."""
        self.claw_fitted = False
        self.claw_powered_at = None
        self.claw_move_to = self.claw_move_end = None

    def forget_claw(self):
        """No claw, and B100 no longer believes in one: what a board booted
        without a claw shows, without waiting out the 200 s timeout."""
        self.unplug_claw()
        self._drop_payload()

    def _drop_payload(self):
        self.payload_type = PAYLOAD_NONE
        self.payload_can_at = None
        self.claw_valid = False         # payload.claw = {}
        self.claw_updated = None

    def claw_moving(self):
        return self.claw_move_end is not None

    def claw_target_kg(self):
        """Load the cell should settle to: only closed jaws carry a payload."""
        return self.claw_load_kg if self.claw_attached and not self.claw_open else 0.0

    def claw_link(self):
        """The claw is powered and talking on CAN."""
        return (self.claw_fitted
                and self.t - self.claw_powered_at >= self.claw_announce_s)

    def _claw_status_word(self):
        word = CLAW_POSITION_BIT if self.claw_open else 0
        if self.claw_status_bits:
            if self.claw_cmd:
                word |= CLAW_COMMAND_BIT
            if self.claw_moving():
                word |= CLAW_POWER_BIT
            if self.claw_armed:
                word |= CLAW_ARMED_BIT
            word |= CLAW_RX_OK_BIT      # B100's re-sent command validates
        return word

    def _step_claw(self, dt):
        # --- the claw MCU: finish a move, then the jaws decide the load
        if self.claw_moving() and self.t >= self.claw_move_end:
            self.claw_open = self.claw_move_to
            self.claw_move_to = self.claw_move_end = None
            if self.claw_open:
                self.claw_attached = False  # the payload falls out
        link = self.claw_link()
        # B100 re-sends command[0] every 100 ms while it knows a claw is fitted,
        # and the claw acts on one only when it is armed and not already moving.
        # So a command that arrives mid-travel or while disarmed is not lost:
        # the claw acts on the latest one as soon as it is free to.
        if (link and self.payload_type == PAYLOAD_CLAW and not self.claw_moving()
                and self.claw_armed and bool(self.claw_cmd) != self.claw_open):
            self.claw_move_to = bool(self.claw_cmd)
            self.claw_move_end = self.t + self.claw_travel_s
        self.claw_kg = max(0.0, lag(self.claw_kg, self.claw_target_kg(), dt,
                                    CLAW_RELEASE_TAU_S))

        # --- the claw's 5 Hz CAN frames: type announce, then status
        if link and self.t >= self.claw_can_next:
            self.claw_can_next = self.t + 1.0 / CLAW_CAN_HZ
            self.payload_can_at = self.t        # payloadTimeout.reset()
            self.payload_type = PAYLOAD_CLAW
            # claw-stale stops the status frame only; the announce still
            # arrives, so B100 never times the claw out and holds -999
            if not self.injected("claw-stale"):
                kg = self.claw_kg
                if kg > 0.5:
                    kg += 0.05 * math.sin(self.t / 3.0)
                self.claw_valid = True
                self.claw_updated = self.t
                self.claw_word = self._claw_status_word()
                self.claw_kgx10 = int(max(0, min(CLAW_KGX10_MAX, round(kg * 10.0))))

        # --- B100's payloadTimeout
        if (self.payload_type != PAYLOAD_NONE and self.payload_can_at is not None
                and self.t - self.payload_can_at > self.payload_timeout_s):
            self._drop_payload()

    def claw_publishing(self):
        """B100 sends CLAWLDKG/CLAWSTAT only while payload.Type is griffClaw."""
        return self.payload_type == PAYLOAD_CLAW

    def claw_stale(self):
        return (self.claw_valid
                and self.t - self.claw_updated > STALE_S)

    def claw_summary(self):
        """The claw as each side sees it: physical, B100, and the wire."""
        if self.claw_fitted:
            phys = ("%s->%s" % ("open" if self.claw_open else "closed",
                                "open" if self.claw_move_to else "closed")
                    if self.claw_moving()
                    else ("open" if self.claw_open else "closed"))
            phys += " armed" if self.claw_armed else " DISARMED"
            phys += (" payload %.1fkg" % self.claw_load_kg
                     if self.claw_attached else " empty")
            if not self.claw_link():
                phys += " (powering up)"
        else:
            phys = "not fitted"
        if not self.claw_publishing():
            wire = "no CLAW fields"
        elif self.claw_stale():
            wire = "CLAWSTAT=-999 CLAWLDKG=-999 (stale %.0fs)" % (
                self.t - self.claw_updated)
        else:
            wire = "CLAWSTAT=%d (bit8=%d) CLAWLDKG=%.1f" % (
                self.claw_word, (self.claw_word >> 8) & 1, self.claw_kgx10 / 10.0)
        return ("claw: %s | cmd=%s GFPLD=%d PD11=%d | %s"
                % (phys, "open" if self.claw_cmd else "close", self.payload,
                   self.pd11, wire))

    def _step_hybrid(self, dt):
        """Step the EMU plant, then resolve the published status."""
        self._expire_injections()

        # --faults stays as shorthand for one scheduled generator loss
        if (self.faults and not self.fault_fired and self.powered_at is not None
                and self.t - self.powered_at > self.fault_after):
            self.fault_fired = True
            self.set_inj("gen-lost", self.fault_duration)

        powered = bool(self.main_on)
        gen_lost = self._generator_lost(powered)   # latches; call once per step

        if not powered:
            phase = "off"
            self.rpm = lag(self.rpm, 0.0, dt, 1.5)
            self.eng_c = lag(self.eng_c, AMBIENT_C, dt, 90.0)
            self.gen_c = lag(self.gen_c, AMBIENT_C, dt, 70.0)
            self.flt_time_s = FLT_TIME_NOMINAL_S
            self.normal_entered = False
            self.bus_v = lag(self.bus_v, 0.0, dt, 2.0)
            self.gen_w = lag(self.gen_w, 0.0, dt, 1.0)
            self.batt_c = lag(self.batt_c, AMBIENT_C, dt, 120.0)
        elif gen_lost:
            # engine down, flying on the battery reserve; the forced-landing
            # clock is however many seconds of reserve are left
            phase = "gen_lost"
            self.rpm = lag(self.rpm, 0.0, dt, 2.5)
            self.eng_c = lag(self.eng_c, AMBIENT_C, dt, 120.0)
            self.gen_c = lag(self.gen_c, AMBIENT_C, dt, 80.0)
            self.reserve_s = max(0.0, self.reserve_s - dt)
            self.flt_time_s = self.reserve_s
            self.bus_v = lag(self.bus_v, BUS_RESERVE_V, dt, 3.0)
            self.gen_w = lag(self.gen_w, 0.0, dt, 1.0)
            self.batt_c = lag(self.batt_c, BATT_RUN_C + 6.0, dt, 60.0)
        else:
            since_on = self.t - self.powered_at
            if since_on < 2.0:
                phase, target_rpm = "ready", 0.0
            elif since_on < 9.0:
                phase = "starting"
                target_rpm = IDLE_RPM if since_on < 5.0 else CRUISE_RPM
            else:
                # NORMAL is only entered with reserve >= 120 s (HST-EMU-005);
                # once entered it stands until reserve falls below 90 s, which
                # RESERVE_LOW then covers
                if self.reserve_s >= RESERVE_NORMAL_S:
                    self.normal_entered = True
                phase = "running" if self.normal_entered else "starting"
                target_rpm = (CRUISE_RPM
                              + 140.0 * math.sin(self.t / 7.0)
                              + 60.0 * math.sin(self.t / 2.3))
            self.rpm = max(0.0, lag(self.rpm, target_rpm, dt, 1.2)
                           + random.uniform(-12.0, 12.0))
            load = self.rpm / CRUISE_RPM
            self.eng_c = lag(self.eng_c, AMBIENT_C + (ENG_RUN_C - AMBIENT_C) * load, dt, 25.0)
            self.gen_c = lag(self.gen_c, AMBIENT_C + (GEN_RUN_C - AMBIENT_C) * load, dt, 35.0)
            if self.rpm > IDLE_RPM and not self.reserve_hold:
                self.reserve_s = min(RESERVE_FULL_S, self.reserve_s + 5.0 * dt)
            self.flt_time_s = FLT_TIME_NOMINAL_S
            self.bus_v = lag(self.bus_v, BUS_NOMINAL_V, dt, 3.0)
            self.gen_w = lag(self.gen_w, GEN_FULL_W * min(1.0, load), dt, 2.0)
            self.batt_c = lag(self.batt_c, BATT_RUN_C, dt, 90.0)
            if self.rpm > IDLE_RPM:
                burn = FUEL_BURN_PCT_S * dt * (self.rpm / CRUISE_RPM)
                self.fuel1_pct = max(0.0, self.fuel1_pct - burn)
                self.fuel2_pct = max(0.0, self.fuel2_pct - burn)

        self.soc_pct = max(0.0, min(100.0, 100.0 * self.reserve_s / RESERVE_FULL_S))
        self.phase, self.gen_lost = phase, gen_lost
        self.hyb, self.reason = self._resolve_status(phase, gen_lost)
        self._step_freja()

    # ------------------------------------------------------- Freja bridge

    def _step_freja(self):
        """Accept or reject the Freja CAN cycle, the way Receiver does.

        Freja publishes at 10 Hz. A rejected cycle never refreshes the accepted
        sample, so an integrity or source-id fault ages out to bridge state 2
        exactly as a silent bus does -- it does not get its own state.
        """
        if self.injected("emu-missing"):
            # "no accepted cycle ever": state 1, which is not just an old one
            self.freja_accepted = None
            return
        if self.t < self.freja_next:
            return
        self.freja_next = self.t + 1.0 / FREJA_CAN_HZ
        if self.injected("emu-stale") or self.injected("gx-fault"):
            return                              # nothing arrives to accept
        if self.injected("can-integrity") or self.injected("src-invalid"):
            self.freja_rejected += 1            # arrives, fails the validator
            return
        self.freja_seq = (self.freja_seq + 1) & 0xFF
        self.freja_accepted = self.t

    def bridge(self):
        """(bridge state, received_age_ms) as byte 1 and the age field hold."""
        if self.freja_accepted is None:
            return BRIDGE_NEVER, AGE_NEVER
        age = self.t - self.freja_accepted
        age_ms = min(AGE_MAX, max(0, int(age * 1000.0)))
        return (BRIDGE_FRESH if age <= FREJA_CAN_TIMEOUT_S else BRIDGE_STALE), age_ms

    def freja(self):
        """What B100 would put in the two TUNNEL payloads this tick."""
        bridge, age_ms = self.bridge()
        powered = bool(self.main_on)
        engine_running = self.rpm > 500.0
        gen_online = powered and not self.gen_lost and self.rpm > IDLE_RPM
        charging = gen_online and not self.reserve_hold and self.reserve_s < RESERVE_FULL_S
        fuel_low = min(self.fuel1_pct, self.fuel2_pct) < FUEL_LOW_PCT
        unavail = self.injected("op-unavail")
        estimated = self.injected("soc-estimated")

        input_flags = IN_RESERVE
        if powered:
            input_flags |= IN_BUS | IN_ENGINE | IN_FUEL
        if gen_online:
            input_flags |= IN_GEN

        power_flags = (PWR_VBUS if powered else 0) | (PWR_GEN if gen_online else 0)
        energy_flags = NRG_SOC | NRG_BAT12 | NRG_BAT34
        if estimated:
            energy_flags |= NRG_SOC_ESTIMATED
        propulsion_flags = PRP_FUEL1 | PRP_FUEL2 | (PRP_RPM if powered else 0)
        thermal_flags = THM_GEN_MOTOR | THM_GEN_CTRL | THM_CHT | THM_BATTERY
        if unavail:
            # the spec case that matters: a field whose validity bit is clear
            # must read as unavailable, never as a measurement of zero
            energy_flags &= ~NRG_BAT34
            propulsion_flags &= ~PRP_FUEL2
            thermal_flags &= ~THM_GEN_CTRL

        pack_v = (BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * self.soc_pct / 100.0
                  - (BAT_SAG_V if self.gen_lost else 0.0))

        satisfied = 0
        if self.reserve_s >= RESERVE_NORMAL_S:
            satisfied |= CRIT_RESERVE
        if gen_online:
            satisfied |= CRIT_GEN
        if engine_running:
            satisfied |= CRIT_ENGINE

        return {
            "bridge": bridge,
            "age_ms": age_ms,
            "sequence": self.freja_seq,
            # Freja's own verdict. Only emu-invalid survives a fresh bridge:
            # every other INVALID reason here is a bridge fault, and those
            # publish reason 0 under bridge state 1 or 2 instead.
            "status": int(self.forced.get("HYBSTAT", self.hyb)),
            "reason": int(self.forced.get("HYBREASON", self.reason)),
            "input_flags": input_flags,
            "status_flags": ((ST_ENGINE_RUN if engine_running else 0)
                             | (ST_GEN_ONLINE if gen_online else 0)
                             | (ST_CHARGING if charging else 0)
                             | (ST_FUEL_LOW if fuel_low else 0)),
            "reserve_s": self.reserve_s,
            "model_revision": FREJA_MODEL_REVISION,
            "reserve_flags": ((RSV_ESTIMATED if estimated else 0)
                              | (RSV_LOW if self.reserve_s < RESERVE_LOW_S else 0)
                              | (RSV_CRITICAL
                                 if self.reserve_s < RESERVE_CRITICAL_S else 0)),
            "implemented_flags": CRIT_IMPLEMENTED,
            "configured_flags": CRIT_CONFIGURED,
            "satisfied_flags": satisfied,
            "latch_flags": ((LATCH_GEN_LOST if self.gen_latched else 0)
                            | (LATCH_RESERVE_LOW
                               if self.reserve_s < RESERVE_LOW_S else 0)),
            "power_flags": power_flags,
            "energy_flags": energy_flags,
            "propulsion_flags": propulsion_flags,
            "thermal_flags": thermal_flags,
            "bus_v": self.bus_v,
            "gen_w": self.gen_w,
            "soc_pct": self.soc_pct,
            "bat12_v": pack_v,
            "bat34_v": pack_v - 0.4,    # the two pairs never read identically
            "rpm": self.rpm,
            "fuel1_pct": self.fuel1_pct,
            "fuel2_pct": self.fuel2_pct,
            "gen_motor_c": self.gen_c,
            "gen_ctrl_c": max(AMBIENT_C, self.gen_c - 6.0),
            "cht_c": self.eng_c,
            "batt_c": self.batt_c,
        }

    def _generator_lost(self, powered):
        """Debounced, in-flight-latched generator loss.

        A dropout shorter than GEN_LOSS_DEBOUNCE_S must not move the status
        (HST-EMU-008), and once the loss is confirmed in flight it stays
        latched even if the generator comes back (HST-EMU-009).
        """
        if self.injected("gen-lost"):
            if self.gen_off_since is None:
                self.gen_off_since = self.t
        else:
            self.gen_off_since = None

        confirmed = (self.gen_off_since is not None
                     and self.t - self.gen_off_since >= GEN_LOSS_DEBOUNCE_S)
        if confirmed and self.armed:
            self.gen_latched = True
        if self.gen_latched and not confirmed and not self.armed:
            self.gen_latched = False        # "latched until landing"
        return powered and (confirmed or self.gen_latched)

    def _resolve_status(self, phase, gen_lost):
        """Pick the published status by GRIFF-HYB-SM-001 s2 priority.

        Highest priority first, so that concurrent conditions resolve the way
        HST-EMU-024 and HST-EMU-025 require rather than by order of arrival.
        """
        if self.injected("boot"):
            # EMU boot: outside the priority table, it simply precedes it
            return HYB_UNKNOWN, RSN_NONE

        for name, reason in (("emu-invalid", RSN_EMU_INVALID),
                             ("emu-stale", RSN_EMU_STALE),
                             ("emu-missing", RSN_EMU_MISSING),
                             ("can-integrity", RSN_CAN_FAIL),
                             ("gx-fault", RSN_GX_FAULT),
                             ("src-invalid", RSN_SRC_INVALID)):
            if self.injected(name):
                return HYB_INVALID, reason                  # priority 1

        running = phase in ("starting", "running")
        reserve_low = self.reserve_s < RESERVE_LOW_S
        if gen_lost and reserve_low:
            return HYB_EMERGENCY, RSN_NONE                  # priority 2
        if gen_lost:
            return HYB_GEN_LOST, RSN_NONE                   # priority 3
        if reserve_low and running:
            return HYB_RSV_LOW, RSN_NONE                    # priority 4
        if self.degrade == "land-soon":
            return HYB_LAND_SOON, RSN_NONE                  # priority 5
        if self.degrade == "continue":
            return HYB_DEGRADED, RSN_NONE                   # priority 6
        # NOTE: main power ON runs NOT_READY -> READY -> STARTING -> NORMAL
        # straight through. That is a simulator convenience, not the spec: the
        # hybrid document set defines no engine-start command at all, and
        # GRIFF-HYB-DDR-001 has READY only *permit* a start that some other
        # actor commands. Accepted deliberately so the sim has one trigger.
        if phase == "starting":
            return HYB_STARTING, RSN_NONE                   # priority 7
        if phase == "off":
            return HYB_NOT_READY, RSN_NONE                  # priority 8
        if phase == "ready":
            return HYB_READY, RSN_NONE                      # priority 9
        return HYB_NORMAL, RSN_NONE                         # priority 10

    # -------------------------------------------------------------- telemetry

    def values(self):
        rx_age = -1.0 if self.last_rx is None else self.t - self.last_rx
        pkt_age = -1.0 if self.last_pkt is None else self.t - self.last_pkt
        cmd_age = -1.0 if self.last_griff_time is None else self.t - self.last_griff_time
        parse_timeout = 1 if (self.injected("parse-timeout")
                              or (rx_age >= 0.0 and pkt_age > STALE_S)) else 0
        claw_stale = self.claw_stale()
        uart7_err = self.injected("uart7-err")

        values = {
            # --- normal set: status, power and pack identity
            "GFSTATUS": self.griff_status(),
            "PWRSTAT": self.power_status(),
            "BATSER": self.battery_serials(),

            # --- Cube link over UART7
            "HBPKTCNT": self.hb_pkts,
            "CUBEHBCN": self.cube_hbs,
            "HBID": self.last_hb_id,
            "HBAUTO": self.cube_autopilot,
            "U7RXCNT": self.rx_bytes,
            "U7RXAGE": rx_age,
            "U7BACKLG": 0,
            "U7ERR": 8 if uart7_err else 0,
            "U7RXSTA": 32 if uart7_err else (34 if 0.0 <= rx_age < 0.5 else 32),
            "U7TXSTA": 32,
            "U7HALRC": 0,
            "U7ARMCNT": 0,
            "U7RSTCNT": self.uart7_restarts,
            "U7TSTCNT": self.uart7_test_count,
            "U7TSTREM": self.uart7_test_remaining,
            "U7DRNTO": 0,

            # --- MAVLink parser
            "MVPKTCNT": self.mav_pkts,
            "MVMSGID": self.last_msgid,
            "MVSTATE": 0,
            "MVPERR": 0,
            "MVOVR": 0,
            "MVPARSETO": parse_timeout,
            "MVPKTAGE": pkt_age,

            # --- command debug
            "CMDLGCNT": self.cmd_long_count,
            "CMDLGID": self.last_cmd_long,
            "CMDLGTGT": self.last_cmd_target,
            "GFCMDCNT": self.griff_cmd_count,
            "GFCMDP1": self.last_griff_p1,
            "GFCMDTGT": self.last_griff_tgt,
            "GFCMDSYS": self.last_griff_sys,
            "GFCMDCMP": self.last_griff_comp,
            "GFCMDSEQ": self.last_griff_seq,
            "GFCMDAGE": cmd_age,
            "GFMAIN": self.main,
            "GFNAV": self.nav,
            "GFPLD": self.payload,
            "GFGIMBAL": self.gimbal,
            "GFRESET": self.reset,

            # --- IO
            # the physical pins: PD11 is the claw input, PD12 idles low
            "PDINSTAT": 10 * self.pd11 + 0,
            # only published while claw_publishing(); see the main loop
            "CLAWLDKG": STALE_SENTINEL if claw_stale else self.claw_kgx10 / 10.0,
            "CLAWSTAT": STALE_SENTINEL if claw_stale else float(self.claw_word),

            # --- CAN
            "CANBO": self.can_bus_off,
            "CANERRHI": 0,
            "CANERRLO": 0,
            "CANRA": self.can_restart_attempts,
            "CANRS": self.can_restart_ok,
            "CANEV": self.can_last_event,
            "CANLEC": self.can_lec,
            "GXVER": GX_VERSION,

            # --- hybrid draft (not B100 firmware)
            "ENGRPM": self.rpm,
            "ENGTEMP": self.eng_c,
            "GENTEMP": self.gen_c,
            "BATTRSV": self.reserve_s,
            "HYBSTAT": self.hyb,
            "HYBREASON": self.reason,
            "HYBFLTIME": self.flt_time_s,
        }

        # forced values win over the plant, so that states Draft 0.1 defines
        # without a stimulus can still be shown to a GCS
        values.update(self.forced)
        return values

    def summary(self):
        """One line of what is actually being published, pins included."""
        hyb = int(self.forced.get("HYBSTAT", self.hyb))
        reason = int(self.forced.get("HYBREASON", self.reason))
        return ("GFSTATUS=%07d PWRSTAT=%03d HYBSTAT=%d %s%s HYBREASON=%d %s%s "
                "rsv=%.0fs armed=%d%s"
                % (self.forced.get("GFSTATUS", self.griff_status()),
                   self.forced.get("PWRSTAT", self.power_status()),
                   hyb, HYB_NAMES.get(hyb, "?"),
                   " (pinned, plant says %d)" % self.hyb
                   if "HYBSTAT" in self.forced else "",
                   reason, RSN_NAMES.get(reason, "?"),
                   " (pinned)" if "HYBREASON" in self.forced else "",
                   self.reserve_s, int(self.armed),
                   "  latched" if self.gen_latched else "")
                + "\n    " + self.power_summary()
                + "\n    " + self.claw_summary()
                + "\n    " + self.nav_summary()
                + "\n    " + self.packs_summary()
                + self._bridge_summary())

    def _bridge_summary(self):
        """What the TUNNEL byte 1 and age field say, which is a separate story
        from the EMU status: a fresh bridge can still carry INVALID."""
        if not self.hybrid:
            return ""
        bridge, age_ms = self.bridge()
        return ("\n    tunnel: bridge=%d %s age=%s seq=%d rejected=%d"
                % (bridge, BRIDGE_NAMES[bridge],
                   "never" if age_ms == AGE_NEVER else "%dms" % age_ms,
                   self.freja_seq, self.freja_rejected))


# ------------------------------------------------------------------- console
# Everything below drives the sim while it runs: single stimuli, pinned values,
# and canned timelines. Commands are plain lines, so the same strings work typed
# at the terminal, piped in, or listed inside a scenario.

ALL_FIELDS = frozenset(NORMAL_1HZ + VERBOSE_1HZ + BATSER_ON_CHANGE + CLAW_5HZ
                       + CAN_10S_NORMAL + CAN_10S_VERBOSE + VERSION_60S_VERBOSE
                       + HYBRID_FIELDS)

# name -> (default duration in seconds or None for "until cleared", help)
INJECTIONS = {
    "boot":          (5.0,  "EMU boot -> HYBSTAT 0 UNKNOWN"),
    "gen-lost":      (None, "generator output lost -> 7, or 9 once reserve < 90 s"),
    "emu-invalid":   (None, "EMU declares invalid -> 10 reason 1; the bridge "
                            "itself stays fresh (state 0)"),
    "emu-stale":     (None, "no EMU status within the CAN timeout -> 10 reason 2, "
                            "bridge state 2 after 500 ms"),
    "emu-missing":   (None, "no EMU status ever received -> 10 reason 3, "
                            "bridge state 1 and age 0xFFFF"),
    "can-integrity": (None, "CAN counter/CRC check fails -> 10 reason 4; frames "
                            "are rejected, so the bridge ages out to state 2"),
    "gx-fault":      (None, "Gx cannot bridge status -> 10 reason 5, bridge state 2"),
    "src-invalid":   (None, "source id does not match the EMU -> 10 reason 7; "
                            "rejected like can-integrity, bridge state 2"),
    "op-unavail":    (None, "clear Freja validity bits for fuel 2, battery 3/4 and "
                            "the generator controller -> 0xFF/0xFFFF in 0x8002"),
    "soc-estimated": (None, "SOC is estimated, not measured -> energy flag bit 1"),
    "mav-stale":     (5.0,  "stop publishing hybrid data entirely -- both TUNNEL "
                            "payloads and the NAMED_VALUE block"),
    "cube-loss":     (None, "no Cube heartbeat on UART7 -> GFSTATUS leads with 2"),
    "parse-timeout": (None, "bytes arrive but do not parse -> MVPARSETO 1"),
    "claw-stale":    (None, "claw status frames stop (the claw still announces "
                            "itself) -> CLAWLDKG/CLAWSTAT freeze, then -999 "
                            "after 5 s"),
    "uart7-err":     (None, "UART7 error -> U7ERR 8, U7RXSTA 32"),
    "nav-frame-lost": (None, "nav light CAN frames to B103 are lost -> 6210 "
                             "ACCEPTED, GFNAV moves, the lamps do not"),
    "bat-stale":     (None, "both packs stop sending 0x021 (0x020 still arrives) "
                            "-> battery digits 2 if last ON, 9 if not, after 2 s"),
    "bat-fault":     (None, "pack 2 reports transistor bits 0x21, neither ON nor "
                            "OFF -> its PWRSTAT digit 9 (Griff30)"),
    "mc-dropout":    (None, "controller 4 stops sending voltage frames -> PWRSTAT "
                            "M 3 after 2 s; a power-on then fails at precharge"),
}

HELP = """commands (one per line, or several separated by ';')
  help                      this list
  status                    print the resolved state
  power on|off              as if Griff command 6200 param1=1/0 arrived; on
                            Griff30 the packs switch after the 10 s precharge
  power                     print PWRSTAT digit by digit and the power-up phase
  nav|payload on|off        as if 6210 / 6220 arrived (6220: claw open/close)
  nav                       print nav lights: latched command vs actual lamps
  b103 online|offline       B103 board 1, which drives the nav lights; while
                            offline a 6210 is ACCEPTED but the lamps never change
  pd11 high|low             the PD11 claw input; a change commands the claw,
                            last change wins, GFPLD does not follow it
  claw                      print the claw as the claw, B100 and the wire see it
  claw fit [open|closed]    plug a claw in (closed by default); its fields
                            appear after the announce delay
  claw unplug               pull it: -999 after 5 s, gone after the timeout
  claw none                 no claw, and B100 forgets it at once
  claw arm on|off           the claw's own arm switch; disarmed never moves
  claw attach|detach        put a payload in the jaws / take it out
  claw load <kg>            payload mass, e.g. 7.5 or 99.9
  claw travel <s>           open/close travel time
  claw timeout <s>          B100 payload timeout (200 s on the board)
  claw announce <s>         power-up delay before a fitted claw is detected
  claw bits on|off          publish the provisional status bits 9..12
  arm on|off|auto          armed bit: GENERATOR_LOST only latches in flight
                            ('auto' follows the Cube heartbeat again)
  reserve <seconds>         set BATTRSV and hold it there
  pack <1|2> <soc%>         set a propulsion pack's state of charge (BATTERY_STATUS
                            id 1 or 2); voltage follows it
  pack <1|2> serial <n>     swap in a pack with this serial; B100 reads it at its
                            next 5 s discovery poll and BATSER goes out on change
  pack <1|2> lost|back      the pack's BMS goes silent / reports again; B100
                            keeps sending BATTERY_STATUS, zeroed after 5-10 s
  load <A>|auto             hold each pack's draw at <A> (sag follows it, armed or
                            not); 'auto' follows SITL's throttle again
  load <A> <s>              a spike: <A> per pack for <s> seconds, then back
  load                      print the packs and where their load comes from
  hyb <0-10> [reason]       pin HYBSTAT (and HYBREASON)
  tunnel                    hex-dump the two TUNNEL payloads as they go out
  force <FIELD> <value>     pin any published field, e.g. force CLAWSTAT -999
  clear [FIELD|all]         drop pinned values and injections
  inject <name> [seconds]   feed a stimulus; omit seconds to hold it
  recover                   end a generator loss (the status may stay latched)
  latch-reset               clear a latched GENERATOR_LOST
  degrade continue|soon|off declare DEGRADED_CONTINUE / DEGRADED_LAND_SOON
  can-busoff                bump the CAN bus-off counters once
  scenario <name>           play a timeline; 'scenario list', 'scenario stop'
  quit"""


def _all_states_steps():
    """Hold each HYBSTAT in turn, then each reason code: the demo reel."""
    steps = [(0.0, "clear all"), (0.0, "say holding every HYBSTAT for 4 s")]
    for i in range(HYB_INVALID + 1):
        t = 1.0 + 4.0 * i
        steps.append((t, "force HYBSTAT %d" % i))
        steps.append((t, "say HYBSTAT=%d %s" % (i, HYB_NAMES[i])))
    base = 1.0 + 4.0 * (HYB_INVALID + 1)
    steps.append((base, "say now every HYBREASON, held against HYBSTAT=10"))
    for code in sorted(RSN_NAMES):
        t = base + 2.0 * code
        steps.append((t, "force HYBREASON %d" % code))
        steps.append((t, "say HYBREASON=%d %s" % (code, RSN_NAMES[code])))
    steps.append((base + 2.0 * (max(RSN_NAMES) + 1), "clear all"))
    return steps


SCENARIOS = {
    "nominal": (
        "cold start through to NORMAL (HST-EMU-001/003/004/005)", [
            (0.0, "clear all"), (0.0, "power off"), (0.0, "inject boot 3"),
            (0.0, "say EMU boot: expect 0 UNKNOWN, then 1 NOT_READY"),
            (3.5, "status"),
            (4.0, "power on"),
            (4.5, "say expect 2 READY, then 3 STARTING"), (6.0, "status"),
            (9.0, "status"),
            (14.0, "say expect 4 NORMAL: engine running, reserve >= 120 s"),
            (14.0, "status"),
        ]),
    "gen-loss": (
        "generator lost in flight, reserve drains (HST-EMU-007, HST-EMU-013)", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "arm on"),
            (0.0, "say waiting for NORMAL before the generator is lost"),
            (12.0, "status"),
            (12.0, "reserve 95"), (12.0, "inject gen-lost"),
            (12.0, "say generator lost; 500 ms debounce, then expect 7"),
            (13.5, "status"),
            (17.0, "say reserve now below 90 s: expect 9 EMERGENCY_POWER_ONLY"),
            (19.0, "status"),
        ]),
    "transient": (
        "sub-debounce generator dropout, status must not move (HST-EMU-008)", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "arm on"),
            (12.0, "status"),
            (12.0, "say 300 ms dropout: expect HYBSTAT to stay 4 NORMAL"),
            (12.0, "inject gen-lost 0.3"),
            (12.6, "status"), (14.0, "status"),
        ]),
    "latch": (
        "generator recovers but the status stays latched (HST-EMU-009)", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "arm on"),
            (12.0, "inject gen-lost"), (12.0, "say expect 7 GENERATOR_LOST"),
            (14.0, "status"),
            (14.0, "recover"),
            (14.0, "say generator back in flight: expect 7 to stand"),
            (16.0, "status"),
            (16.0, "say landing (disarm) releases the latch"), (16.0, "arm off"),
            (18.0, "status"),
        ]),
    "reserve-low": (
        "reserve below 90 s with the generator online (HST-EMU-012)", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "arm on"),
            (12.0, "status"),
            (12.0, "say reserve to 85 s, generator still online: expect 8"),
            (12.0, "reserve 85"), (13.0, "status"),
        ]),
    "priority": (
        "concurrent conditions resolve by priority (HST-EMU-024/025)", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "arm on"),
            (12.0, "reserve 85"), (12.0, "inject gen-lost"),
            (12.0, "say generator lost + reserve low: expect 9, not 7"),
            (14.0, "status"),
            (14.0, "inject emu-invalid"),
            (14.0, "say plus EMU invalid: expect 10, highest priority"),
            (16.0, "status"),
        ]),
    "invalid": (
        "EMU stale, then CAN integrity failure (HST-GX-004/006)", [
            (0.0, "clear all"), (0.0, "power on"),
            (12.0, "say EMU status stale: expect 10 reason 2"),
            (12.0, "inject emu-stale 5"), (13.0, "status"),
            (18.0, "say CAN integrity failure: expect 10 reason 4"),
            (18.0, "inject can-integrity 5"), (19.0, "status"),
        ]),
    "freja-bridge": (
        "TUNNEL bridge states 1 -> 0 -> 2, and rejected frames", [
            (0.0, "clear all"), (0.0, "power on"),
            (0.0, "say no CAN cycle accepted yet: expect bridge state 1, "
                  "status 10, reason 0, age 0xFFFF"),
            (0.0, "inject emu-missing 6"),
            (3.0, "tunnel"), (3.0, "status"),
            (7.0, "say cycles accepted again: expect bridge 0 and a live status"),
            (8.0, "tunnel"), (8.0, "status"),
            (12.0, "say CAN goes silent: bridge 0 holds for 500 ms, then state 2"),
            (12.0, "inject emu-stale 6"),
            (12.4, "status"), (13.5, "tunnel"), (13.5, "status"),
            (19.0, "say integrity failures are frames that arrive and are "
                   "rejected; a rejected frame never refreshes the sample, so "
                   "this also ages out to state 2"),
            (19.0, "inject can-integrity 5"), (20.5, "status"),
            (25.0, "clear all"),
        ]),
    "op-unavail": (
        "operator fields read unavailable, not zero", [
            (0.0, "clear all"), (0.0, "power on"),
            (12.0, "tunnel"),
            (12.0, "say fuel 2, battery 3/4 and the generator controller "
                   "temperature drop their validity bits: expect 0xFF, not 0"),
            (12.0, "inject op-unavail 10"),
            (14.0, "tunnel"),
            (23.0, "say SOC now flagged estimated rather than measured"),
            (23.0, "inject soc-estimated 6"), (24.0, "tunnel"),
            (30.0, "clear all"),
        ]),
    "stale-link": (
        "hybrid publication stops (HST-AP-015, HST-CU-012)", [
            (0.0, "clear all"), (0.0, "power on"),
            (12.0, "status"),
            (12.0, "say hybrid publication stops for 6 s: the CU's own "
                   "missing-message timeout must show stale/lost, not the "
                   "last NORMAL -- bridge state cannot help here, because "
                   "nothing is arriving to carry it"),
            (12.0, "inject mav-stale 6"),
            (19.0, "say publication resumed"), (19.0, "status"),
        ]),
    "sag": (
        "pack sag vs a low pack, for the GCS battery-voltage limits (52/49 V); "
        "hover in SITL first, or 'load 101' to fake hover on the ground", [
            (0.0, "say both packs to 58 %: rest ~53.7 V, ~51.6 V in the hover "
                  "-- below 52 V on sag alone"),
            (0.0, "pack 1 58"), (0.0, "pack 2 58"), (3.0, "load"),
            (20.0, "say climb burst: 250 A per pack for 3 s, ~49.2 V raw"),
            (20.0, "load 250 3"), (22.0, "load"), (26.0, "load"),
            (35.0, "say pack 1 genuinely low, 30 %: rest ~51.3 V, ~49.2 V "
                   "in the hover -- caution even with the sag taken out"),
            (35.0, "pack 1 30"), (38.0, "load"),
            (55.0, "say pack 1 nearly empty, 8 %: rest ~48 V, ~46 V in the "
                   "hover -- red"),
            (55.0, "pack 1 8"), (58.0, "load"),
            (75.0, "say pack 1 back to 58 %"), (75.0, "pack 1 58"), (78.0, "load"),
        ]),
    "all-states": ("hold every HYBSTAT and HYBREASON in turn", _all_states_steps()),
    "b100-faults": (
        "B100 link, claw, CAN and power faults; no hybrid involvement", [
            (0.0, "clear all"), (0.0, "power on"), (0.0, "payload on"),
            (2.0, "say Cube heartbeat lost: expect GFSTATUS to lead with 2"),
            (2.0, "inject cube-loss 6"),
            (9.0, "say parser starved: expect MVPARSETO 1 (verbose set)"),
            (9.0, "inject parse-timeout 6"),
            (16.0, "say claw stale: CLAWLDKG/CLAWSTAT freeze, then -999 "
                   "from 5 s on"),
            (16.0, "inject claw-stale 7"),
            (23.0, "say UART7 error and CAN bus-off"),
            (23.0, "inject uart7-err 6"), (23.0, "can-busoff"),
            (30.0, "power"),
            (30.0, "say packs' 0x021 status stops: Griff30 PWRSTAT 444 -> 422 "
                   "after 2 s (the hybrid's battery digits are always 0)"),
            (30.0, "inject bat-stale 6"), (33.0, "power"),
            (37.0, "say pack 2 reports an unknown transistor combination: "
                   "expect 449 on Griff30"),
            (37.0, "inject bat-fault 5"), (38.0, "power"),
            (43.0, "say controller 4 stops reporting voltage: M drops to 3 "
                   "after 2 s, 344 on Griff30"),
            (43.0, "inject mc-dropout 5"), (46.0, "power"),
            (49.0, "clear all"),
        ]),
    "claw": (
        "Griff Claw: detection, open/close, load, PD11, disarmed, stale, unplug", [
            (0.0, "clear all"), (0.0, "claw none"), (0.0, "claw arm on"),
            (0.0, "pd11 low"), (0.0, "payload off"), (0.0, "claw timeout 15"),
            (0.0, "say no claw: no CLAWSTAT/CLAWLDKG at all, so GGC shows no "
                  "claw"),
            (0.0, "claw"),
            (4.0, "claw load 12.4"), (4.0, "claw attach"), (4.0, "claw fit closed"),
            (4.0, "say claw fitted, closed on 12.4 kg: the fields appear after "
                  "the ~2 s CAN announce -- expect CLAWSTAT 0 (closed) and "
                  "CLAWLDKG 12.4"),
            (7.0, "claw"),
            (10.0, "say open command, as 6220 p1=1: ACK ACCEPTED, GGC shows "
                   "Moving, then Open when bit 8 flips after the travel time; "
                   "the payload drops and CLAWLDKG falls to 0.0"),
            (10.0, "payload on"), (11.0, "claw"), (14.5, "claw"),
            (16.0, "say close command, 6220 p1=0: Moving, then Closed; still "
                   "0.0 kg, because the payload was released"),
            (16.0, "payload off"), (20.0, "claw"),
            (21.0, "say a 7.5 kg payload goes in: GGC shows 07.5 kg"),
            (21.0, "claw load 7.5"), (21.0, "claw attach"), (23.0, "claw"),
            (24.0, "say PD11 goes high: the claw opens with no GGC command, and "
                   "GFPLD stays 0 because B100 latches only 6220 into it"),
            (24.0, "pd11 high"), (28.5, "claw"),
            (29.0, "say PD11 low: it closes again, uncommanded"),
            (29.0, "pd11 low"), (33.5, "claw"),
            (34.0, "say claw disarmed at its own switch, then an open command: "
                   "ACK ACCEPTED but bit 8 never flips -- GGC should raise "
                   "'did not open' after 5 s"),
            (34.0, "claw arm off"), (35.0, "payload on"), (41.0, "claw"),
            (42.0, "say close latched again before re-arming, so nothing moves "
                   "when the switch goes back to armed"),
            (42.0, "payload off"), (42.0, "claw arm on"),
            (44.0, "say claw status frames stop: the fields freeze, then read "
                   "-999 from 5 s on -- GGC shows Unknown"),
            (44.0, "inject claw-stale 9"), (47.0, "claw"), (50.0, "claw"),
            (53.5, "say status frames resume"), (54.0, "claw"),
            (56.0, "say claw unplugged: the fields freeze, read -999 from 5 s "
                   "on, then stop once the payload timeout (shortened to 15 s "
                   "here, 200 s on the board) expires"),
            (56.0, "claw unplug"), (60.0, "claw"), (62.0, "claw"), (72.0, "claw"),
            (72.0, "say fields stopped: GGC shows no claw; 'claw fit' plugs it "
                   "back in"),
            (72.0, "claw timeout default"),
        ]),
    "nav": (
        "nav lights: the GCS sees only the latched command, never the lamps", [
            (0.0, "clear all"), (0.0, "b103 online"), (0.0, "nav off"),
            (0.0, "say GFNAV (verbose set) and the NAV trit of GFSTATUS are "
                  "all B100 reports; nothing confirms the lamps"),
            (0.0, "nav"),
            (3.0, "say nav on: lamps on, GFNAV 1, NAV trit of GFSTATUS 1"),
            (3.0, "nav on"), (4.0, "nav"),
            (7.0, "say nav off"), (7.0, "nav off"), (8.0, "nav"),
            (11.0, "say B103 board 1 drops off CAN, then nav on: ACK ACCEPTED, "
                   "GFNAV 1 -- and the lamps stay off, with nothing on the "
                   "link to say so"),
            (11.0, "b103 offline"), (12.0, "nav on"), (13.0, "nav"),
            (16.0, "say board 1 is back, but B100 sent its one frame already "
                   "and never repeats it: lamps still off"),
            (16.0, "b103 online"), (17.0, "nav"),
            (20.0, "say only a fresh command fixes it: nav off, nav on"),
            (20.0, "nav off"), (21.0, "nav on"), (22.0, "nav"),
        ]),
}


class Console:
    """Line-oriented control of a running sim."""

    def __init__(self, b100, log=print, enabled=True):
        self.b100 = b100
        self.log = log
        self.enabled = enabled and sys.stdin is not None and not sys.stdin.closed
        self.scenario = None        # (name, steps, next index, start time)
        self.quit = False
        self._pending = b""         # a partial line read from stdin
        # Windows select() takes sockets only, so there a thread does the
        # blocking reads and poll() takes what it has read; b"" is EOF.
        self._chunks = None
        if self.enabled and sys.platform == "win32":
            self._chunks = queue.Queue()
            threading.Thread(target=self._read_stdin, daemon=True).start()
        # what 'claw travel|timeout|announce default' goes back to
        self.defaults = {attr: getattr(b100, attr) for attr in
                         ("claw_travel_s", "payload_timeout_s", "claw_announce_s")}

    # ------------------------------------------------------------- input

    def _read_stdin(self):
        while True:
            try:
                chunk = os.read(sys.stdin.fileno(), 4096)
            except (ValueError, OSError):
                chunk = b""
            self._chunks.put(chunk)
            if not chunk:
                return

    def poll(self):
        """Consume any complete line waiting on stdin."""
        if not self.enabled:
            return
        if self._chunks is not None:
            try:
                chunk = self._chunks.get_nowait()
            except queue.Empty:
                return
        else:
            try:
                ready, _, _ = select.select([sys.stdin], [], [], 0)
            except (ValueError, OSError):
                self.enabled = False
                return
            if not ready:
                return
            # Read the descriptor, not sys.stdin: readline() would pull every
            # waiting line into Python's buffer and hand back only the first,
            # and select() never reports the rest, so two lines piped together
            # ran one now and the other whenever more input happened to arrive.
            chunk = os.read(sys.stdin.fileno(), 4096)
        if not chunk:
            self.enabled = False    # EOF: piped input is exhausted
            chunk = b"\n" if self._pending else b""
        self._pending += chunk
        *lines, self._pending = self._pending.split(b"\n")
        for line in lines:
            for part in line.decode("utf-8", "replace").split(";"):
                if part.strip():
                    self.execute(part.strip())

    def step(self):
        """Run any scenario steps that have come due."""
        if self.scenario is None:
            return
        name, steps, i, t0 = self.scenario
        while i < len(steps) and self.b100.t - t0 >= steps[i][0]:
            self.execute(steps[i][1], quiet=True)
            i += 1
        if i >= len(steps):
            self.log("scenario %s: end" % name)
            self.scenario = None
        else:
            self.scenario = (name, steps, i, t0)

    # ----------------------------------------------------------- commands

    def execute(self, line, quiet=False):
        b = self.b100
        parts = line.split()
        cmd, args = parts[0].lower(), parts[1:]
        try:
            if cmd in ("help", "?"):
                self.log(HELP)
                self.log("injections: " + ", ".join(sorted(INJECTIONS)))
            elif cmd == "say":
                self.log("  * " + " ".join(args))
            elif cmd == "status":
                self.log("  t=%6.1f  %s" % (b.t, b.summary()))
            elif cmd == "power":
                if not args or args[0].lower() == "status":
                    self.log("  t=%6.1f  %s" % (b.t, b.power_summary()))
                    return
                on = self._onoff(args)
                b.command_main_power(on)
                self._ok(quiet, "main power %s%s"
                         % ("ON" if on else "OFF",
                            "" if b.hybrid else " requested (packs switch %s)"
                            % ("after the 10 s precharge" if on else "when idle")))
            elif cmd == "nav":
                if not args or args[0].lower() == "status":
                    self.log("  t=%6.1f  %s" % (b.t, b.nav_summary()))
                    return
                b.command_nav(self._onoff(args))
                self._ok(quiet, "nav %s (lamps %s)"
                         % (args[0], "ON" if b.nav_lights_on() else "off"))
            elif cmd == "b103":
                b.b103_board1_online = {"online": True, "offline": False}[
                    args[0].lower()]
                self._ok(quiet, "B103 board 1 %s"
                         % ("online" if b.b103_board1_online
                            else "OFFLINE: nav light frames are lost"))
            elif cmd == "payload":
                b.command_payload(self._onoff(args))
                self._ok(quiet, "payload %s (claw commanded %s)"
                         % (args[0], "open" if b.claw_cmd else "closed"))
            elif cmd == "pd11":
                high = {"high": True, "low": False}.get(args[0].lower())
                b.set_pd11(self._onoff(args) if high is None else high)
                self._ok(quiet, "PD11 %s (claw commanded %s)"
                         % ("high" if b.pd11 else "low",
                            "open" if b.claw_cmd else "closed"))
            elif cmd == "claw":
                self._claw(args, quiet)
            elif cmd == "arm":
                if args and args[0].lower() == "auto":
                    b.armed_forced = None
                else:
                    b.armed_forced = self._onoff(args)
                self._ok(quiet, "armed=%s" % b.armed)
            elif cmd == "reserve":
                b.reserve_s = float(args[0])
                b.reserve_hold = True
                self._ok(quiet, "BATTRSV=%.0fs (held)" % b.reserve_s)
            elif cmd == "pack":
                pack = b.packs[int(args[0]) - 1]
                if args[1].lower() in ("lost", "back"):
                    pack.lost = args[1].lower() == "lost"
                    self._ok(quiet, "pack %s %s" % (args[0], (
                        "silent; B100 zeroes it within %g-%gs"
                        % (BMS_TLM_WINDOW_S, 2 * BMS_TLM_WINDOW_S))
                        if pack.lost else "reporting again"))
                    return
                if args[1].lower() == "serial":
                    pack.serial = int(args[2], 0)
                    self._ok(quiet, "pack %s serial %d; B100 reads it within %gs"
                             % (args[0], pack.serial, BMS_DISCOVERY_S))
                    return
                pack.soc_pct = max(0.0, min(100.0, float(args[1])))
                self._ok(quiet, b.packs_summary())
            elif cmd == "load":
                if len(args) > 1:
                    b.load_spike = (max(0.0, float(args[0])), b.t + float(args[1]))
                elif args:
                    b.load_override = (None if args[0].lower() == "auto"
                                       else max(0.0, float(args[0])))
                self._ok(quiet if args else False, b.packs_summary())
            elif cmd == "hyb":
                b.forced["HYBSTAT"] = int(args[0])
                if len(args) > 1:
                    b.forced["HYBREASON"] = int(args[1])
                self._ok(quiet, "HYBSTAT pinned to %d %s"
                         % (int(args[0]), HYB_NAMES.get(int(args[0]), "?")))
            elif cmd == "force":
                name = args[0].upper()
                if name not in ALL_FIELDS:
                    self.log("  ! unknown field %s" % name)
                    return
                value = float(args[1])
                b.forced[name] = int(value) if value == int(value) else value
                self._ok(quiet, "%s pinned to %s" % (name, args[1]))
            elif cmd == "clear":
                target = args[0].upper() if args else "ALL"
                if target == "ALL":
                    b.forced.clear()
                    b.clear_inj()
                    b.degrade = None
                    b.gen_latched = False
                    b.gen_off_since = None
                    b.reserve_hold = False
                    self._ok(quiet, "cleared all overrides")
                else:
                    b.forced.pop(target, None)
                    b.clear_inj(target.lower())
                    self._ok(quiet, "cleared %s" % target)
            elif cmd == "inject":
                name = args[0].lower()
                if name not in INJECTIONS:
                    self.log("  ! unknown injection %s" % name)
                    return
                duration = float(args[1]) if len(args) > 1 else INJECTIONS[name][0]
                b.set_inj(name, duration)
                self._ok(quiet, "inject %s%s -- %s"
                         % (name, "" if duration is None else " for %gs" % duration,
                            INJECTIONS[name][1]))
            elif cmd == "recover":
                b.clear_inj("gen-lost")
                self._ok(quiet, "generator restored%s"
                         % (" (status still latched)" if b.gen_latched else ""))
            elif cmd == "latch-reset":
                b.gen_latched = False
                self._ok(quiet, "generator-lost latch cleared")
            elif cmd == "degrade":
                which = args[0].lower() if args else "off"
                b.degrade = {"continue": "continue", "soon": "land-soon",
                             "land-soon": "land-soon", "off": None}[which]
                self._ok(quiet, "degrade=%s" % b.degrade)
            elif cmd == "can-busoff":
                b.can_bus_off += 1
                b.can_last_event = 2
                b.can_lec = 4
                self._ok(quiet, "CANBO=%d" % b.can_bus_off)
            elif cmd == "tunnel":
                self._tunnel()
            elif cmd == "scenario":
                self._scenario(args)
            elif cmd in ("quit", "exit"):
                self.quit = True
            else:
                self.log("  ! unknown command %r -- try 'help'" % line)
        except (IndexError, KeyError, ValueError) as err:
            self.log("  ! bad command %r (%s)" % (line, err))

    def _claw(self, args, quiet):
        b = self.b100
        sub = args[0].lower() if args else "status"
        if sub == "status":
            self.log("  t=%6.1f  %s" % (b.t, b.claw_summary()))
        elif sub == "fit":
            is_open = bool(args[1:]) and args[1].lower() == "open"
            if b.fit_claw(is_open):
                self._ok(quiet, "claw fitted %s; detected in %gs"
                         % ("open" if is_open else "closed", b.claw_announce_s))
            else:
                self._ok(quiet, "claw already fitted")
        elif sub == "unplug":
            b.unplug_claw()
            self._ok(quiet, "claw unplugged; -999 in %gs, gone in %gs"
                     % (STALE_S, b.payload_timeout_s))
        elif sub == "none":
            b.forget_claw()
            self._ok(quiet, "no claw; B100 has forgotten it")
        elif sub == "arm":
            b.claw_armed = self._onoff(args[1:])
            self._ok(quiet, "claw %s" % ("armed" if b.claw_armed else "DISARMED"))
        elif sub in ("attach", "detach"):
            b.claw_attached = sub == "attach"
            self._ok(quiet, "payload %s%s"
                     % ("attached" if b.claw_attached else "detached",
                        " (carried once the jaws close)"
                        if b.claw_attached and b.claw_open else ""))
        elif sub == "load":
            b.claw_load_kg = max(0.0, float(args[1]))
            self._ok(quiet, "payload mass %.1f kg" % b.claw_load_kg)
        elif sub in ("travel", "timeout", "announce"):
            attr = {"travel": "claw_travel_s", "timeout": "payload_timeout_s",
                    "announce": "claw_announce_s"}[sub]
            value = (self.defaults[attr] if args[1].lower() == "default"
                     else float(args[1]))
            setattr(b, attr, value)
            self._ok(quiet, "claw %s %gs" % (sub, value))
        elif sub == "bits":
            b.claw_status_bits = self._onoff(args[1:])
            self._ok(quiet, "provisional status bits 9..12 %s"
                     % ("published" if b.claw_status_bits else "held at 0"))
        else:
            self.log("  ! unknown claw command %r -- try 'help'" % sub)

    def _tunnel(self):
        """Hex-dump both payloads, so a wire capture can be checked by eye
        against the byte tables in FREJA_MAVLINK_TUNNEL_V1.md."""
        if not self.b100.hybrid:
            self.log("  ! not a hybrid airframe: no TUNNEL is published")
            return
        snapshot = self.b100.freja()
        tick = int(self.b100.t * 1000.0) & 0xFFFFFFFF
        for payload_type, length, encode in TUNNEL_PAYLOADS:
            body = encode(snapshot, tick)[:length]
            self.log("  TUNNEL type=0x%04X len=%2d  %s"
                     % (payload_type, length,
                        " ".join("%02X" % byte for byte in body)))

    def _scenario(self, args):
        if not args or args[0] == "list":
            self.log("scenarios:")
            for name in sorted(SCENARIOS):
                self.log("  %-12s %s" % (name, SCENARIOS[name][0]))
            return
        if args[0] == "stop":
            self.scenario = None
            self.log("scenario stopped")
            return
        name = args[0]
        if name not in SCENARIOS:
            self.log("  ! no scenario %r -- try 'scenario list'" % name)
            return
        description, steps = SCENARIOS[name]
        self.scenario = (name, steps, 0, self.b100.t)
        self.log("scenario %s: %s" % (name, description))

    def _ok(self, quiet, text):
        self.log("  %s %s" % (">" if quiet else "<", text))

    @staticmethod
    def _onoff(args):
        return {"on": True, "1": True, "off": False, "0": False}[args[0].lower()]


def sweep_values(t, period):
    """--mode sweep: ramp every ranged value, cycle every coded value."""
    out = {}
    for i, (name, lo, hi) in enumerate(SWEEP_RANGES):
        x = math.fmod(t / period + i * 0.1, 1.0)
        tri = 2.0 * x if x < 0.5 else 2.0 * (1.0 - x)
        out[name] = lo + (hi - lo) * tri
    for name, choices in SWEEP_ENUMS:
        out[name] = choices[int(t) % len(choices)]
    return out


def sweep_freja(t, period):
    """--mode sweep: ramp the TUNNEL payload fields and cycle the bridge state.

    The ranged values share the sweep period with the NAMED_VALUE ramps; the
    bridge cycles slower, so a decoder has time to settle on each state and
    show that 1 and 2 blank the readings rather than freezing them.
    """
    def tri(phase, lo, hi):
        x = math.fmod(t / period + phase, 1.0)
        return lo + (hi - lo) * (2.0 * x if x < 0.5 else 2.0 * (1.0 - x))

    bridge = (BRIDGE_FRESH, BRIDGE_FRESH, BRIDGE_FRESH,
              BRIDGE_NEVER, BRIDGE_STALE)[int(t / 2.0) % 5]
    if bridge == BRIDGE_NEVER:
        age_ms = AGE_NEVER
    elif bridge == BRIDGE_STALE:
        age_ms = int(tri(0.3, FREJA_CAN_TIMEOUT_S * 1000.0 + 1, AGE_MAX))
    else:
        age_ms = int(tri(0.3, 0, FREJA_CAN_TIMEOUT_S * 1000.0))
    full = 0xFF
    return {
        "bridge": bridge,
        "age_ms": age_ms,
        "sequence": int(t) & 0xFF,
        "status": int(t) % (HYB_INVALID + 1),
        "reason": int(t) % (FREJA_REASON_MAX + 1),
        # every bit the validator permits, so a decoder's flag rendering is
        # exercised as well as its scalars
        "input_flags": int(t * 2.0) % 0x80,
        "status_flags": int(t * 2.0) % 0x20,
        "reserve_s": tri(0.0, 0.0, RESERVE_FULL_S),
        "model_revision": FREJA_MODEL_REVISION,
        "reserve_flags": int(t) % 0x40,
        "implemented_flags": CRIT_IMPLEMENTED,
        "configured_flags": CRIT_CONFIGURED,
        "satisfied_flags": int(t) % 0x10,
        "latch_flags": int(t) % 0x08,
        "power_flags": full, "energy_flags": full,
        "propulsion_flags": full, "thermal_flags": full,
        "bus_v": tri(0.1, 0.0, 60.0),
        "gen_w": tri(0.2, 0.0, GEN_FULL_W),
        "soc_pct": tri(0.3, 0.0, 100.0),
        "bat12_v": tri(0.4, 0.0, 60.0),
        "bat34_v": tri(0.5, 0.0, 60.0),
        "rpm": tri(0.0, 0.0, 8000.0),
        "fuel1_pct": tri(0.6, 0.0, 100.0),
        "fuel2_pct": tri(0.7, 0.0, 100.0),
        "gen_motor_c": tri(0.8, 0.0, 150.0),
        "gen_ctrl_c": tri(0.85, 0.0, 150.0),
        "cht_c": tri(0.9, 0.0, 150.0),
        "batt_c": tri(0.95, 0.0, 80.0),
    }


def connect_with_retry(connect, sysid, compid, timeout):
    """Open the link, waiting for the far end to appear.

    SITL binds SERIAL5 only once a GCS has connected to SERIAL0, and
    sim_vehicle.py starts this simulator before the autopilot exists at all, so
    the port is routinely absent for the first several seconds. pymavlink gives
    up after six attempts, which used to kill the simulator outright and leave
    the autopilot answering Griff commands itself -- an ACK from 1/1 rather than
    1/25. Keep retrying instead, and reconnect if SITL is later restarted.
    """
    deadline = time.time() + timeout
    announced = False
    while True:
        try:
            return mavutil.mavlink_connection(connect, source_system=sysid,
                                              source_component=compid,
                                              autoreconnect=True, retries=1)
        except Exception as e:
            if time.time() >= deadline:
                raise SystemExit("B100 sim: could not connect to %s after %.0fs: %s"
                                 % (connect, timeout, e))
            if not announced:
                print("B100 sim: waiting for %s ..." % (connect,))
                announced = True
            time.sleep(1.0)


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", default="udpout:127.0.0.1:14550",
                    help="MAVLink connection string (default: %(default)s)")
    ap.add_argument("--mode", choices=("sim", "sweep"), default="sim",
                    help="coupled plant, or ramp every value through its range")
    ap.add_argument("--rate", type=float, default=10.0,
                    help="scheduler tick in Hz; bounds the 10 Hz hybrid rate and "
                         "the 5 Hz claw rate (default: %(default)s)")
    ap.add_argument("--period", type=float, default=6.0,
                    help="sweep-mode ramp period in seconds (default: %(default)s)")
    ap.add_argument("--verbose-nval", action="store_true",
                    help="start with the verbose field set on (as if 6250 param1=1)")
    ap.add_argument("--airframe", choices=("griff30", "griff-hybrid"),
                    default="griff-hybrid",
                    help="which airframe to simulate: griff30 is all-electric "
                         "and publishes the B100 catalog only; griff-hybrid adds "
                         "the engine/generator block and the HybridStatus state "
                         "machine (default: %(default)s)")
    ap.add_argument("--hybrid-transport", choices=("tunnel", "nval", "both"),
                    default="tunnel",
                    help="how hybrid data leaves the board: 'tunnel' is the two "
                         "private TUNNEL payloads the shipping firmware sends, "
                         "'nval' the older Griff_Hybrid_Telemetry NAMED_VALUE "
                         "block, 'both' for migrating a GCS between them "
                         "(default: %(default)s)")
    ap.add_argument("--tunnel-rate", type=float, default=TUNNEL_PUBLISH_HZ,
                    help="TUNNEL publication rate in Hz; the firmware's "
                         "FrejaTunnelTimer is 200 ms (default: %(default)s)")
    ap.add_argument("--hybrid-rate", type=float, default=HYB_PUBLISH_HZ,
                    help="NAMED_VALUE hybrid block downlink rate in Hz "
                         "(default: %(default)s; the onboard ICD rate is 10, "
                         "which is too fast for a GCS link)")
    ap.add_argument("--minimal", action="store_true",
                    help="cut the NAMED_VALUE traffic to the instrument-tray "
                         "values only -- PWRSTAT, plus the hybrid block if "
                         "--hybrid-transport sends it; the TUNNEL pair rides its "
                         "own timer in the firmware, so it is unaffected")
    ap.add_argument("--no-hybrid", action="store_true",
                    help="omit the hybrid side entirely: no TUNNEL payloads and "
                         "no engine/hybrid NAMED_VALUE fields")
    ap.add_argument("--all-float", action="store_true",
                    help="send every value as NAMED_VALUE_FLOAT, as the real board does")
    ap.add_argument("--reserve", type=float, default=RESERVE_FULL_S,
                    help="starting BATTRSV in seconds; lower it to reach the "
                         "Reserve Low (<90) and Emergency Power (<30) states "
                         "quickly, since reserve drains in real time "
                         "(default: %(default)s)")
    ap.add_argument("--pack-soc", type=float, nargs=PACK_COUNT,
                    default=list(PACK_SOC_DEFAULT), metavar="PCT",
                    help="starting state of charge of propulsion packs 1 and 2 "
                         "(BATTERY_STATUS ids 1 and 2) (default: %(default)s)")
    ap.add_argument("--pack-capacity", type=float, default=PACK_CAPACITY_AH,
                    help="capacity of each propulsion pack in Ah; sets how fast "
                         "SoC drains (default: %(default)s)")
    ap.add_argument("--pack-current-positive", action="store_true",
                    help="send discharge current as positive, as the MAVLink "
                         "spec asks; the real B100 sends it negative, which "
                         "leaves the autopilot's BAT.VoltR/Res at 0")
    ap.add_argument("--pack-serial", type=int, nargs=PACK_COUNT,
                    default=list(PACK_SERIAL_DEFAULT), metavar="N",
                    help="BMS serial numbers of packs 1 and 2, as BATSER packs "
                         "their low 12 bits; Griff30 only, the hybrid's B100 "
                         "holds none (default: %(default)s)")
    ap.add_argument("--claw", choices=("fitted", "none"), default="fitted",
                    help="whether a Griff Claw is plugged in at boot; with none, "
                         "B100 never sends CLAWSTAT/CLAWLDKG (default: %(default)s)")
    ap.add_argument("--claw-load", type=float, default=CLAW_LOAD_KG,
                    help="kg carried while the claw is closed on a payload "
                         "(default: %(default)s)")
    ap.add_argument("--claw-travel", type=float, default=CLAW_TRAVEL_S,
                    help="seconds for the claw to open or close; the claw "
                         "firmware cuts the motor after 16 x 200 ms "
                         "(default: %(default)s)")
    ap.add_argument("--claw-announce", type=float, default=CLAW_ANNOUNCE_S,
                    help="seconds from fitting the claw to B100 detecting it "
                         "(default: %(default)s)")
    ap.add_argument("--payload-timeout", type=float, default=PAYLOAD_TIMEOUT_S,
                    help="seconds without claw CAN traffic before B100 drops to "
                         "'no payload' and stops the claw fields; 200 on the "
                         "board, lower it to test unplugging (default: %(default)s)")
    ap.add_argument("--claw-status-bits", action="store_true",
                    help="also set CLAWSTAT bits 9..12 (command, power, armed, "
                         "rx ok); their polarity is unconfirmed, so they are 0 "
                         "by default")
    ap.add_argument("--faults", action="store_true",
                    help="sim mode: lose the generator once running")
    ap.add_argument("--fault-after", type=float, default=45.0,
                    help="seconds after power ON to lose the generator (default: %(default)s)")
    ap.add_argument("--fault-duration", type=float, default=60.0,
                    help="seconds before the generator recovers (default: %(default)s)")
    ap.add_argument("--power-on", action="store_true",
                    help="boot already powered instead of waiting for 6200 param1=1")
    ap.add_argument("--heartbeat", action="store_true",
                    help="also emit a HEARTBEAT from compid 25")
    ap.add_argument("--sysid", type=int, default=B100_SYSID,
                    help="source system id (default: %(default)s)")
    ap.add_argument("--compid", type=int, default=B100_COMPID,
                    help="source component id (default: %(default)s)")
    ap.add_argument("--no-console", action="store_true",
                    help="do not read trigger commands from stdin")
    ap.add_argument("--script", action="append", default=[],
                    help="console command to run at startup; repeatable, e.g. "
                         "--script 'scenario gen-loss'")
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="log state each second and every command handled")
    ap.add_argument("--connect-timeout", type=float, default=120.0,
                    help="seconds to keep retrying the connection before "
                         "giving up (default: %(default)s)")
    args = ap.parse_args()
    global PACK_CURRENT_SIGN
    PACK_CURRENT_SIGN = 1 if args.pack_current_positive else -1

    mav = connect_with_retry(args.connect, args.sysid, args.compid,
                             args.connect_timeout)
    print("B100 sim: %s, sys %u comp %u on %s, mode=%s"
          % (args.airframe, args.sysid, args.compid, args.connect, args.mode))
    hybrid_on = (args.airframe == "griff-hybrid") and not args.no_hybrid
    nval_on = hybrid_on and args.hybrid_transport in ("nval", "both")
    tunnel_on = hybrid_on and args.hybrid_transport in ("tunnel", "both")
    if hybrid_on:
        print("hybrid data: %s"
              % ", ".join(
                  (["TUNNEL 0x%04X/0x%04X at %gHz"
                    % (TUNNEL_HYBRID_TYPE, TUNNEL_OPERATOR_TYPE, args.tunnel_rate)]
                   if tunnel_on else [])
                  + (["NAMED_VALUE hybrid block at %gHz" % args.hybrid_rate]
                     if nval_on else [])))
    if args.mode == "sim" and not args.power_on:
        print("waiting for MAV_CMD 6200 param1=1 (Main Power ON) -- %s"
              % ("engine off until then" if args.airframe == "griff-hybrid"
                 else "main power off until then"))
    if not args.no_console:
        print("console ready: type 'help' for triggers, 'scenario list' for timelines")

    b100 = B100(faults=args.faults, fault_after=args.fault_after,
                fault_duration=args.fault_duration,
                hybrid=hybrid_on,
                reserve_s=args.reserve,
                claw_fitted=args.claw == "fitted",
                claw_load_kg=args.claw_load,
                claw_travel_s=args.claw_travel,
                claw_announce_s=args.claw_announce,
                payload_timeout_s=args.payload_timeout,
                claw_status_bits=args.claw_status_bits,
                pack_soc=args.pack_soc,
                pack_capacity_ah=args.pack_capacity,
                pack_serial=args.pack_serial)
    b100.verbose = args.verbose_nval
    if args.power_on:
        b100.boot_powered()

    def send(name, value):
        key = name.encode("ascii")[:9]
        if name in INT_VALUES and not args.all_float:
            mav.mav.named_value_int_send(boot_ms, key, int(round(value)))
        else:
            mav.mav.named_value_float_send(boot_ms, key, float(value))

    def send_tunnel(snapshot):
        """Both payloads, broadcast to 0/0 as the firmware sends them.

        target_system/target_component stay 0 until the CU's MAVLink address is
        assigned, which is also what makes the autopilot forward them on to
        every link rather than consuming them.
        """
        for payload_type, length, encode in TUNNEL_PAYLOADS:
            mav.mav.tunnel_send(0, 0, payload_type, length,
                                encode(snapshot, boot_ms))

    def plant_input(msg):
        """SITL data that only the pack model reads (throttle, hover
        throttle), requested by request_plant_input(). Real B100 never asks
        for it, so it stays out of the UART7 counters."""
        if (msg.get_srcSystem() != B100_SYSID
                or msg.get_srcComponent() != CUBE_COMPID):
            return False
        kind = msg.get_type()
        if kind == "VFR_HUD":
            b100.plant_throttle = msg.throttle / 100.0
            b100.plant_throttle_t = b100.t
            return True
        if kind == "PARAM_VALUE" and msg.param_id == "MOT_THST_HOVER":
            b100.plant_hover = msg.param_value
            return True
        return (kind == "COMMAND_ACK"
                and msg.command == mav1.MAV_CMD_SET_MESSAGE_INTERVAL)

    def request_plant_input():
        """Ask SITL, on this link only, for VFR_HUD at 5 Hz (again whenever it
        has gone stale, e.g. after an autopilot reboot) and MOT_THST_HOVER,
        which the autopilot keeps learning in flight."""
        if (b100.plant_throttle_t is None
                or b100.t - b100.plant_throttle_t > PACK_THROTTLE_STALE_S):
            mav.mav.command_long_send(B100_SYSID, CUBE_COMPID,
                                      mav1.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                      mav1.MAVLINK_MSG_ID_VFR_HUD, 200000,
                                      0, 0, 0, 0, 0)
        mav.mav.param_request_read_send(B100_SYSID, CUBE_COMPID,
                                        b"MOT_THST_HOVER", -1)

    console = Console(b100, enabled=not args.no_console)
    for line in args.script:
        console.execute(line)

    tick = 1.0 / args.rate
    start = time.time()
    prev = start
    boot_ms = 0
    due_1hz = due_can = due_ver = due_hyb = due_claw = due_hb = due_log = 0.0
    due_tunnel = due_batt = due_plant = 0.0
    # publish_battery_serial_telemetry_1hz()'s own memory
    batser_published, batser_last, batser_last_ms = False, 0, 0

    while True:
        cycle_start = time.time()
        now = cycle_start - start
        dt = max(1e-3, cycle_start - prev)
        prev = cycle_start
        boot_ms = int(now * 1000)

        # --- drain whatever QGC has sent us ------------------------------
        while True:
            msg = mav.recv_match(blocking=False)
            if msg is None:
                break
            if plant_input(msg):
                continue
            b100.note_packet(msg)
            if msg.get_type() != "COMMAND_LONG":
                continue    # COMMAND_INT is a no-op on the real board
            result = b100.handle_command_long(msg, args.compid)
            if result is None:
                if args.verbose:
                    print("  <-- cmd %d from %d/%d targeting %d/%d  --> no ACK"
                          % (msg.command, msg.get_srcSystem(), msg.get_srcComponent(),
                             msg.target_system, msg.target_component))
                continue
            mav.mav.command_ack_send(msg.command, result, 0, 0,
                                     msg.get_srcSystem(), msg.get_srcComponent())
            if args.verbose:
                print("  <-- cmd %d p1=%g p2=%g from %d/%d  --> ACK %s"
                      % (msg.command, msg.param1, msg.param2,
                         msg.get_srcSystem(), msg.get_srcComponent(),
                         mav1.enums["MAV_RESULT"][result].name))

        if now >= due_plant:
            due_plant = now + 5.0
            request_plant_input()

        console.poll()
        if console.quit:
            print("bye")
            return
        b100.step(dt)
        console.step()

        # --- publish on the documented schedule --------------------------
        if args.mode == "sweep":
            values = sweep_values(now, args.period)
            values.update(b100.forced)
            for name in values:
                send(name, values[name])
            if tunnel_on and now >= due_tunnel:
                due_tunnel = now + 1.0 / args.tunnel_rate
                send_tunnel(sweep_freja(now, args.period))
        else:
            values = b100.values()
            if args.minimal:
                if now >= due_hyb:
                    due_hyb = now + 1.0 / args.hybrid_rate
                    fields = HYBRID_FIELDS + ("PWRSTAT",) if nval_on else ("PWRSTAT",)
                    for name in fields:
                        send(name, values[name])
                _publish_done = True
            else:
                _publish_done = False
            if not _publish_done and now >= due_claw:   # 5 Hz
                due_claw = now + 0.2
                for name in CLAW_5HZ:
                    # only while B100 believes a claw is fitted; a forced
                    # value is the operator's override and goes out anyway
                    if b100.claw_publishing() or name in b100.forced:
                        send(name, values[name])
            if not _publish_done and now >= due_1hz:    # 1 Hz
                due_1hz = now + 1.0
                for name in NORMAL_1HZ:
                    send(name, values[name])
                if b100.verbose:
                    for name in VERBOSE_1HZ:
                        send(name, values[name])
                # BATSER is checked every second but only sent on the first
                # check, on change, or 60 s after it last went out
                for name in BATSER_ON_CHANGE:
                    if should_publish_battery_serials(batser_published, batser_last,
                                                      values[name], boot_ms,
                                                      batser_last_ms):
                        send(name, values[name])
                        batser_published = True
                        batser_last, batser_last_ms = values[name], boot_ms
            # 10 Hz per GRIFF-HYB-ICD-001 s6; "mav-stale" stops it entirely so
            # that the receiver's own staleness timeout can be demonstrated
            if (not _publish_done and now >= due_hyb and nval_on
                    and not b100.injected("mav-stale")):
                due_hyb = now + 1.0 / args.hybrid_rate
                for name in HYBRID_FIELDS:
                    send(name, values[name])
            if not _publish_done and now >= due_can:    # 10 s
                due_can = now + 10.0
                for name in CAN_10S_NORMAL:
                    send(name, values[name])
                if b100.verbose:
                    for name in CAN_10S_VERBOSE:
                        send(name, values[name])
            if not _publish_done and now >= due_ver:    # 60 s
                # the timer runs regardless, so turning verbose on does not
                # bring GXVER forward: it waits for the next 60 s tick
                due_ver = now + 60.0
                if b100.verbose:
                    for name in VERSION_60S_VERBOSE:
                        send(name, values[name])

        # The firmware's FrejaTunnelTimer is independent of the NAMED_VALUE
        # schedule, so this is not gated by --minimal. "mav-stale" stops it, to
        # exercise the CU's own missing-message timeout.
        if (args.mode == "sim" and tunnel_on and now >= due_tunnel
                and not b100.injected("mav-stale")):
            due_tunnel = now + 1.0 / args.tunnel_rate
            send_tunnel(b100.freja())

        # batteryTimer: its own 500 ms timer, sent in every mode and never cut
        # by --minimal, one message per pack
        if now >= due_batt:
            due_batt = now + 1.0 / PACK_PUBLISH_HZ
            for i, pack in enumerate(b100.packs):
                mav.mav.battery_status_send(**battery_status_fields(i, pack))

        if args.heartbeat and now >= due_hb:
            due_hb = now + 1.0
            mav.mav.heartbeat_send(mav1.MAV_TYPE_GENERIC, mav1.MAV_AUTOPILOT_INVALID,
                                   0, 0, mav1.MAV_STATE_ACTIVE)

        if args.verbose and args.mode == "sim" and now >= due_log:
            due_log = now + 1.0
            pinned = ("  [pinned: %s]" % ",".join(sorted(b100.forced))
                      if b100.forced else "")
            # what is on the wire: STAT/LDKG, or nothing at all without a claw
            claw = ("%g/%.1fkg" % (values["CLAWSTAT"], values["CLAWLDKG"])
                    if b100.claw_publishing() else "none")
            packs = "/".join("%.1fV,%.0f%%" % (p.voltage(), p.soc_pct)
                             for p in b100.packs)
            if b100.hybrid:
                bridge, age_ms = b100.bridge()
                print("t=%6.1f  GFSTATUS=%07d PWRSTAT=%03d HYB=%d %-26s rpm=%5.0f "
                      "rsv=%5.0fs fltT=%5.0fs claw=%-11s brg=%d/%s "
                      "packs=%s cmds=%d%s"
                      % (now, values["GFSTATUS"], values["PWRSTAT"],
                         values["HYBSTAT"],
                         HYB_NAMES.get(values["HYBSTAT"], "?")
                         + ("/" + RSN_NAMES.get(values["HYBREASON"], "?")
                            if values["HYBREASON"] else ""),
                         values["ENGRPM"], values["BATTRSV"],
                         values["HYBFLTIME"], claw,
                         bridge,
                         "never" if age_ms == AGE_NEVER else "%dms" % age_ms,
                         packs, values["GFCMDCNT"], pinned))
            else:
                print("t=%6.1f  GFSTATUS=%07d PWRSTAT=%03d %s nav=%d lamps=%-3s "
                      "pld=%d claw=%-11s cubeHB=%s packs=%s cmds=%d%s"
                      % (now, values["GFSTATUS"], values["PWRSTAT"],
                         b100.power_phase, values["GFNAV"],
                         "ON" if b100.nav_lights_on() else "off",
                         values["GFPLD"], claw,
                         "timeout" if b100.cube_heartbeat_timed_out() else "ok",
                         packs, values["GFCMDCNT"], pinned))

        time.sleep(max(0.0, tick - (time.time() - cycle_start)))


if __name__ == "__main__":
    main()
