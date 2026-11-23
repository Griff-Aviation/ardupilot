# Griff states in SITL: what they are and how to trigger them

Reference for `griff_b100_sim.py`, which plays the B100 bridge board (and a
modelled EMU) alongside SITL. Run the sim in its own terminal and type the
trigger commands into it; `help` lists them and `scenario list` the timelines.

## Running it

Pick a Griff frame and everything is wired up for you:

    sim_vehicle.py -v ArduCopter -f Griff-Hybrid --console --map
    sim_vehicle.py -v ArduCopter -f Griff30 --console --map

sim_vehicle.py gives the autopilot a SERIAL5 on TCP 5765 (+10 per instance),
starts this simulator against it in its own window, and picks the airframe
profile from the frame. `default_params/griff*.parm` sets `SERIAL5_PROTOCOL 2`,
so no manual param set or restart is needed. `--no-griff-b100` suppresses the
simulator; `--griff-b100-args` passes extra arguments through.

Griff30 is all-electric and publishes the B100 catalog only. Griff-Hybrid adds
the engine/generator block, the HybridStatus state machine, and the two MAVLink
`TUNNEL` payloads the board uses to carry Freja's telemetry.

On Griff-Hybrid, `MAV_CMD 6200 param1=1` (main power ON) runs the engine up
through `READY` and `STARTING` to `NORMAL`. That trigger is a simulator
convenience: the hybrid drafts define no engine-start command, and
GRIFF-HYB-DDR-001 has `READY` merely *permit* a start commanded elsewhere.

To drive it by hand instead, put it behind the autopilot yourself:

    term 1:  sim_vehicle.py -v ArduCopter --console --map -A "--serial5 tcp:5765"
             # once, then restart SITL:  param set SERIAL5_PROTOCOL 2
    term 2:  python3 Tools/autotest/griff_b100_sim.py --connect tcp:127.0.0.1:5765 -v

The autopilot learns a route to sysid 1 / compid 25 from the sim's first packet,
then forwards Griff commands out to it and relays its NAMED_VALUE telemetry back
to every GCS. Verified end to end: `6200 param1=1` aimed at 1/25 comes back
`MAV_RESULT_ACCEPTED` from 1/25, and the B100 fields reach a GCS on 5760. In
normal mode that is only a handful; see
[B100 NAMED_VALUE fields](#b100-named_value-fields-shipping-firmware).

The GCS must address **1/25**. Aim a Griff command at the autopilot's own
component and the autopilot answers it instead:

    ACK cmd=6200 result=3 (MAV_RESULT_UNSUPPORTED) from 1/1

The same thing happens to a correctly addressed command when no component 1/25
has ever been seen: `MAVLink_routing.cpp` rule 1e makes the flight controller
process anything for its own system id whose target component it cannot route,
and ArduPilot has no handler for 6200. An UNSUPPORTED ack from 1/1 therefore
means "the B100 is not on this link", not "the command is wrong".

In MAVProxy: `set target_component 25`, then `long 6200 1`.

Three sources of truth, and they are not the same maturity:

| Family | Spec | Status |
| --- | --- | --- |
| B100 payload/power board | `G135-B100-2022/docs/MavlinkNamedValueFloatFields.md`, branch `nval-slimming` | shipping firmware |
| Freja hybrid over `TUNNEL` | `G135-B100-2022/docs/FREJA_MAVLINK_TUNNEL_V1.md` | shipping firmware |
| Hybrid / EMU state machine | `Griff_Hybrid_Telemetry_Draft/GRIFF-HYB-{ICD,SM,VER}-001` | Draft 0.1 |

The middle row is how hybrid data actually leaves the board, so it is what the
simulator publishes by default. The `HYBSTAT`/`HYBREASON`/`ENGRPM` NAMED_VALUE
block from the bottom row is *not* in B100 firmware and never was; it is kept
behind `--hybrid-transport` for the GCS code that still reads it:

| `--hybrid-transport` | Publishes |
| --- | --- |
| `tunnel` (default) | `TUNNEL` 0x8001 + 0x8002 at 5 Hz |
| `nval` | the Draft 0.1 NAMED_VALUE hybrid block at 10 Hz |
| `both` | both, for migrating a GCS from one to the other |

## Batteries

The Griff frames monitor their packs the way the aircraft does: through the
B100. There are two separate battery models, and only one of them is what the
autopilot and the GCS see.

| | Where | What it does |
| --- | --- | --- |
| Physics battery | `models/griff-60v.json`, `SIM_BATT_*` | powers SITL's motors; one 60 V battery |
| Monitored packs | this simulator | two propulsion packs, published as `BATTERY_STATUS` from 1/25 |

### What the B100 sends

From `GA_mavlink.cpp` `getBatteryStatus()` and the 500 ms `batteryTimer` loop,
the sim sends one `BATTERY_STATUS` per pack every 500 ms (2 Hz each) from
1/25, on the same SERIAL5 link as everything else:

| Field | Value |
| --- | --- |
| `id` | pack index + 1, so **1 and 2** |
| `voltages[0]` | pack voltage, mV |
| `voltages[1..9]`, `voltages_ext` | **0**, not `UINT16_MAX` as the MAVLink spec asks |
| `current_battery` | cA, **negative** while discharging, as the real B100 sends it (`--pack-current-positive` flips it) |
| `battery_remaining` | SoC, % |
| `temperature` | pack temperature, cdegC (the board passes the BMS `cellTemp` through; the BMS unit is unconfirmed) |
| `current_consumed`, `energy_consumed` | -1 |
| `time_remaining` | 0 |
| `battery_function`, `type` | `PROPULSION`, `LION` |
| `charge_state` | always `OK`, however low the pack |

These go out on their own timer in every mode. `--minimal` doesn't stop them.

### A pack that stops reporting

`pack <1|2> lost` makes that pack's BMS go silent, as with the battery
unplugged or the aircraft on bench power through the power pins. `pack <1|2>
back` brings it back. Only the telemetry stops: the pack keeps its FET state,
keeps powering the link and keeps draining. B100 keeps sending
`BATTERY_STATUS` for it anyway:

- For the rest of the current 5 s `tlmTime` window it repeats the pack's last
  values.
- At the end of the first window with no status, `batteryhandler()` clears the
  pack's record (`Battery[i] = {}`), so it arrives 5-10 s after the loss.
  From then on the pack is sent as 0 V, 0 A, 0 % and 0 °C, still with
  `charge_state` OK.
- `BATSER` drops the pack's serial. Its `PWRSTAT` digit goes stale after 2 s,
  well before the zero-fill: 2 if the pack was last ON, otherwise 0.

The autopilot accepts the 0 V as a reading and stays healthy, because messages
keep arriving. It republishes the pack with no voltage (`voltages[0]` =
`UINT16_MAX`) but 0 %. That is the GGC "Ok with no battery" case.

### The packs (plant model, not B100 behaviour)

Load, sag and capacity are fitted to a real flight log (two packs, ~5 min
mission: 88-132 A per pack in flight, 56.4 V → 51.0 V at 75 → 60 %).

- **SoC** starts at 80 % for pack 1 and 60 % for pack 2 (`--pack-soc 80 60`),
  so a GCS that mixes the two up shows it at once. It drains by counting
  current against `--pack-capacity` (60 Ah per pack by default).
- **Voltage** follows a Li-ion rest-voltage curve scaled so that 100 % is the
  physics battery's 60 V. 80 % is about 56.4 V and 60 % about 54.0 V. Sag is
  16 mΩ at once plus 5 mΩ of polarisation that settles over ~10 s, so a
  hovering pack reads ~2.1 V under its rest voltage and recovers most of that
  within 2 s of landing.
- **Current** is 1.2 A per pack disarmed. Armed, it follows SITL's throttle:
  101 A × (throttle / `MOT_THST_HOVER`)^1.36 per pack, with a slow ±8 %
  wander for wind and manoeuvring. B100 never sees the load, so the sim reads
  `VFR_HUD` and `MOT_THST_HOVER` from the autopilot over its own SERIAL5 link
  as a plant input only; those messages stay out of the UART7 counters.
  Without them it draws the hover current whenever armed. The fuller pack
  carries a little more. `arm on|off` on the console overrides the armed bit.
- **Temperature** rises from 15 °C toward 32 °C in flight, with a 5 min time
  constant.

`pack <1|2> <soc%>` on the console sets a pack's charge, and `status`, `load`
and `-v` show both packs with their rest voltage. Hovering for a minute takes
each pack down by about 2.8 %.

`load <A>` holds each pack's draw (armed or not), `load <A> <s>` is a spike
that ends by itself, and `load auto` returns to the throttle. `scenario sag`
walks through hover sag below 52 V on healthy packs, a 250 A burst, a pack that
is genuinely low (caution) and one that is nearly empty (red), for checking
a GCS's battery-voltage alerts. Hover first, or `load 101` to fake the hover
on the ground.

### What the autopilot does with them

`default_params/griff*.parm` sets `BATT_MONITOR 32` / `BATT2_MONITOR 32`, the
MAVLink battery monitor. Each instance accepts exactly one source:

| | `MAV_SYS` | `MAV_CMP` | `MAV_ID` | `SERIAL_NUM` |
| --- | --- | --- | --- | --- |
| `BATT_` | 1 | 25 | 1 | 1 |
| `BATT2_` | 1 | 25 | 2 | 2 |

`SERIAL_NUM` is what the aircraft's tuning sets. On master firmware it has no
effect on matching, and `BATTn_MAV_*` left at -1 accepts nothing.

The autopilot republishes the packs as its own `BATTERY_STATUS` **ids 0 and 1**
from 1/1, and it also forwards the B100's originals to every GCS link. A GCS
therefore sees four sources, exactly as on the aircraft:

| sysid/compid | id | Carries |
| --- | --- | --- |
| 1/1 | 0 | pack 1 |
| 1/1 | 1 | pack 2 |
| 1/25 | 1 | pack 1 |
| 1/25 | 2 | pack 2 |

A GCS that keys batteries on `id` alone gets battery 1 from two packs, 2 Hz
each, alternating, plus a phantom battery 2. This is the GGC flip. To watch it,
run the sniffer on a spare MAVProxy output (see below) in battery mode:

    python3 Tools/autotest/griff_mav_sniff.py --batteries --window 30 --trace

Sniffed on SITL (Griff30, hovering):

     t(s)  sys/comp  id   voltage   current   SoC
    15.09   1/25     1    55.70 V   14.94 A   79%   <- id 1 = pack 1
    15.09   1/25     2    53.36 V   13.63 A   59%
    15.26   1/1      0    55.70 V   14.94 A   79%
    15.51   1/1      1    53.36 V   13.63 A   59%   <- id 1 = pack 2
    15.62   1/25     1    55.70 V   15.02 A   79%   <- id 1 = pack 1

The failsafe settings match the G30/G60 tuning files: `LOW_VOLT`/`CRT_VOLT` 0,
`FS_LOW_ACT`/`FS_CRT_ACT` 0, `CAPACITY 1000000`, `LOW_MAH` 20000/30000.
Nothing trips at boot. There are no voltage thresholds, and the MAVLink monitor
never counts consumed mAh, so `LOW_MAH` cannot be reached. Arming does wait
for both monitors to be healthy, which means the B100 sim has to be sending. If
it stops, each monitor goes unhealthy after 5 s and, when armed, the autopilot
reports `Battery n is missing` (report only).

### The physics battery

The 60 V has to come from the **frame model**, not from `SIM_BATT_VOLTAGE`.
SITL scales motor thrust by `voltage / maxVoltage` (`SIM_Motor.cpp`
`calculate_forces`), where `maxVoltage` is the frame's, 12.6 V by default. Set
`SIM_BATT_VOLTAGE 60` on its own and every motor gets ~4.8x the outflow
velocity: the aircraft ignores its takeoff target and climbs away at an
accelerating rate, past 5 km and still going. `griff-60v.json` moves
`maxVoltage` and `refVoltage` to 60 so the ratio stays 1.0, and `Frame::init`
then defaults `SIM_BATT_VOLTAGE` to 60 by itself. Nothing else is overridden,
so the dynamics are the stock X quad and hover draw is ~29 A at 60 V.

Raising `SIM_BATT_VOLTAGE` by hand brings back the runaway, because the frame
model's `maxVoltage` does not follow it. To fly a different pack voltage, edit
`models/griff-60v.json` and keep the two fields equal.

The physics battery and the monitored packs are not coupled. The packs don't
see the motors' actual draw, and the physics battery doesn't drain with the
packs' SoC.

On Griff-Hybrid, the pack voltages in `TUNNEL` 0x8002 (`bat12_v`, `bat34_v`) are
Freja's own measurements of its battery pairs, from the reserve model on its
45.0-54.6 V scale. They are not the B100's two packs above. How Freja's pairs
map onto those packs is not established, so the sim keeps them apart.

## Debugging ACKs when GGC says nothing came back

GGC files a command under the component it addressed, but matches the ACK on the
component that **answers** (`MavCommandQueue.cc` `handleCommandAck`). So an ACK
from the autopilot for a command aimed at the B100 is discarded, and "answered
UNSUPPORTED" and "never answered" look identical in the UI.

Watch the link with the sniffer, on a spare MAVProxy output:

    mavproxy.py --master tcp:127.0.0.1:5760 \
        --out udp:127.0.0.1:14550 \
        --out udp:127.0.0.1:14551
    python3 Tools/autotest/griff_mav_sniff.py --connect udpin:127.0.0.1:14551

Three outcomes, and each means something different:

| Sniffer shows | Meaning |
| --- | --- |
| `ACK ... ACCEPTED from 1/25` | the B100 answered; GGC accepts it |
| `ACK ... UNSUPPORTED from 1/1` | the autopilot answered for it; the B100 is not on the link, and GGC silently discards the ACK |
| nothing at all | the command never reached anything that answers |

To see it from GGC's own side, start it with the command-queue log enabled:

    ./GriffGroundControl --logging:Vehicle.MavCommandQueue

`handleCommandAck Ack not in list` means the ACK arrived and was dropped on the
component mismatch. No line at all means it never arrived.

## Hybrid data over MAVLink TUNNEL (FREJA_MAVLINK_TUNNEL_V1)

B100 reads Freja's telemetry off CAN and republishes it on UART7 as two private
`TUNNEL` payloads every 200 ms, broadcast to `0/0` from sysid 1 / `MAV_COMP_ID_USER1`
(25). Broadcast is what makes an unchanged ArduPilot forward them to every link
rather than consuming them, and it stands until the CU's MAVLink address is
assigned. Multibyte fields are unsigned **big-endian**; every byte past the
declared length is zero.

| Type | Length | Carries |
| --- | --- | --- |
| `0x8001` | 22 | HybridStatus: status, reason, reserve, criteria and latch flags |
| `0x8002` | 29 | Operator: bus, generator, SOC, pack voltages, rpm, fuel, temperatures |

Byte 0 is the format version (`1`) and byte 1 is the **bridge state** — B100's own
view of the CAN link, in its own namespace. It never replaces a Freja ReasonCode:

| State | Meaning | Trigger | What the payload carries |
| --- | --- | --- | --- |
| 0 | a cycle was accepted within 500 ms | nominal | Freja's real status and readings |
| 1 | no cycle has ever been accepted | `inject emu-missing` | status 10, reason 0, age `0xFFFF`, sentinels |
| 2 | the last accepted cycle aged out | `inject emu-stale`, `gx-fault` | status 10, reason 0, real age, sentinels |

A **rejected** frame never refreshes the sample, so an integrity or source-id
failure (`inject can-integrity`, `inject src-invalid`) ages out to state 2 exactly
as a silent bus does — it gets no state of its own. States 1 and 2 publish INVALID
rather than the last plausible reading, which is the entire point of the byte.

Unavailability is per field, not per message: when a validity bit is clear the
value is written as `0xFF` / `0xFFFF`, never as a measurement of zero. `inject
op-unavail` clears the bits for fuel 2, battery 3/4 and the generator-controller
temperature; `inject soc-estimated` marks SOC estimated rather than measured.

The CU is still responsible for its own missing-message timeout: bridge state
cannot report a message that never arrives. `inject mav-stale` stops publication
outright to exercise exactly that.

To read the payloads by eye, type `tunnel` at the console — it hex-dumps both as
they go on the wire, so a capture can be checked against the byte tables in
`FREJA_MAVLINK_TUNNEL_V1.md`:

    TUNNEL type=0x8001 len=22  01 00 01 01 00 40 00 01 2C 00 01 00 0F 07 01 00 ...
    TUNNEL type=0x8002 len=29  01 00 01 FF FF FF FF 00 03 E8 6D 6C 0D FF FF 64 ...

`status` prints the bridge state, the accepted-cycle age and the rejected-frame
count alongside the EMU status, because the two can legitimately disagree: a
fresh bridge (0) can carry `HYBSTAT=10` when Freja itself declares invalid
(`inject emu-invalid`), and that is a different fault from a dead bridge.

## HYBSTAT — hybrid status (GRIFF-HYB-ICD-001 s4)

Carried in `TUNNEL` 0x8001 byte 3, and as the `HYBSTAT` NAMED_VALUE under
`--hybrid-transport nval|both`.

Resolved by the priority table in GRIFF-HYB-SM-001 s2, not by order of arrival:
INVALID > EMERGENCY_POWER_ONLY > GENERATOR_LOST > RESERVE_LOW > LAND_SOON >
DEGRADED_CONTINUE > STARTING > NOT_READY > READY > NORMAL.

| Value | Name | Trigger | Verifies |
| --- | --- | --- | --- |
| 0 | UNKNOWN | `inject boot` | HST-EMU-001 |
| 1 | NOT_READY | `power off` | |
| 2 | READY | `power on` (first 2 s) | HST-EMU-003 |
| 3 | STARTING | `power on` (2-9 s), or reserve < 120 s | HST-EMU-004 |
| 4 | NORMAL | `power on`, reserve >= 120 s | HST-EMU-005 |
| 5 | DEGRADED_CONTINUE | `degrade continue` | no Draft 0.1 stimulus |
| 6 | DEGRADED_LAND_SOON | `degrade soon` | no Draft 0.1 stimulus |
| 7 | GENERATOR_LOST | `arm on` then `inject gen-lost` | HST-EMU-007/009 |
| 8 | FORCED_LANDING_RESERVE_LOW | `reserve 85` with generator online | HST-EMU-012 |
| 9 | EMERGENCY_POWER_ONLY | `inject gen-lost` + `reserve 85` | HST-EMU-013/024 |
| 10 | INVALID | any `inject emu-*` / `can-integrity` / `gx-fault` / `src-invalid` | HST-EMU-014/025 |

Behaviour the triggers exercise, not just the value: generator loss is debounced
500 ms (`inject gen-lost 0.3` must NOT move the status), latches while armed, and
releases on `arm off`; NORMAL is entered only above 120 s reserve and left below
90 s.

## HYBREASON — reason code (GRIFF-HYB-ICD-001 s5)

Carried in `TUNNEL` 0x8001 byte 4. B100's frame validator accepts reason `0..12`,
so Freja's own enumeration is wider than the Draft 0.1 set below; 8..12 are
unnamed here because no document in either repo names them yet.

Codes 2, 3, 4, 5 and 7 are bridge faults. Over `TUNNEL` they appear as a nonzero
bridge state with reason **0**, not as the reason code — only `emu-invalid`
(reason 1) reaches the CU as a reason, because only it is Freja's own verdict.
The reason codes below are what the NAMED_VALUE block reports.

| Code | Name | Trigger |
| --- | --- | --- |
| 0 | NONE | nominal |
| 1 | EMU_DECLARED_INVALID | `inject emu-invalid` |
| 2 | EMU_STATUS_STALE | `inject emu-stale` |
| 3 | EMU_STATUS_MISSING | `inject emu-missing` |
| 4 | CAN_INTEGRITY_FAIL | `inject can-integrity` |
| 5 | GX_BRIDGE_FAULT | `inject gx-fault` |
| 6 | MAVLINK_STATUS_STALE | `inject mav-stale` (receiver-side; publication simply stops) |
| 7 | SOURCE_ID_INVALID | `inject src-invalid` |

## B100 NAMED_VALUE fields (shipping firmware)

The sim follows G135-B100-2022 branch `nval-slimming` (v1.6.3 plus 0257a52 and
d42e386), which cut normal mode down to the essentials:

| Mode | Fields |
| --- | --- |
| Normal | `GFSTATUS`, `PWRSTAT` at 1 Hz; `BATSER` on change (checked at 1 Hz) and at least every 60 s; `CANBO` every 10 s; `CLAWLDKG`/`CLAWSTAT` at 5 Hz while a claw is fitted |
| Verbose (`6250 param1=1`) | all of the above, plus `HBPKTCNT` `CUBEHBCN` `HBID` `HBAUTO`, the `U7*`/`MV*` UART7 and parser block, `CMDLGCNT` `CMDLGID` `CMDLGTGT` `PDINSTAT`, `GFCMDP1` `GFCMDTGT` `GFCMDSYS` `GFCMDCMP` `GFCMDSEQ` `GFCMDCNT` `GFMAIN` `GFNAV` `GFPLD` `GFGIMBAL` `GFRESET` `GFCMDAGE` at 1 Hz, the rest of the CAN block every 10 s, and `GXVER` on the 60 s tick |

`CUBEHBTO`, `GFCMDID`, `GFCMDRES` and `GFSTATE` are no longer sent at all,
verbose included. `GFSTATUS` carries what the first, second and fourth said, and
a command's result is only in its `COMMAND_ACK`. `GFCMDCNT` and `PDINSTAT` moved
to verbose and keep counting while it is off. Turning verbose on does not bring
`GXVER` forward: it goes out on the next 60 s tick of a timer that never stops.

The board's verbose set also has a precharge block (`PCHSTAT`, `AIRFRAME`,
`MCONEXP`, `MCONCNT`, `MCONMASK`, `PCHSM`, `PCHSTEP`, `PCHCMD`, `PCHFAIL`). The sim
does not model the B103 or the state-machine counters behind it, so it does not
send that block.

### GFSTATUS

`GFSTATUS = H*1000000 + CCCC*100 + QQ`, with `QQ = 9*MAIN + 3*NAV + PLD`.

| Part | Meaning | Trigger |
| --- | --- | --- |
| `H` | 1 Cube heartbeat fresh, 2 none for 5 s. Until the first heartbeat the 5 s are counted from boot, so a standalone sim reads 2 after 5 s | `inject cube-loss` |
| `CCCC` | last Griff command id, 0 before the first; any command in 6200..6251, denied, unsupported or aimed at the wrong target included | send any 62xx |
| `QQ` | Main, NAV and payload trits: 0 OFF, 1 ON, 2 unknown | `power`/`nav`/`payload on|off` |

`1000026` at boot; `1620017` after `6200 param1=1`; `1622010` once `6210 0` and
`6220 1` follow it (the firmware doc's example). Decode with `GFSTATUS // 1000000`,
`GFSTATUS // 100 % 10000` and `GFSTATUS % 100`.

### PWRSTAT

`PWRSTAT = 100*M + 10*B1 + B2`. `M` counts controllers whose last voltage frame
is under 2000 ms old and reads strictly above 20.00 V. Each battery digit is that
pack's transistor feedback from its 0x021 status frame:

| Digit | Meaning |
| --- | --- |
| 0 | no fresh usable status, and the last valid transistor status was not ON |
| 1 | fresh, transistors OFF (`0x10`) |
| 2 | last valid status was ON (`0x23`) but is at least 2000 ms old |
| 4 | fresh, transistors ON |
| 9 | fresh, but an unknown transistor combination, or battery traffic without a usable 0x021 |

What the sim models behind it:

- **Packs.** Both broadcast their status every 100 ms whether or not main power
  is on, because B100's StayAlive and `broadcastOn` keep them awake. They read
  `0x10` until told to switch on.
- **Controllers.** Four SiliXcon FALCONs, as on a G30. Both sim frames are quads,
  so the hybrid uses four too. Each reports the DC-link voltage. The sim assumes
  they run off that link, so they are silent below 10 V.
- **DC link.** On Griff30 it is charged through the B103 precharge, then held by
  the packs. It follows the packs' mean voltage, with an assumed 1 s time
  constant both ways. On the hybrid it is Freja's bus.
- **Power-up (Griff30).** `BatteryManager::StateMachine()` takes a 6200 request
  only when it is idle, so the latest request wins. A power-off sent during the
  precharge waits until the packs have switched on and the machine has settled.
  The steps:

  | After `6200 param1=1` | Board state | `PWRSTAT` |
  | --- | --- | --- |
  | 0 s | states 1-5: broadcast on, packs heard, checks | `11` |
  | ~0.4 s | state 10: B103 precharge command, link starts charging | |
  | ~1 s | controllers report > 20 V | `411` |
  | ~10.4 s | state 12: `prechargeDone()` (all controllers online), packs told to switch on | `444` |
  | ~13.4 s | idle again, ready for the next request | |

  `6200 param1=0` switches the packs off at once: `444` → `411` → `11` within
  about 1 s as the link bleeds down. If a controller is missing at the precharge
  check, the board takes its power-off path and the packs never switch:
  `inject mc-dropout`, then `power on`, reads `311` and then `11`.
- **Hybrid.** `batteryhandler()` empties B100's battery records on every pass
  once Freja is installed. So the hybrid's battery digits are always 0 and its
  `BATSER` is 0. `M` follows Freja's bus: `0` at rest, `400` about 3 s after
  power-on. The same empty records would make the board's hybrid
  `BATTERY_STATUS` all zeros, but the sim still publishes that from its pack
  model.

Not modelled: the checks in states 2-5 always pass, and a power-off while armed
is not refused (the board refuses it in state 99, and `hybridhandler` does the
same). The default packs, 80 % and 60 %, are 2.4 V apart. The board's 1.00 V
`maxVoltageDiff` check would refuse to power them on.

| Trigger | `PWRSTAT` on Griff30, from `444` |
| --- | --- |
| `inject bat-stale` | both packs stop sending 0x021 while 0x020 still arrives: `422` after 2 s (the firmware doc's example). With main power off it reads `99` instead |
| `inject bat-fault` | pack 2 reports `0x21`, neither ON nor OFF: `449` |
| `inject mc-dropout` | controller 4 stops reporting: `344` after 2 s |
| `power off` | `411`, then `11` |

`power` with no argument prints the digits, the power-up phase and the link
voltage.

### BATSER

`BATSER = ((serial1 & 0x0FFF) << 12) | (serial2 & 0x0FFF)`, so `1030`/`1031`
give `4219911`. Nothing in either repo gives a real pack serial. The sim uses the
firmware doc's own example, `--pack-serial 1030 1031`, so the value can be
checked against the doc. B100 reads serials at boot and then every 5 s
(`PollConnectedTime`). `pack <1|2> serial <n>` swaps in a different pack, and
`BATSER` goes out on the next 1 Hz check after B100 reads it. An unknown serial
is 0. Serials whose low 12 bits are equal collide, by design.

### Other coded values

| Field | Codes | Trigger |
| --- | --- | --- |
| `MVPARSETO` (verbose) | 1 = bytes arriving, nothing parsing | `inject parse-timeout` |
| `CLAWLDKG`/`CLAWSTAT` | see [Griff Claw](#griff-claw) | `claw ...`, `pd11 ...`, `inject claw-stale` |
| `PDINSTAT` (verbose) | `10*PD11 + PD12`, the physical pins | `pd11 high|low` |
| `U7ERR`/`U7RXSTA` (verbose) | HAL error / 32 READY, 34 BUSY_RX | `inject uart7-err` |
| `CANBO`, `CANEV`/`CANLEC` (verbose) | bus-off and last-error counters | `can-busoff` |

`GXVER` (verbose) is `1060300`, for v1.6.3+0.

The sim does not publish `ESC_TELEMETRY_*`. So the other nval-slimming change,
d42e386, has no counterpart here: it normalises SiliXcon motor and controller
temperatures to °C and moves `ESC_TELEMETRY_9_TO_12`/`13_TO_16` from 1 Hz to
2 Hz.

Any published field can also be pinned outright with `force <FIELD> <value>`, and
`clear all` returns everything to the plant.

## Griff Claw

The claw data comes from component 25, exactly as the real B100 sends it;
ArduPilot only routes it. What B100 knows and publishes is taken from
G135-B100-2022 v1.6.3 (`main`). The physical claw (how long it takes to move,
its own arm switch, load in kg x10) is taken from the claw MCU firmware,
`GRIFF-CLAW` `Core/Src/main.c` and `stm32f0xx_it.c`, and only where B100 does
not say. Where the two disagree, B100 wins.

### What goes on the wire

| Field | Type | Rate | Value |
| --- | --- | --- | --- |
| `CLAWSTAT` | NAMED_VALUE_FLOAT | 5 Hz | the claw's 16-bit status word as a float. **Bit 8 = actuator position: 1 open, 0 closed**, so `256.0` = open and `0.0` = closed. `-999` = stale |
| `CLAWLDKG` | NAMED_VALUE_FLOAT | 5 Hz | load in kg, one decimal (B100 divides the claw's kg x10 by 10). `-999` = stale |

Both fields are sent **only while B100 believes a claw is fitted**: the claw
announces payload type 1 on CAN. An aircraft with no claw never sends either
field. `CLAWSTAT` is always sent as a float, even without `--all-float`, as B100
does.

The other high-byte bits have names in `payload.hpp` (9 `actuator_command`,
10 `actuator_power`, 11 `armed_state`, 12 `rx_message_status`, ...), but their
polarity is unconfirmed, so they stay **0** unless you pass `--claw-status-bits`
or type `claw bits on`. With that on, the sim sets 9 = commanded open, 10 = motor
running, 11 = armed, 12 = 1. Treat these meanings as **provisional**: they come
from the claw firmware, whose own comments give two different bit maps. The low
byte is unknown and always 0. GGC uses bit 8 only.

### Lifecycle (B100 `payload.cpp`, `GA_mavlink.cpp`)

| Event | What the GCS sees |
| --- | --- |
| boot or `claw fit` | nothing for the announce delay (`--claw-announce`, 2 s), then both fields at 5 Hz |
| claw stops sending status (`inject claw-stale`) | last values for 5 s, then `-999`. The claw keeps announcing itself, so B100 never times it out and `-999` holds until status frames resume |
| `claw unplug` | last values for 5 s, then `-999`, then **nothing** once the payload timeout expires (200 s on the board; `--payload-timeout` / `claw timeout <s>` to shorten it) |
| `claw none` | nothing, immediately. This is what a board booted without a claw shows; it skips the 200 s wait |

### Commands and motion

`MAV_CMD 6220` to 1/25 sets the state: `param1=1` open, `param1=0` close, and
anything else gets `MAV_RESULT_DENIED`. It is ACKed **ACCEPTED as soon as B100
latches it**, even if the claw is absent, disarmed or never moves. GGC has to
watch bit 8 to know whether the claw actually moved. On the console,
`payload on|off` does the same latch without the ACK.

B100 keeps a commanded state (`payload.command[0]`) and re-sends it to the claw
every 100 ms. The claw keeps its actual position separately:

- A move takes the travel time (`--claw-travel`, default 3.2 s). The claw
  firmware cuts the motor after 16 ticks of its 200 ms timer, so 3.0-3.2 s.
  Bit 8 flips when the travel completes.
- Commanding the position the claw is already in does nothing.
- The claw ignores commands while it is moving. Because B100 keeps re-sending,
  a reversal sent mid-travel runs as soon as the first move finishes.
- **Disarmed** (`claw arm off`, the claw's own switch): 6220 is still ACKed
  ACCEPTED, but the claw does not move. Arming it again while open is latched
  makes it open, because B100 is still sending the command.
- At boot `command[0]` is 0, so B100 commands *close* from the start, even
  though `GFPLD` reads -1.

**PD11** (`pd11 high|low`) is a level input that also commands the claw. Only a
change counts, and the last change wins against 6220, so it moves the claw with
no GGC command. `PDINSTAT` (verbose set) shows the pin (`10` = PD11 high). PD11
does **not** change `GFPLD` or the payload trit of `GFSTATUS`: B100 writes those
only from 6220, so after a PD11 open they still show the last 6220 command.

`GFPLD` and the payload trit follow the latched command, never the position.

### Load

`claw load <kg>` sets the payload mass (default `--claw-load`, 12.4).
`claw attach`/`detach` put a payload in the jaws or take it out. A payload is
carried only while the claw is **closed**. Opening drops it, and the reading
falls to 0.0 within about a second. After a close the reading stays 0.0 until
you `claw attach` again. Small sine noise is added while loaded. The reading is
never negative and always has one decimal. Try `claw load 7.5` (GGC shows
`07.5 kg`) and `claw load 99.9` (the top of GGC's `xx.x kg` field).

`force CLAWSTAT <v>` / `force CLAWLDKG <v>` still pin a value. A pinned claw field
is published even when no claw is fitted, because it is an explicit override.

### `scenario claw`

One command walks GGC through every claw state, narrating what GGC should show
at each step. The payload timeout is set to 15 s for the run and restored at the
end:

| t (s) | Step | Wire |
| --- | --- | --- |
| 0 | no claw | no CLAW fields |
| 4 | fitted, closed on 12.4 kg | from ~6 s: `CLAWSTAT 0`, `CLAWLDKG 12.4` |
| 10 | open command | `256` at ~13.4 s, load falls to `0.0` |
| 16 | close command | `0` at ~19.4 s, load stays `0.0` |
| 21 | 7.5 kg payload attached | `CLAWLDKG 7.5` |
| 24 | PD11 high (uncommanded open) | `PDINSTAT 10` (verbose), `256` at ~27.4 s, `GFPLD` stays 0 |
| 29 | PD11 low (uncommanded close) | `0` at ~32.4 s |
| 34-35 | disarmed, then open command | bit 8 never flips; GGC should say "did not open" after 5 s |
| 44 | `claw-stale` for 9 s | `-999` from ~49 s to 53 s |
| 56 | unplugged | `-999` from ~61 s, fields stop at ~71 s |

Sniffed straight off the sim (Griff30, `--verbose-nval` so that `PDINSTAT`
shows), with a stand-in Cube sending heartbeats. ArduPilot only routes these
fields, so SITL would add latency and nothing else:

     6.17  CLAWLDKG=12.4  CLAWSTAT=0.0 (bit8=0 CLOSED)
    13.61  CLAWSTAT=256.0 (bit8=1 OPEN)    15.25 CLAWLDKG=0.0
    19.59  CLAWSTAT=0.0   (bit8=0 CLOSED)
    24.74  PDINSTAT=10    27.63 CLAWSTAT=256.0 (GFSTATUS stays 1000024)
    29.90  PDINSTAT=0     32.59 CLAWSTAT=0.0
    35.08  GFSTATUS=1000025 (no CLAWSTAT change: disarmed)
    49.10  CLAWSTAT=-999  CLAWLDKG=-999    53.24 back to 0.0
    61.08  CLAWSTAT=-999  CLAWLDKG=-999    70.99 last CLAW field

`GFSTATUS` keeps a `CCCC` of 0 throughout, because the scenario's `payload`
lines are console commands, not a 6220 over MAVLink.

## Nav lights

Nav lights send **no confirmation**, and the sim models exactly that. From
G135-B100-2022 v1.6.3 (`handle_command_navLigthsOnOff`, `b103.cpp`):

- `MAV_CMD 6210` to 1/25 sets the state: `param1=1` on, `param1=0` off, and
  anything else gets DENIED. ACCEPTED only means B100 latched the request.
- B100 sets or clears outputs 5 and 6 on B103 board 1 (CAN `0xC1`) and sends
  that **once**. It never repeats it and never reads anything back. B103's
  status frames don't include its outputs.
- The GCS sees only the latched command: `GFNAV` (verbose set) and the NAV trit
  of `GFSTATUS`. Neither says whether the lamps are lit.

So if board 1 misses that one frame, the lamps stay as they were while `GFNAV`
reads 1, and nothing on the link reveals it. A fresh command is the only fix.

The sim tracks the real lamp state, which the GCS cannot see, and shows it on
the console only. Nothing new goes on the wire.

| Trigger | Effect |
| --- | --- |
| `nav on|off` | as if 6210 arrived; the lamps follow if board 1 hears the frame |
| `nav` | print the command vs the actual lamps, flagging a mismatch |
| `b103 offline|online` | board 1 off/on CAN; while offline, nav frames are lost |
| `inject nav-frame-lost [s]` | lose nav frames for a while with board 1 still online |

`status` and the `-v` log (Griff30 line: `lamps=`) show the actual lamps too.
`scenario nav` walks through on, off, a lost frame while board 1 is offline, its
return with the lamps still off, and the off/on that fixes it.

A GGC lights indicator driven by `GFNAV` is showing the *request*, not the
lights. Treat it that way in the UI.

## Scenarios

`scenario <name>` plays a timeline with narration, for repeatable demos:

`nominal`, `gen-loss`, `transient`, `latch`, `reserve-low`, `priority`,
`invalid`, `freja-bridge`, `op-unavail`, `stale-link`, `all-states`,
`b100-faults`, `claw`, `nav`.

`freja-bridge` walks the `TUNNEL` bridge state through 1 → 0 → 2 and then through
the rejected-frame path, dumping the payloads at each step. `op-unavail` shows
fields going unavailable rather than reading zero. `b100-faults` ends by taking
each `PWRSTAT` digit away in turn: `422`, `449`, then `344` on Griff30.

They are scriptable too — stdin is read line by line:

    echo "scenario gen-loss" | python3 Tools/autotest/griff_b100_sim.py -v
    python3 Tools/autotest/griff_b100_sim.py --script "scenario all-states"
