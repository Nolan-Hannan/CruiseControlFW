# CruiseControlFW CAN processing

Firmware and protocol status as of November 24, 2026. This is the reference for the current decoders and the remaining bench checks. Byte and bit indices are zero based. DLC is the payload length used by the decoder. LE means little-endian and BE means big-endian.

**Confirmed** identifies what the protocol source, capture, or firmware configuration establishes. **Assumed / inferred** identifies a proposed setting or interpretation used by the implementation. **TODO** identifies a fact still needed and why it matters. A documented format and a successful host test do not establish the configuration of an installed device.

## Verification priorities, in order

| Priority | Verify | Why | Source to obtain |
| --- | --- | --- | --- |
| **1** | **Actual LV CAN bit rate.** Confirm that the Orion BMS and all three Elmar MPPTs operate at **500 kbit/s**. | A bit rate mismatch prevents reception regardless of whether the decoders are correct. | Existing working CAN configuration, active Orion battery profile, or MPPT purchase specifications. |
| **2** | **Wheel circumference and drivetrain gear ratio.** Obtain effective rolling circumference in meters and motor revolutions per wheel revolution. | Both manual cruise control and power optimization need accurate speed in m/s from motor RPM. | Mechanical team or drivetrain specifications. |
| **3** | **Actual MPPT CAN identifiers.** Verify that the three installed trackers send the output voltage/current frames used to calculate power on `0x601`, `0x611`, and `0x621`. | Incorrect IDs prevent reception or associate power with the wrong tracker. | Rotary switch settings, existing telemetry firmware, or a working CAN capture. |
| **4** | **BMS fault mapping and SOC validity conditions.** Confirm the current sensor fault mask, failsafe field mapping, DTC field widths, and conditions that invalidate SOC. | An incorrect SOC reading directly affects the optimizer’s battery power budget. | Active Orion profile and manufacturer fault documentation. |
| **5** | **Actual BMS and MPPT broadcast periods.** Resolve `104 ms` in the BMS DBC versus approximately `48 ms` in the capture, and measure MPPT output and status periods. | Each required measurement must arrive often enough for the `1,000 ms` freshness limit. Actual traffic also determines queue and scheduling needs. | BMS configuration, MPPT documentation, or timestamped captures with known units. |

## Receive path and freshness

The STM32 configuration sets **CAN1 / LV to 500 kbit/s** and **CAN2 / HV to 250 kbit/s**. Both use the 32 MHz APB1 clock and 16 time quanta per bit, with prescalers of 4 and 8 respectively. These are local controller settings. The `576,000` baud in `canreader 1.py` is the serial adapter rate, and the text capture does not preserve physical CAN bit timing. [CubeMX configuration](CruiseControlFW.ioc)

1. Startup derives exact hardware filters from the route table using bus, numerical ID, and standard or extended format. Data frames only are admitted. The filter split allows 15 LV and 13 HV entries. The DCDC, PiBoard, BMS, and three fully configured MPPTs use all 15 LV entries.
2. The RX interrupt reads at most three frames per invocation and queues them per bus. Each 32-entry software ring holds up to 31 pending frames. `rxTimeMs` is the monotonic firmware tick sampled when the receive interrupt queues the frame. It is a firmware receive timestamp.
3. The main loop consumes at most five frames total per pass through `can_dispatch_process()` and alternates buses when both have traffic. Device handlers decode the payload. `sys_canPending()` and `sys_canDropped()` expose software queue occupancy and drops.
4. Accepted measurements use `vehicle_data_update()`. A `data_point_t` stores the value, source health, receive timestamp, and age limit. Malformed or faulted readings can mark a source unhealthy while retaining its last value and timestamp. A healthy sample becomes stale when unsigned `now_ms - last_updated_ms` exceeds its limit. This works across tick rollover. After draining, the loop checks MPPT status expiry and derives auxiliary power before calling the optimizer.

[Route table and loop](Core/Src/main.c) · [CAN driver](Core/Src/SysLib/sys_can.c) · [Dispatcher](Core/Src/can_dispatch.c) · [Vehicle data](Core/Inc/vehicle_data.h)

| Data | Maximum age | Consumer behavior |
| --- | --- | --- |
| Motor RPM and derived vehicle speed | 100 ms | Cruise requires fresh speed and its GPIO interlocks. |
| Pack SOC | 1,000 ms | `0–100%` is a valid measurement. POWER_OPT requires fresh SOC strictly above `10%`. Losing eligibility exits POWER_OPT and clears the optimizer target. Manual cruise remains available subject to its own conditions. |
| MPPT output power | 1,000 ms per tracker | All three powers must be fresh. Each tracker also needs recent healthy status. |
| Auxiliary power | 1,000 ms | Age is measured from the older of converter current and BMS voltage. |
| Wind speed | 1,000 ms | Expected as signed longitudinal true wind in m/s, with headwind positive. |
| GPS UTC sync | **TODO** | Confirm the timeout so the optimizer stops trusting the clock when syncs cease. The PiBoard decoder requires a nonzero configured timeout before it can publish a clock anchor. |

The optimizer also requires fresh road grade from the onboard IMU and a planned SOC entry for the current UTC time. Its calculation runs on a 10-second interval. The age limits above are separate from both that interval and the broadcast periods. [Optimizer](Core/Src/PowerOptimization/po_optimizer.c) · [Wall clock](Core/Src/SysLib/sys_time.c)

## Kelly motor controller

**Confirmed by the protocol.** CAN 2.0B with J1939-style extended 29-bit IDs, 250 kbit/s, and a 50 ms period for each broadcast. The project routes both on HV. The full numerical IDs are retained. [Kelly KLS Broadcast CAN Protocol 1.1](https://media.kellycontroller.com/new/Sinusoidal-Wave-Controller-KLS-D-8080I-8080IPS-Broadcast-CAN-Protocol.pdf)

| ID | Bytes | Signal | Decode and range |
| --- | --- | --- | --- |
| `0x0CF11E05` | 0–1 | Mechanical speed | LE 16-bit, 1 RPM/count, zero offset, 0–6,000 RPM |
| | 2–3 | Motor current | LE 16-bit, 0.1 A/count, zero offset, 0–400 A |
| | 4–5 | Battery voltage | LE 16-bit, 0.1 V/count, zero offset, 0–180 V |
| | 6–7 | Raw fault flags | LE 16-bit mask |
| `0x0CF11F05` | 0 | Throttle voltage | 0–255 maps to 0–5 V; firmware uses `raw × 5/255` |
| | 1 | Controller temperature | `raw − 40` °C |
| | 2 | Motor temperature | Firmware uses `raw − 30` °C provisionally |
| | 3, 6–7 | Reserved | Ignored |
| | 4 | Direction | Bits 0–1 commanded, bits 2–3 feedback. `0` neutral/stationary, `1` forward, `2` reverse, `3` reserved. |
| | 5 | Switch states | Bits 0–7 are Hall A, Hall B, Hall C, brake, reverse, forward, foot, and boost. |

The fault word uses conventional mask values. The firmware keeps the full word for diagnostics and masks off the four reserved bits when deciding whether to reject measurements. A documented fault or invalid measurement frame invalidates speed for the pass even if a good frame follows in the same batch. Direction and switch states are diagnostics. The GPIO interlocks govern cruise engagement. [Motor decoder](Core/Src/motor_can.c)

| Mask | Meaning | Mask | Meaning |
| --- | --- | --- | --- |
| `0x0001` | Identification error | `0x0100` | Reserved |
| `0x0002` | Overvoltage | `0x0200` | Internal reset |
| `0x0004` | Undervoltage | `0x0400` | Hall throttle circuit fault |
| `0x0008` | Reserved | `0x0800` | Angle sensor error |
| `0x0010` | Motor stall | `0x1000` | Reserved |
| `0x0020` | Internal voltage fault | `0x2000` | Reserved |
| `0x0040` | Controller overheating | `0x4000` | Motor overheating |
| `0x0080` | Power-up throttle error | `0x8000` | Hall galvanometer sensor fault on KLS-8080I |

**Assumed / inferred.** The byte layouts imply DLC 8 and unsigned raw numerical fields. Throttle interpolation is inferred from its endpoints. The motor temperature table gives byte 2 and a 30 °C offset, while the formula refers to controller temperature. RPM provides a magnitude, with direction sent separately. No application checksum or invalid RPM sentinel is documented.

| TODO | Why and where to verify |
| --- | --- |
| Measure rolling circumference and motor-to-wheel ratio. | `speed_mps = rpm × circumference_m / (60 × motor_revolutions_per_wheel_revolution)`. The firmware values in `main.c` are zero until confirmed, so RPM can be reported and vehicle speed stays invalid. Obtain the values from the mechanical team and compare decoded speed against a reference. |
| Confirm installed model, firmware, and live messages. | Neither broadcast occurs in the July 12 capture. Check the installed controller and take an HV capture to validate the assumed payload representation and cadence. |
| Confirm current meaning and regen encoding. | Phase current and battery-side current are different measurements. Motor current and battery voltage are kept as telemetry; battery power requires a verified current definition and sign. Use the controller documentation or a measured comparison. |
| Confirm temperature formula, switch polarity, and fault/sentinel behavior. | The apparent formula typo and unspecified polarity limit interpretation of the status bytes. Documented fault bits and physical ranges currently guard speed. Check the installed firmware’s documentation and bench behavior before relying on additional validity rules. |

## Orion BMS 2

**Confirmed by the project DBC.** Standard 11-bit data frames, DLC 8, unsigned Motorola/BE fields. The project routes BMS on LV. The active definition used here is `Orion_CANBUS 2(1).dbc`, available locally as `Orion_CANBUS 2.dbc`. Use `0x003` for SOC. Older team definitions that place SOC at `0x380` describe a different mapping. The product has configurable CAN interfaces. [Orion BMS 2 operational manual](https://www.orionbms.com/manuals/pdf/orionbms2_operational_manual.pdf)

| ID | Bytes | Signal | Format and scaling |
| --- | --- | --- | --- |
| `0x003` | 0–1 | Instantaneous pack voltage | `u16 BE × 0.1 + 1` V |
| | 2–3 | Open pack voltage | `u16 BE × 0.1` V |
| | 4–5 | Pack SOC | `u16 BE × 0.5` percentage points, zero offset |
| | 6–7 | Input supply voltage | `u16 BE × 0.1` V |
| `0x002` | 0–1 | Pack charge current limit | `u16 BE × 1` A |
| | 2–3 | Pack discharge current limit | `u16 BE × 1` A |
| | 4–5 | Pack current | `u16 BE × 0.1` A as declared by the DBC; diagnostic only |
| | 6–7 | Pack resistance | `u16 BE × 0.001` Ω |
| `0x001` | 0–1 | Relay state | `u16 BE` raw mask |
| | 2–3 | Current limits status | `u16 BE` raw mask |
| | 4 | Failsafe statuses | `u8` raw mask |
| | 5 | DTC flags 1 | `u8` raw mask |
| | 6–7 | DTC flags 2 | `u16 BE` raw mask |

The SOC decoder accepts raw `0–200` inclusive, marks out-of-range samples unhealthy without refreshing their timestamps, and keeps volts and SOC as separate readings. There is no SOC counter or application checksum in `0x003`. The capture payload `04 34 04 33 00 BF 00 6E` gives raw `191` and `95.5%` SOC. All 677 captured `0x003` frames produced that value in the host replay. It is a consistency check for the DBC, with live accuracy still open. [BMS decoder](Core/Src/bms_can.c) · [Replay test](Tests/test_bms_can.c)

**Assumed / inferred.** Expect the active Orion LV interface to run at 500 kbit/s. The DBC lists 104 ms for IDs `0x001–0x007`. The SOC capture has a median interval of 48 timestamp ticks, about 48 ms if those ticks are milliseconds.

The following DBC messages are defined and currently filtered out. All have DLC 8. Multibyte fields are unsigned BE except for the explicitly packed balancing bit.

| ID | Documented payload | DBC period / capture |
| --- | --- | --- |
| `0x004` | Bytes 0–5 are high temperature, high thermistor ID, low temperature, low thermistor ID, average temperature, and fan speed. Each occupies one byte; bytes 6–7 are blank. | 104 ms / about 48 ms |
| `0x005` | Bytes 0–1 average cell voltage (`0.0001 V/count`), 2–3 average cell resistance (`0.01 mΩ/count`), 4–5 average open-cell voltage (`0.0001 V/count`), 6–7 blank. | 104 ms / about 48 ms |
| `0x006` | Bytes 0–1 low cell voltage, 2–3 low cell ID, 4–5 high cell voltage, 6–7 high cell ID. Voltages are `0.0001 V/count`. | 104 ms / about 48 ms |
| `0x007` | Same field widths as `0x006` for low and high cell resistance and IDs. Resistances are `0.01 mΩ/count`. | 104 ms / about 48 ms |
| `0x00A` | Byte 0 rolling counter, byte 1 pack health (%), bytes 2–3 capacity (`0.1 Ah/count`), 4–5 populated cells, 6–7 blank. | 1,000 ms / absent |
| `0x00B` | Same field widths as `0x006` for low and high open-cell voltages and IDs, `0.0001 V/count`. | 1,000 ms / absent |
| `0x036` | Byte 0 cell ID, bytes 1–2 cell voltage, lower 15 bits of bytes 3–4 resistance (`0.01 mΩ/count`), byte 3 bit 7 balancing, bytes 5–6 open-cell voltage, byte 7 checksum. Both voltages are `0.0001 V/count`. Checksum is `(0x36 + 8 + sum(bytes 0–6)) & 0xFF`. | 4 ms / approximately 4 ms |

**Fault mapping.** Manufacturer documentation describes logical failsafe masks `0x01` voltage, `0x02` current, `0x04` relay, `0x08` balancing, `0x10` charge interlock, `0x20` thermistor table, and `0x40` input supply, with `0x80` reserved. This only describes the low part of the logical parameter. The profile must establish what was packed into byte 4. Higher failsafe flags and DTC Status 1’s `0x0400` abnormal SOC flag cannot fit directly in the DBC’s one-byte fields. The current code preserves the raw masks and does not derive SOC validity from them. [Orion failsafe definitions](https://www.orionbms.com/manuals/utility_o2/bms_param_failsafe_statuses.html) · [Orion DTC Status 1](https://www.orionbms.com/manuals/utility_o2/bms_param_dtc_status_1.html)

| TODO | Why and where to verify |
| --- | --- |
| Identify CAN interface 1 or 2 on LV, its bitrate, and actual periods. | The two interfaces can be configured independently, and capture text cannot establish wire bitrate. Use the active profile and a capture with a known timebase to resolve the 104 ms versus 48 ms discrepancy. |
| Map current sensor faults, failsafes, and DTC field widths to the active CAN payload. | The Orion manual says a current sensor fault makes SOC unreliable. Some nonzero status bits, such as balancing, describe normal operation. Compare the active profile with the manufacturer fault documentation before choosing which conditions invalidate SOC. |
| Check SOC sentinel/validity rules and compare to the BMS utility. | The current `0–100%` rule is a physical range check. A plausible number can still be invalid. Capture SOC and the live utility reading together. |
| Verify instantaneous voltage offset and pack current sign encoding. | The DBC’s `+1 V` offset is preserved, and the pack voltage is a candidate DCDC input voltage. The manual describes charging with negative current, while this DBC declares the raw field unsigned. Verify both before using them in power calculations. |

Negative temperature encoding, fan speed units, and the capacity frame’s rolling-counter behavior are open diagnostics questions. They are outside the decoded SOC path.

## Elmar Solar Race MPPTs

**Confirmed by the datasheet and project specification.** Three trackers on LV CAN. The default general identifier is `0x600` and the base address is `general_id + rotary_position × 0x10`. The ID is base plus the message offset. The general device ID uses bits 10–8, rotary position uses bits 7–4, and message offset uses bits 3–0. Factory bit rate options are 125, 250, 500, and 1,000 kbit/s, with 125 kbit/s listed as the default. [Elmar Race datasheet, sections 8.2–8.5](https://docs.prohelion.com/Solar_Charge_Controllers/pdfs/Elmar%20Solar%20MPPT%20Race%202021.pdf)

**Assumed / inferred for the installed units.** The project screenshot and published DBC support standard 11-bit IDs, DLC 8, signed IEEE 754 float32 in LE order, scale 1 and offset 0. The proposed base IDs assume the default general ID and rotary positions 0, 1, and 2. No expected output ID occurs in the July 12 capture. [Published Elmar DBC](https://docs.prohelion.com/Solar_Charge_Controllers/DBC.html)

| Tracker | Proposed base / input frame | Proposed output frame | Proposed status frame | Power destination |
| --- | --- | --- | --- | --- |
| MPPT 1 | `0x600` | `0x601` | `0x605` | `mppt1_power` |
| MPPT 2 | `0x610` | `0x611` | `0x615` | `mppt2_power` |
| MPPT 3 | `0x620` | `0x621` | `0x625` | `mppt3_power` |

| Offset | Bytes 0–3 | Bytes 4–7 | Firmware |
| --- | --- | --- | --- |
| `+0x0` | Input voltage (V) | Input current (A) | Decoded |
| `+0x1` | Output voltage (V) | Output current (A) | Decoded; supplies power calculation |
| `+0x2` | MOSFET temperature (°C) | Controller temperature (°C) | Filtered out |
| `+0x3` | Nominal 12 V internal supply (V) | Nominal 3 V internal supply (V) | Filtered out |
| `+0x4` | Maximum output voltage (V) | Maximum input current (A) | Filtered out |
| `+0x5` | Status bytes 0–3 | Status bytes 4–7 | Mode, error and limit masks decoded |
| `+0x6` | Battery-side output voltage (V) | Power connector temperature (°C) | Filtered out |

Except for `+0x5`, each payload contains two 4-byte FLOATs. Status bytes 0–2 are CAN RX error, TX error, and TX overflow counters. Byte 3 holds error flags, byte 4 limit flags, byte 5 mode (`0` standby, `1` on), byte 6 reserved, and byte 7 a test counter described as advancing once a second. The test counter does not establish the message period. The datasheet labels bit 7 as the LSB, so use the numerical masks below.

| Mask | Error byte | Limit byte |
| --- | --- | --- |
| `0x01` | Low array power | Minimum input current |
| `0x02` | MOSFET overheating | Maximum input current |
| `0x04` | Battery low | Maximum output voltage |
| `0x08` | Battery full | MOSFET temperature |
| `0x10` | 12 V undervoltage | Minimum duty cycle |
| `0x20` | Reserved | Maximum duty cycle |
| `0x40` | Hardware overcurrent | Local MPPT |
| `0x80` | Hardware overvoltage | Global MPPT |

**Firmware policy.** The float decoder assembles bits and copies them into a float, rejects nonfinite values and negative voltage, and keeps each tracker’s samples and status separate. `P_solar = V_out × I_out` uses current normalized to positive output into the pack. Publication requires an ON status with a zero error byte no older than 1,000 ms at the output sample, a verified sign, and a finite nonnegative result. Limit flags are diagnostic. A status fault or timeout requires a new output sample after healthy status returns. Total solar power is the sum of all three fresh tracker readings. The base IDs in `main.c` are currently unconfigured, and `MPPT_CAN_OUTPUT_CURRENT_SIGN` defaults to `0`, which disables power publication. [MPPT decoder](Core/Src/mppt_can.c) · [Route configuration](Core/Src/main.c)

| TODO | Why and where to verify |
| --- | --- |
| Verify bit rate, general ID, rotary positions, and each actual frame ID. | The factory defaults and screenshot describe possibilities. Check the purchase specifications, rotary switches, and working telemetry or LV capture before enabling routes. |
| Validate wire format, float byte order, current sign, and finite invalid codes. | A plausible decoded float could have the wrong magnitude or sign. Compare CAN output against known tracker voltage and current under load, then select `+1` or `-1` for the verified output current sign. |
| Measure each input, output, and status period and confirm status validity rules. | The firmware currently blocks power on **any** nonzero error byte and on standby. Low sunlight, normal battery conditions, and operating limits need separate verification to determine when power remains usable. Use timed captures and manufacturer guidance before refining that policy. |

## DCDC converter

**Confirmed by the project specification.** CAN ID `0x300`, frame index in byte 0, and signed 16-bit BE current in mA. Multiply raw current by `0.001` to obtain amps. The Frame 0 alarm byte calls the existing error path when any bit is set.

| Frame index | Byte 0 | Bytes 1–2 | Bytes 3–4 | Bytes 5–6 | Byte 7 |
| --- | --- | --- | --- | --- | --- |
| `0` | Index | Input current | CAN current | Load 1 current | Raw alarm mask |
| `1` | Index | Load 2 current (inferred) | Load 3 current (inferred) | Load 4 current (inferred) | Unknown |

**Assumed / inferred.** Standard LV frame at 500 kbit/s, DLC 8, two’s-complement current representation, and zero offset. Frame 1 offsets follow the proposed pattern from Frame 0. The DCDC ID was absent in the July capture. The decoder rejects unsupported indices, tracks each frame’s currents separately, preserves raw alarms, and invalidates Frame 0 currents and auxiliary power on alarm. Frame 1 is gated separately.

**Auxiliary power.** The DCDC frames provide current only. The available voltage candidate is `bms.pack_inst_voltage`. If verified at the converter input, `aux_power = V_input × I_input`, with the configured sign normalizing input draw. The result takes the older of the two timestamps. Either stale source makes the result stale. Output-load currents are separate diagnostics. An output-side estimate of battery draw would require the actual load voltages and converter efficiency. Frame 1 and auxiliary power are disabled in `dcdc_config` pending verification. [DCDC decoder](Core/Src/dcdc_can.c) · [Configuration](Core/Src/main.c)

| TODO | Why and where to verify |
| --- | --- |
| Confirm device model, transport, DLC, both periods, Frame 1 offsets, and byte 7. | The screenshot omits wire details and the capture does not contain `0x300`. Obtain the DCDC specification or capture both indices on the installed converter. |
| Verify voltages, total input current, sign, offset, and electrical measurement point. | Multiplication is valid when voltage and current refer to the same point and represent total auxiliary draw. Confirm the electrical architecture and compare against measured input power before enabling the BMS voltage path. |
| Map alarm bits and invalid codes, including which readings are affected. | The present policy blocks Frame 0 and power on any alarm. The effect on Frame 1 is unknown. Use the converter’s fault documentation or controlled bench cases to define validity. |

## PiBoard GPS

**Proposed.** CAN ID `0x301`, standard 11-bit LV at 500 kbit/s, DLC 8, with binary date/time fields and one byte for fix status. The prior capture contains no `0x301`. The implemented route stays gated by `piboard_config.gps.verified`.

| Bytes | Signal | Proposed representation |
| --- | --- | --- |
| 0–1 | Year | Full calendar year, `uint16_t`; byte order configurable |
| 2 | Month | `uint8_t`, 1–12 |
| 3 | Day | `uint8_t`, validated against the month and leap year |
| 4 | Hour | `uint8_t`, 0–23 |
| 5 | Minute | `uint8_t`, 0–59 |
| 6 | Second | `uint8_t`, 0–59 in the existing calendar helper |
| 7 | Fix flag | `uint8_t`, exact valid code configurable |

**Confirmed firmware behavior.** GPS time feeds `sys_wallClockSet()` and stores no position or speed fields in `vehicle_data`. The calendar helper accepts years 2000–2099 and checks date/time before writing a UTC anchor. Malformed frames, invalid dates, and missing fix mark the clock unhealthy while retaining the last anchor. Valid synchronization uses the monotonic `rxTimeMs`; subsequent CAN freshness checks still use the monotonic clock. [PiBoard decoder](Core/Src/piboard_can.c) · [Wall clock](Core/Src/SysLib/sys_time.c)

| TODO | Why and where to verify |
| --- | --- |
| Confirm route, year byte order, binary layout, fix code, and UTC. | Unverified time or an invalid fix can select the wrong planned SOC. Verify against PiBoard sender code or a capture with a known UTC reference, including fix loss and reacquisition. |
| Confirm period, sync timeout, leap-second behavior, and timestamp latency. | The clock must expire appropriately when updates stop. The current helper rejects second `60`; the wire representation and source policy need confirmation. Compare PiBoard output against timed GPS examples. |

## PiBoard wind

**Proposed.** CAN ID `0x302`, standard 11-bit LV at 500 kbit/s. The first four bytes are provisionally a wind float. Byte 4 is an inferred fault byte, and bytes 5–7 may be unused if DLC is 8. The decoder supports a configurable DLC, one fault byte after the float, its exact healthy code, and either byte order. The prior capture contains no `0x302`.

**Assumed / inferred.** The decoder supports IEEE 754 binary32 only. Sender units, scale, and offset are unverified. The configured conversion must yield signed longitudinal true wind in m/s with headwind positive. A negative result can represent tailwind. The optimizer computes relative air speed as vehicle speed plus this wind component. Apparent wind or unsigned wind magnitude would require a different conversion.

**Confirmed firmware behavior.** With a verified profile, the decoder checks frame length and the fault byte, assembles the float with `memcpy`, rejects nonfinite raw and converted results, and publishes `wind_speed` with the reception timestamp. Invalid frames leave the prior timestamp and mark the point unhealthy. The age limit is 1,000 ms. `piboard_config.wind.verified` is currently false. [Wind decoder](Core/Src/piboard_can.c) · [Optimizer wind model](Core/Src/PowerOptimization/po_optimizer.c)

| TODO | Why and where to verify |
| --- | --- |
| Confirm transport, DLC, float encoding and order, fault location/code, and invalid sentinels. | Wrong layout or fault handling can make arbitrary bytes look like a valid wind measurement. Use PiBoard sender code and captures with known good and faulted samples. |
| Confirm units, scale, offset, range, direction reference, and true/apparent wind. | The wrong sign or measuring point changes the predicted drag and power. Compare against known headwind and tailwind conditions before enabling the conversion. |
| Measure transmission period and recovery after faults. | Valid samples need to arrive often enough to meet the 1,000 ms age limit without overwhelming the queue. Use a timed capture with sensor disconnect and recovery. |

## Verification performed

- Host tests exercised bus/ID/format matching, bounded dispatch, byte order, scaling, fault and malformed-frame handling, invalid-to-valid recovery, age boundaries, and tick rollover. MPPT tests used independent tracker timestamps. PiBoard and DCDC tests enabled synthetic verified settings for the otherwise gated paths.
- The July 12, 2026 capture replay decoded 677 SOC frames as 95.5% and excluded 8,103 `0x036` cell frames with simulated hardware filters. The host filter test exercised the full LV filter allocation and an HV filter together. This verifies firmware behavior under the host model.
- The STM32F412 sources compiled and linked with the ARM GCC toolchain and the existing unused controller `output` warning. The retained IAR project lists the new sources. The generated `Debug` makefiles still need regeneration for the current layout.
- On-vehicle reception, installed-device configuration, queue timing under live traffic, and physical measurement comparisons remain bench work. No hardware validation was performed in this session.

[Host tests](Tests/) · [IAR project](EWARM/CruiseControlFW.ewp)
