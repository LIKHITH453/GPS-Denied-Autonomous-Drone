# Preflight Checklist — GPS-Denied Drone Navigation

> Run through every item before every flight. If any check fails, DO NOT ARM.

---

## Hardware

- [ ] **LiPo battery** charged, voltage >= 11.4V (3S) or 15.2V (4S)
- [ ] **Battery** securely mounted, power module connected to Pixhawk POWER port
- [ ] **SD card** inserted in Pixhawk (required for logs, params, and pre-arm check)
- [ ] **Propellers** installed correctly, no cracks, all nuts tight
- [ ] **UWB anchors**: all 4 powered via battery or USB, placed at field corners in line of sight
- [ ] **UWB tag** (BU03) connected to Pi via USB, green LED flashing
- [ ] **RPLIDAR C1** connected to Pi via USB, motor spins freely (blow gently to verify)
- [ ] **Holybro H-Flow** connected to Pixhawk CAN1, green STATUS LED solid
- [ ] **CAN termination**: 120-ohm resistor on H-Flow CAN connector (H-Flow has no internal termination)
- [ ] **RadioMaster** RC transmitter bound to receiver, RSSI >= 70%, all switches in default positions
- [ ] **Pi 5** powered via dedicated BEC (not Pixhawk AUX/5V rail)
- [ ] **All connectors** secure: USB, CAN, UART, servo, power

---

## Pixhawk Parameters

Verify every param in Mission Planner > Full Parameter List before first flight of the day.

### Navigation Source
| Param | Value | Purpose |
|---|---|---|
| `GPS_TYPE` | 0 | GPS disabled |
| `EK3_SRC1_POSXY` | 6 | Position from ExternalNav (UWB via Pi) |
| `EK3_SRC1_VELXY` | 5 | Velocity from OpticalFlow (H-Flow) |
| `EK3_SRC1_POSZ` | 2 | Altitude from Rangefinder (H-Flow ToF) |
| `EK3_SRC_OPTIONS` | 0 | Default fusion options |

### CAN / H-Flow
| Param | Value | Purpose |
|---|---|---|
| `CAN_P1_DRIVER` | 1 | CAN1 enabled |
| `CAN_D1_PROTOCOL` | 1 | DroneCAN protocol |
| `FLOW_TYPE` | 6 | Holybro H-Flow DroneCAN |
| `RNGFND1_TYPE` | 24 | H-Flow rangefinder (ToF) |

### Serial / Telemetry (TELEM2 → Pi)
| Param | Value | Purpose |
|---|---|---|
| `SERIAL2_PROTOCOL` | 2 | MAVLink2 on TELEM2 |
| `SERIAL2_BAUD` | 921 | 921600 baud |

### Stream Rates (TELEM2)
| Param | Value | Purpose |
|---|---|---|
| `SR2_EXT_STAT` | 5 | SYS_STATUS (battery) at 5 Hz |
| `SR2_EXTRA3` | 5 | OPTICAL_FLOW at 5 Hz |
| `SR2_POSITION` | 5 | GLOBAL_POSITION_INT, LOCAL_POSITION_NED at 5 Hz |
| `SR2_ATTITUDE` | 10 | ATTITUDE at 10 Hz |
| `SR2_EXTRA1` | 5 | AHRS2, attitude quaternions |

### Arming Checks
| Param | Value | Purpose |
|---|---|---|
| `ARMING_CHECK` | 1 | Enable all pre-arm checks (disable with 0 only for testing) |
| `BRD_SAFETYENABLE` | 0 | Disable safety switch if using push-button arming |

---

## Software

- [ ] **Pi booted**, accessible via SSH (`ssh aero_uvce@10.194.70.198`)
- [ ] **Virtual env activated**: `source ~/drone_nav/venv/bin/activate`
- [ ] **Code deployed**: `~/drone_nav/` has latest files (run `rsync` or `scp` from laptop)
- [ ] `python main.py` starts without errors
- [ ] **LiDAR port**: `/dev/ttyUSB0` exists and is readable (`ls -l /dev/ttyUSB*`)
- [ ] **UWB port**: `/dev/ttyACM0` exists and is readable (`ls -l /dev/ttyACM*`)
- [ ] **Pixhawk port**: `/dev/ttyAMA0` exists (`ls -l /dev/ttyAMA*`)
- [ ] **Serial permissions**: user `aero_uvce` in `dialout` group (`groups aero_uvce`)

---

## Sensor Verification

With `python main.py` running, verify via web dashboard at `http://10.194.70.198:5000`:

- [ ] **Pixhawk**: STATUS dot green — heartbeat confirmed
- [ ] **LiDAR**: STATUS dot green — scan points visible in polar plot
- [ ] **UWB**: STATUS dot green — position (x, y) updating > 1 Hz
- [ ] **Optical Flow**: STATUS dot green — `opt_qua` >= 50 from H-Flow
- [ ] **Battery**: remaining % and voltage match expected values
- [ ] **Flight mode**: displays current mode (should be STABILIZE or GUIDED)
- [ ] **Heading**: changes when drone yawed manually

### LiDAR Specific Check
- [ ] Motor spins: `echo "test" > /dev/ttyUSB0` should make a faint whirring sound (the C1 spins at power)
- [ ] Scan data arriving: polar plot shows points in a circle pattern
- [ ] Obstacle detection: holding hand 1m in front shows red points in polar plot

### UWB Specific Check
- [ ] All 4 anchors show up in BU03 status (LED pattern confirmation)
- [ ] Position (x, y) is stable within 0.3m when tag is stationary
- [ ] With tag at anchor 0 (0,0): x ≈ 0, y ≈ 0
- [ ] Move tag 5m along x-axis: x reads ≈ 5, y stays ≈ 0

### Optical Flow Specific Check
- [ ] H-Flow LED: STATUS green, ACT blink indicates flow detection
- [ ] Moving drone sideways by hand: flow velocity values change in Mission Planner > Flight Data

---

## EKF Origin

- [ ] **EKF origin set** in Mission Planner:
  1. Connect to Pixhawk via USB telemetry
  2. Go to Flight Data > map view
  3. Right-click at the physical location of UWB anchor 0 (0,0)
  4. Select "Set EKF Origin Here"
  5. Verify EKF origin changes from `InFlight` to `OK`
- [ ] **OR** confirm `main.py` handles unset origin (prints warning, skips VISION_POSITION_ESTIMATE)

---

## Arming Sequence

First flight of the day. Perform in order. **If any step fails, stop.**

```
Step 1: RadioMaster throttle DOWN, arming switch in DISARM position
Step 2: Web dashboard → click "GUIDED" mode
Step 3: Verify flight mode badge shows "GUIDED"
Step 4: Web dashboard → click "ARM"
Step 5: Expected: arming tone from Pixhawk, LED solid BLUE
Step 6: If arming fails → check Mission Planner > Actions > PreArm report
```

### Takeoff
```
Step 7: Set TAKEOFF ALT to 2m (first test — low altitude)
Step 8: Web dashboard → click "TAKEOFF"
Step 9: Drone rises to 2m and hovers
Step 10: Observe drift: should hold position within 0.5m radius
Step 11: If excessive drift > 1m → LAND, check EKF params and optical flow
```

### Mode Switching
```
Step 12: RadioMaster → switch to LOITER
Step 13: Drone should hold position (Pixhawk internal position hold)
Step 14: RadioMaster → switch back to GUIDED
Step 15: Pi resumes control, waypoint tracking continues
Step 16: RadioMaster → switch to STABILIZE
Step 17: Pi stops commands, drone in manual mode (failsafe MANUAL)
```

### Mission Test
```
Step 18: GUIDED mode active, EKF origin set
Step 19: Click "ARM", then "TAKEOFF 2m"
Step 20: Confirm waypoint path visible on web map
Step 21: Mission should auto-advance through waypoints
Step 22: Monitor LiDAR polar plot for obstacle detection
Step 23: Click "LAND" to end mission
```

---

## In-Flight Contingencies

| Symptom | System State | Action |
|---|---|---|
| UWB position freezes / stops updating | DEGRADED | Speed reduced 50%, continues on optical flow. If >3s → CAUTION → loiter |
| LiDAR scan stops | DEGRADED | No local obstacle avoidance, continues on global path |
| Both UWB + LiDAR lost | CAUTION | Loiter in place, wait for recovery. If no recovery → pilot switches to LOITER |
| Pixhawk heartbeat lost | CRITICAL | Emergency land immediately |
| Battery < 30% | DEGRADED | Mission pauses, auto-return to start waypoint |
| Battery < 15% | CRITICAL | Land immediately regardless of position |
| Position jump > 5m in one update | CAUTION | Loiter, re-verify UWB anchors, check for anchor occlusion |
| EKF covariance trace > 50 | CAUTION | Loiter — sensor fusion is diverging |
| RC switch to STABILIZE/ALT_HOLD | MANUAL | Pi stops all commands, monitors only. Pilot has full control |
| Web dashboard loses connection | — | Drone continues last command. Reconnect or use RC override |

---

## Post-Flight

- [ ] **LAND** confirmed (Pixhawk LED solid yellow or off)
- [ ] **DISARM** via web dashboard (motors stop)
- [ ] **Disconnect battery** (remove power)
- [ ] **Download logs** from Pixhawk SD card (`/APM/LOGS/` last .bin file)
- [ ] **Check log**: `mavlogdump.py --types=ERR` for error messages
- [ ] **Save web dashboard data** if debugging
- [ ] **Charge battery** for next flight
- [ ] **Note issues** for pre-flight fix before next session

---

## Parameter Quick Reference

### Common Pixhawk Issues

| Symptom | Likely Fix |
|---|---|
| "Bad GPS" in PreArm | Set `GPS_TYPE=0` |
| "EKF check failed" | Set EKF origin via Mission Planner |
| No OPTICAL_FLOW messages | Check `SR2_EXTRA3=5`, `FLOW_TYPE=6` |
| UWB position stuck at 0 | Check `GPS_TYPE=0`, `EK3_SRC1_POSXY=6`, anchors powered |
| LiDAR no data | Check `/dev/ttyUSB0` permissions, baud 460800 |
| Won't arm in GUIDED | RC throttle not at minimum, or PreArm check failing |
| Drone drifts > 1m | Check optical flow: `opt_qua` should be > 50. Check EKF origin |
