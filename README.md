# Kulia Float

Vertical profiling float for the MATE ROV RANGER class. It sinks to a target depth,
holds, comes back up, and logs the whole depth/pressure profile so it can be dumped
after surfacing. Company number 0228A.

Buoyancy is changed by a stepper driving a plunger in a syringe-style cylinder.
Retract the plunger and the float gets denser and sinks; extend it and the float
gets lighter and rises. Two limit switches mark the ends of the plunger travel.

The repo has two halves:

- `FloatSubsea/` — Arduino firmware that runs on the float (Portenta H7).
- `FloatTopside/` — Python/Tk app you run on a laptop to command the float and watch telemetry.

They talk over WiFi: the float is the access point, the laptop connects to it.

---

## Bill of materials

| Part | Notes |
|------|-------|
| Arduino Portenta H7 | Programmed with the Arduino Mbed OS Portenta core |
| Pololu Tic T500 | Stepper controller, commanded over I2C (not STEP/DIR) |
| NEMA 17 stepper | 200 steps/rev |
| 8 mm lead screw + plunger | 8 mm travel per rev → 25 full-steps/mm |
| Blue Robotics Bar02 | MS5837-02BA depth/pressure sensor, I2C |
| 2× limit switches | **Normally-closed**, one per end of travel |
| 5 A fuse | Whole float runs off one fused rail |

The Tic and the Bar02 are on **two separate I2C buses**. Don't put them on the same
pair of pins; the firmware expects them split (one reason is they were noisy together
in early testing).

---

## Wiring

All pins below are Portenta H7 pin names. The header pin numbers are the ones silk-
screened on the breakout, given so you can find them without a pinout printout.

### Tic T500 (I2C bus 0)

| Signal | Portenta pin | Header pin |
|--------|--------------|-----------|
| SDA | PH_8 | 27 |
| SCL | PH_7 | 28 |

The Tic is I2C device **14** (address 0x0E). Set that with the Pololu GUI once, or just
trust the firmware, which configures the Tic at boot (step mode, current limit, speeds)
so you don't depend on saved settings.

### Bar02 depth sensor (I2C bus 2)

| Signal | Portenta pin | Header pin |
|--------|--------------|-----------|
| SDA | PH_12 | 3 |
| SCL | PH_11 | 5 |

Address 0x76, set in the library. Nothing to configure.

### Limit switches

Both switches are **normally-closed (NC)**, wired between the GPIO and ground, read with
the internal pull-up. Read carefully, this bit has bitten us before:

| Switch | Portenta pin | Header pin | Reads at rest | Reads at the limit |
|--------|--------------|-----------|---------------|--------------------|
| Retracted (plunger in, zero) | PG_10 | 13 | LOW | HIGH |
| Extended (plunger out, surface) | PI_2 | 38 | LOW | HIGH |

NC is deliberate. At rest the switch is closed to ground, so the pin reads LOW. Hitting
the limit opens the switch and the pull-up takes the pin HIGH. A broken wire also reads
HIGH, which the firmware treats as "at the limit, stop the motor." That's the safe way
to fail: a bad connection stops the motor instead of letting it grind into the hard stop.

Get the two pins right. They were swapped/stale at one point (an old build had the
extended switch pointed at PJ_9, which isn't even connected) and the float couldn't
surface. PG_10 = retracted, PI_2 = extended. Anything mentioning PJ_9 or PE_11 is dead.

### Power

One 5 A fused rail feeds everything. Keep the Tic current limit conservative (it ships
at 900 mA in `config.h`, ~880 mA effective). The motor is in a sealed hull with no
airflow, so don't crank it; raise it only to the minimum that moves the plunger at depth.

---

## Flashing the firmware

1. Install the **Arduino IDE** and the **Arduino Mbed OS Portenta Boards** core (Boards Manager).
2. Install two libraries from the Library Manager:
   - ArduinoJson (Benoit Blanchon)
   - Tic (Pololu, the `tic-arduino` package)
3. **Do not** install the MS5837 library from the Library Manager. A copy is already in
   `FloatSubsea/` (`MS5837.cpp`/`.h`). The released library declares members named `D1`
   and `D2`, which collide with the Portenta's `D1`/`D2` pin macros and won't compile.
   The vendored copy is patched.
4. Open `FloatSubsea/float_controller.ino`. Opening the `.ino` pulls in the other files
   in that folder as tabs.
5. Select board: Arduino Portenta H7 (M7 core).
6. Upload.

Open Serial Monitor at 115200 if you want to watch boot. The float runs headless, so
nothing waits on the USB connection.

---

## First power-up (do this on the bench, plunger free to move)

The firmware homes the plunger at boot, so the carriage will move on its own. Make sure
it can travel both ways without hitting anything fragile.

Boot sequence, in order:

1. Init the Tic, sensor, and WiFi. Any one can fail without taking the others down.
2. Tare depth against air pressure (only if it looks like it's at the surface, so it
   doesn't fold a water column into the zero).
3. Home the plunger:
   - drive to the **retracted** limit and call that position zero
   - drive to the **extended** limit and record total travel
4. Start the WiFi access point.
5. Start the 10 s hardware watchdog.

On the Serial Monitor a clean boot prints something like:

```
MS5837 OK
Homing: seeking retracted limit...
Homing: seeking extended limit...
Total travel: 2480 steps
Starting AP: HPA_Float
AP IP: 192.168.4.1
Ready. Awaiting mission command (start_competition / start_test).
```

### Check the limit switches before you trust anything

Before a real dive, confirm each switch actually stops the motor:

- With a multimeter, each NC switch should read closed (continuity) at rest and open
  when you press it.
- Power up and watch homing. If it prints `WARNING: ... stopped (step cap / timeout)
  before limit switch`, the matching switch never triggered: wrong pin, bad wire, or a
  switch that isn't being hit. Fix that before going in the water. Homing that never
  reaches a switch now refuses to set a bogus zero and tells you travel is unknown.
- Manually press the retracted switch while the plunger is mid-travel and send a
  `retract` command. The motor should stop the instant the switch opens (pin goes HIGH).

If a switch is genuinely not installed, set its pin to `NC` in `config.h` and the
firmware skips it.

---

## Running the topside app

```
cd FloatTopside
pip install matplotlib        # optional, only needed for the live depth chart
python3 topside.py
```

Then:

1. Join the float's WiFi network: SSID `HPA_Float`, password `matefloat2026`.
2. In the app, the IP defaults to `192.168.4.1` and port `8888`. Hit Connect.

Once connected you'll get 1 Hz telemetry (depth, pressure, temperature, plunger position)
and, if matplotlib is installed, a live depth plot.

### Commands

| Command | What it does |
|---------|--------------|
| `ping` | Replies `pong`, quick link check |
| `status` | Current state, position, mode |
| `extend` / `retract` | Drive the plunger fully out / in (manual, blocked during a mission) |
| `step` | Jog a set number of steps, clamped so a typo can't grind the hard stop |
| `tare` | Re-zero the depth reference (only at the surface) |
| `start_test` | Descend to a target depth, hold, surface. Target clamped 0.3–4.0 m |
| `start_competition` | Run the full two-profile competition sequence |
| `abort` | Stop the mission and drive to full extend so the float comes up |
| `get_log` | Dump the buffered dive profile (run it after surfacing) |

WiFi doesn't work underwater, so the float buffers the whole profile and you pull it
with `get_log` once it's back up. `abort` and every fault drive the plunger to full
extend so a dead mission still floats to the surface.

---

## Troubleshooting

**"Tic not responding over I2C"** — wrong address, miswired SDA/SCL, or no power to the
Tic. Homing is skipped and the motor is unavailable, but the rest still boots so you can
debug over WiFi.

**Depth always reads 0 / "MS5837 FAILED"** — sensor not found on its bus. Check it's on
PH_12/PH_11, not the Tic's bus.

**Float won't surface / won't extend** — almost always a limit switch problem. If the
extended pin reads HIGH all the time (wrong pin, open wire, or pointed at an unconnected
pin), the firmware thinks it's already at the limit and refuses to extend. Re-check the
switch wiring against the table above.

**Homing prints "travel unknown, recalibrate"** — a homing pass never reached its switch
and the firmware wouldn't trust the result. Don't dive on it; fix the switch and reboot.

**Topside can't connect** — make sure the laptop actually joined `HPA_Float` (it has no
internet, so the OS may try to drop it), and that the IP/port match (192.168.4.1:8888).

**Depth reads biased** — re-`tare` at the surface in air. The tare removes the
weather/altitude pressure offset; a stale tare from a different day will be off.

---

## Layout

```
FloatSubsea/
  float_controller.ino   boot, main loop, homing, watchdog
  config.h               every tunable constant
  stepper.cpp/.h         Tic driver, limit switches, homing, position
  sensor.cpp/.h          Bar02 depth/pressure
  comms.cpp/.h           WiFi AP, TCP server, command handling
  mission.cpp/.h         competition + test state machines, depth controller
  logger.cpp/.h          in-memory profile buffer + dump
  MS5837.cpp/.h          vendored depth sensor library (patched)
FloatTopside/
  topside.py             control + telemetry GUI
```
