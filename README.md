# FlySky vehicle and four-servo robot arm

Sketch: `flysky-with-esc-and-servo.ino` (Arduino uses `.ino`, not `.uno`).
Target: **classic 5 V Arduino Nano / ATmega328P** and FS-i6 + FS-iA6B.

The hardware arrangement is two brushed ESCs, with two geared motors in parallel
on each side. The ESC power switches remain physical switches. The Nano sends
ordinary RC servo pulses to the ESC signal inputs; it does not switch motor power.
The user reports the ESCs support 3S. Their exact neutral, reverse behavior, motor
voltage/current ratings, and arm travel still need to be checked on the actual parts.

![Power and signal wiring](docs/wiring.png)

The scalable version is [docs/wiring.svg](docs/wiring.svg).

## Power — use the battery's main leads

**Do not connect the MG996R servos directly to a 2S balance tap.** Standard 2S LiPo
is 8.4 V fully charged, whereas TowerPro specifies 4.8–6.6 V for the MG996R.
Drawing servo power from only two cells also discharges those cells more than the
third cell. The balance wiring is not the high-current servo power connection.
Use the four-pin balance connector only for balance charging and a suitable
per-cell voltage alarm/monitor, with correct polarity.

Use these branches from the **main** battery connector:

| Branch | Connection |
| --- | --- |
| Battery positive | Appropriately rated fuse close to pack → rated master power switch → positive distribution |
| Motor power | Distribution → each ESC battery +; ESC battery − → battery negative distribution |
| Servo power | Distribution → 3S-compatible buck/UBEC input; regulated **6.0 V** output → four servo red wires |
| Logic power | Distribution → separate 3S-compatible **5.0 V regulator**, about 1 A or more → Nano **5V** pin and receiver **+** pin |
| Ground | Battery −, both regulator input/output negatives (non-isolated regulators), Nano GND, receiver −, all servo brown wires, both ESC signal grounds |

Design the 6 V supply for the actual simultaneous servo peak load, with margin.
A **genuine 10 A continuous supply with additional peak headroom** is a starting
point for four MG996Rs; some MG996R datasheets list 2.5 A stall per servo, so four
can already demand 10 A. Check your servo version and supply's measured capability;
printed peak ratings are not continuous ratings. Do not run servos stalled.
The ESCs' advertised 2 A BECs are not an adequate four-servo power supply.

**Disconnect and individually insulate the red (+BEC) wire in BOTH ESC receiver
plugs.** Keep their signal and ground wires. Do not join the two BEC outputs or
join either BEC to the separate 5 V or 6 V regulators.

Use a proper power distribution block and wire/connectors rated for measured
current, not a solderless breadboard. Servo power returns should go to the power
distribution point, not through Nano pins or receiver traces. Fit a polarized
1000–2200 µF, ≥10 V capacitor near the 6 V servo distribution if needed for transients;
a capacitor does not replace adequate supply capacity. Keep motor wiring away
from the receiver and antennas.

A standard 3S pack reaches **12.6 V** fully charged. Confirm the actual ESC and
motors can tolerate this; a listing saying only “6–12 V” is insufficient evidence
by itself. Each ESC must tolerate **the sum of both connected motors' stall currents**,
with thermal margin. Fuse ratings depend on motor current, battery, wire and
connector ratings; no safe numeric fuse value can be chosen without those data.

The sketch has **no battery voltage measurement or low-voltage cutoff**. Verify
the ESC's 3S LiPo protection and use a suitable per-cell alarm/monitor. The regulated
receiver voltage does not indicate the main pack's remaining charge. A master
power switch cuts servo holding torque too: support the arm before using it.

## Signal connections

Read the receiver's **S / + / − markings**; do not infer pin order from a drawing
orientation. Wire colors vary. The receiver **SERVO / i-BUS** port is the data
output; **SENS** is for telemetry sensors and is not the input used by this sketch.

| From | To |
| --- | --- |
| FS-iA6B SERVO/i-BUS **S** | Nano **D0 / RX** |
| FS-iA6B **+** | Regulated **5 V logic** rail |
| FS-iA6B **−** | Common ground |
| Nano **D3** | Left ESC signal (usually white/orange/yellow) |
| Nano **D5** | Right ESC signal |
| Both ESC signal grounds | Common ground |
| Both ESC receiver-plug red wires | **Disconnected and insulated** |
| Nano **D6** | Base servo signal |
| Nano **D9** | Shoulder servo signal |
| Nano **D10** | Elbow servo signal |
| Nano **D11** | Gripper servo signal |
| Four servo red wires | Separate regulated **6 V servo** rail |
| Four servo brown/black wires | Servo ground distribution / common ground |

No receiver CH1–CH6 signal wires are needed: i-BUS carries all six commands on
D0. Nano D1/TX emits optional channel logs at 115200 baud (see below).
Do not connect receiver power to a signal pin.
Do not connect 6 V to Nano 5V or put servo supply through Nano VIN.

Each ESC has one **two-wire, reversible motor output pair**. Connect both motors
for that side in parallel across that pair; it is not a fixed +12 V accessory
output. If wheel mounting mirrors a motor, swap that motor's two leads so both
wheels on the side propel the robot in the same direction. Set
`LEFT_ESC_DIRECTION` or `RIGHT_ESC_DIRECTION` to `-1` in `RobotControl.h` to reverse
an entire side if needed.

## FS-i6 controls

Use a normal airplane model, AFHDS 2A, bound to the FS-iA6B. Turn off transmitter
mixes and start with 100% endpoints, neutral trims/subtrims and normal channels.
Select **i-BUS** output for the receiver's SERVO port if the firmware offers a
protocol choice. Confirm channel assignments in the transmitter's channel display.

Assign **CH5 to a two-position mode switch** in Aux Channels. The default/low
position must produce about **1000 µs = CAR**; the toggled/high position must
produce about **2000 µs = ARM**. Reverse CH5 in the transmitter if needed.
**CH6 is unused** and has no effect, including on enable or failsafe.

| Channel | Vehicle mode (CH5 low/default) | Arm mode (CH5 high/toggled) |
| --- | --- | --- |
| CH1: right stick left/right | **Steering / turning** | Base speed/direction; center holds |
| CH2: right stick up/down | **Forward/reverse throttle** | Shoulder speed/direction; center holds |
| CH3: left stick up/down | Unused | Elbow position; no center needed |
| CH4: left stick left/right | Unused | Gripper position; no center needed |
| CH5 | Low ≈1000 µs selects CAR | High ≈2000 µs selects ARM |
| CH6 | Ignored | Ignored |

**Motion is automatically enabled with fresh, valid input and a valid CH5 mode.**
There is no centering check, enabling delay or CH6 enable sequence. The robot can
move as soon as the first valid packet arrives, when switching to CAR, and when
receiver packets return after loss. The physical ESC switches still control power.

In CAR mode, the Nano performs **elevon-style tank steering** in code. Leave
**transmitter elevon and other mixes OFF**: CH1 must carry raw steering and CH2
raw throttle. Both enter at 100% weight, with opposite steering signs on the two
sides:

```text
left  = throttle + steering  → D3
right = throttle - steering  → D5
```

Inputs have a ±40 µs center deadband, rescaled to preserve full travel. When the
sum exceeds full scale, both motor commands are reduced proportionally to fit
the 1000–2000 µs output range. This preserves their ratio during diagonal commands.
Default positive commands use pulses above the **1500 µs neutral**.

| Stick command | Left ESC D3 | Right ESC D5 |
| --- | --- | --- |
| Centered | Stop / 1500 | Stop / 1500 |
| Full forward | Forward / 2000 | Forward / 2000 |
| Full reverse | Reverse / 1000 | Reverse / 1000 |
| Full right, no throttle | Forward / 2000 | Reverse / 1000 |
| Full left, no throttle | Reverse / 1000 | Forward / 2000 |
| Full forward + full right | Forward / 2000 | Stop / 1500 |

These directions assume motor polarity matches the software. Set
`THROTTLE_DIRECTION` or `STEERING_DIRECTION` to `-1` in `RobotControl.h` if an input
acts backwards. Set `LEFT_ESC_DIRECTION`/`RIGHT_ESC_DIRECTION` individually to
`-1` if one motor side runs backwards. Start with normal transmitter channel
directions and verify physical directions with wheels raised.

CH3/CH4 do not affect driving. CH3 can remain at the bottom. Both ESCs receive
1500 µs in ARM mode, on input timeout or with an invalid middle CH5 value. Verify
that 1500 µs actually stops your ESCs. There is no throttle ramp or automatic
brake/reverse sequence; the ESC's own reverse behavior still applies.

In ARM mode, CH1/CH2 retain speed control with a center deadband. CH3/CH4 select
absolute joint positions: approximately 1000 µs selects the configured minimum,
1500 the midpoint and 2000 the maximum. Motion is limited by each joint's configured
speed, so mode changes do not cause a full jump to the new target in one update.
Leaving CH3 down moves the elbow to its configured minimum and then holds there;
it does not require centering. In CAR mode, all arm targets hold their last pose.
`ARM_POSITION_CONTROL` in `RobotControl.h` selects position versus speed control
per joint; its default is `{false, false, true, true}`.

## Mode switching and loss of signal

CH5 low selects CAR immediately; CH5 high selects ARM immediately. A CH5 value
between **1300 and 1700 µs inclusive** disables motion, stops ESC commands and
freezes arm targets. This middle range is reserved for invalid-mode/failsafe use.

No valid checksum/range-checked i-BUS input for **250 ms** stops ESC commands and
freezes arm targets. The servos continue receiving holding pulses. Valid packets
with a valid CH5 mode automatically resume control. Startup/reset immediately
commands the configured arm start positions; poses are not saved across power loss.

**Update receiver failsafe after this change.** CH6 OFF no longer stops anything.
A receiver may keep sending valid packets containing its last commands, so serial
timeout alone is insufficient. Set **CH5 failsafe to 1500 µs**, the reserved stop
range, and verify the resulting log says `EN:0 WHY:CHECK_CH5` when the transmitter
is turned off. If the receiver instead supports stopping all i-BUS output on
radio loss, verify `RX:LOST EN:0 WHY:NO_IBUS`. Do not leave hold-last enabled.
Check your transmitter/receiver firmware's available failsafe settings and test
actual behavior; the code cannot distinguish fresh held-last packets from live
radio control. If a working loss-of-radio stop cannot be demonstrated, do not run.

The sketch cannot detect a stuck MCU, failed output, ESC fault or mechanical fault.
Keep an accessible hardware power disconnect; removing power also removes servo
holding torque, so support the arm before cutting power.

## Upload and first setup

1. Disconnect the battery and unload/support the arm; lift all wheels clear.
2. Open `flysky-with-esc-and-servo.ino`; keep `RobotControl.h` beside it. Select
   **Arduino Nano**, **ATmega328P** (try **Old Bootloader** only if upload fails),
   and the correct USB port. Install the standard Arduino **Servo** library.
3. Disconnect receiver **D0/RX** during upload. Disconnect external 5 V power
   while powering via USB; the wiring of Nano clones varies. For channel logs,
   use the receive-only adapter connection described below.
4. For logic-only commissioning, set `ENABLE_ESC_OUTPUTS` and
   `ENABLE_ARM_OUTPUTS` to `false` in the sketch. Restore them individually for
   the respective actuator tests. They are **true by default**.
5. Verify the regulators with a meter before connecting electronics: logic 5.0 V,
   servo 6.0 V, correct polarity and all ground connections. Reconnect D0 after
   upload, remove USB, and use the regulated battery supplies.
6. With **motor wires disconnected**, follow the actual ESC manual for its own
   setup/calibration. This sketch never automatically runs full-throttle ESC
   calibration. Confirm 1500 µs is stop; then connect motors with wheels raised.
7. Disable all transmitter elevon/mixes. Verify CH2 drives both sides together
   and CH1 turns the robot by commanding opposite side directions. Start with small
   deflections; full stick permits full output. Check each side's two motors propel
   in the same direction. Adjust the code's direction flags as needed and recheck
   neutral stop afterward.
8. Test the four servos individually without an attached arm load. They initially
   receive **1500 µs**, with default software travel limits **1100–1900 µs**.
   These are starting values, not guaranteed safe angles. Adjust `ARM_MIN_US`,
   `ARM_MAX_US`, `ARM_START_US`, `ARM_DIRECTION`, `ARM_POSITION_CONTROL` and
   `ARM_SPEED_US_PER_SECOND` in
   `RobotControl.h` to suit each linkage. Fit horns only after checking positions.
9. Test both CH5 modes, receiver signal unplugged, and transmitter OFF while
   commanding motion. ARM mode must stop the wheels. Missing packets or the saved
   CH5 failsafe stop value must stop wheels and freeze arm targets. Restoring valid
   packets with a valid mode automatically resumes control; prepare for this.

LED: solid = controller enabled; slow blink = disabled; fast blink = ESC outputs
were disabled by the configuration flag. The LED is only a software status light.

## Channel logs and i-BUS setup

This program accepts **i-BUS**, not S.BUS. Connect the receiver's **SERVO/i-BUS S**
pin to Nano **D0/RX**, not the SENS pin. If the transmitter firmware provides a
receiver output protocol choice, select **i-BUS**, not S.BUS. PPM on CH1 is not
used. No protocol library or code setting needs to be changed.

`ENABLE_CHANNEL_LOGS = true` in the sketch enables text on **D1/TX**, at
**115200 baud, 8 data bits, no parity, 1 stop bit**, every 500 ms. D0 and D1 are
the receive and transmit halves of the hardware UART, so it can receive i-BUS
and transmit text simultaneously at the same baud rate.

For reliable viewing with the receiver connected, use a separate **USB-to-TTL
serial adapter** (not an RS-232 voltage-level cable):

| Adapter terminal | Connection |
| --- | --- |
| RX / RXD (must tolerate Nano's 5 V TX signal) | Nano **D1/TX** |
| GND | Nano/common **GND** |
| TX / TXD | **Leave disconnected** |
| 5V / 3V3 / VCC | **Leave disconnected** |

Power Nano and receiver from their regulated 5 V supply and leave Nano's onboard
USB cable unplugged during this connection. Open the **adapter's port** in Arduino
Serial Monitor or another serial terminal, at **115200 baud**. The Nano's onboard
USB-to-serial transmitter is also wired to D0; connecting it at the same time as
the receiver can cause contention depending on Nano/clone wiring. A receive-only
external adapter avoids adding another transmitter to the receiver data wire.

Example output (illustrative, not a recording of your hardware):

```text
CH:0,0,0,0,0,0 M:--- EN:0 RX:NONE
OUT D3:1500 D5:1500 SIG:ON WHY:NO_IBUS
CH:1496,1509,1006,1499,1000,1000 M:CAR EN:1 RX:OK
OUT D3:1500 D5:1500 SIG:ON WHY:READY
CH:1496,1509,1006,1499,2000,1000 M:ARM EN:1 RX:OK
OUT D3:1500 D5:1500 SIG:ON WHY:READY
CH:1496,1509,1006,1499,1500,1000 M:--- EN:0 RX:OK
OUT D3:1500 D5:1500 SIG:ON WHY:CHECK_CH5
```

Six values mean CH1 through CH6, in microseconds. CH6 is printed for reference
but ignored by the controller. `EN:1` means fresh valid input and a valid CH5 mode;
there is no separate arming action. `RX:NONE` means no valid packet has arrived;
`RX:LOST` means the last valid packet is at least 250 ms old. On loss, channel
numbers remain the last received values for diagnosis. `RX:OK` means fresh serial
packets, not proof of an active radio link if the receiver holds its last values.

`D3`/`D5` are commanded left/right ESC pulse widths, not physical pin measurements.
`SIG:ON` means ESC pulse output is configured on; it does not sense ESC power.
With `SIG:OFF`, displayed pulse targets are not transmitted. `WHY:READY` applies
to both modes; only `M:CAR` passes drive sticks to ESCs. The remaining reasons are
`NO_IBUS` and `CHECK_CH5`. There are no CH6 or centering lockout messages.

Each line fits the UART transmit buffer and is only queued when space is available.
The output line is queued separately; logging does not wait for transmission.
Set `ENABLE_CHANNEL_LOGS = false` to disable logs.

## Verification

`./tools/check.sh` runs the actual controller and parser with AddressSanitizer
and UndefinedBehaviorSanitizer. It covers default CAR/toggled ARM, immediate
operation with non-centered CH3, ignored CH6, forward/reverse/pivot/diagonal mixes, invalid
CH5 stop, timeout/automatic recovery, arm position/speed limits, clock wraparound,
corrupt packets and parser recovery.

With Arduino CLI installed and its AVR core/tools available:

```sh
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328 .
```

Software checks cannot verify ESC neutral/reverse behavior, mechanical arm limits,
current capability, actual radio failsafe operation or battery protection. The
raised-wheel/unloaded-arm commissioning steps establish those on the hardware.

Verified after adding the CH1/CH2 tank mixer: all **67 host checks passed** with sanitizers. A direct
AVR compile/link using the installed Arduino AVR core **1.8.6** and Servo library
also passed with channel logs enabled: **7932 bytes flash, 546 bytes static RAM**,
target ATmega328P at 16 MHz.
The Arduino CLI frontend could not initialize its missing discovery/ctags tools
in the restricted environment, so the installed AVR compiler was invoked directly.
No sketch was uploaded and no physical hardware was tested.

## References

- [TowerPro MG996R specifications](https://towerpro.com.tw/product/mg996R/): voltage and manufacturer current figures.
- [MG996R datasheet hosted by DigiKey](https://media.digikey.com/pdf/Data%20Sheets/Terasic%20Technologies/MG996R.pdf): 2.5 A stall-current variant.
- [FS-i6 manual](https://static1.squarespace.com/static/5bc852d6b9144934c40d499c/t/5c0787e10e2e721a7f17c998/1543997593953/FS-i6%2BUser%2Bmanual%2B20160819.pdf): controls, auxiliary channels and receiver failsafe.
- [FlySky receiver manual, i-BUS SERVO and SENS ports](https://www.flyskytech.com/u_file/photo/20250403/FS-i6S%20User%20manual%2020250403-CN.pdf).
- [Arduino power pin guidance](https://docs.arduino.cc/learn/electronics/power-pins).
- [E-flite LiPo battery guide](https://my.spektrumrc.com/ProdInfo/Files/EFL_LiPo_Battery_Guide.pdf): 4.2 V/cell, 8.4 V 2S and 12.6 V 3S limits.
- [Supplied ESC listing](https://www.daraz.com.np/products/rc-hobby-60a-esc-brushed-motor-speed-controller-with-2a-bec-high-voltage-6-12v-brush-esc-for-rc-ship-rc-car-esca-i458895086.html): could not be independently opened; exact controller behavior remains unverified.
# iit-bombay-roboreach
