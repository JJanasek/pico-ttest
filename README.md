# TROPIC01 TVLA capture (ChipWhisperer-Husky or PicoScope + ESP32)

Fixed-vs-random TVLA trace collection against a TROPIC01 secure element driven by an ESP32.
Default scope is a ChipWhisperer-Husky (`--scope husky`); a PicoScope path is under
`--scope pico` (3000 Series by default; `--pico-series 6000` for a 6404D, `2000` for the ps2000a models).

## Layout

| File | Role |
| --- | --- |
| [tvla_capture.py](tvla_capture.py) | main script: flashes the target, arms the scope, writes a `.trs` |
| [tropic_target.py](tropic_target.py) | firmware build/upload + serial client for the target |
| [husky.py](husky.py) / [pico.py](pico.py) | scope wrappers (Husky / PicoScope) |
| [trigger_check.py](trigger_check.py) | diagnostic: what the trigger input sees during one signature |
| [sign_loop.py](sign_loop.py) | sign in a loop without capturing, to set the scope up by hand in its GUI |
| [merge_trs.py](merge_trs.py) | reassemble `--traces-per-file` parts into one set |
| [trs_info.py](trs_info.py) | print a set's metadata (key, scope setup, per-trace fields) |
| [firmware/](firmware/) | PlatformIO project (`esp32dev_tvla`) that builds the capture firmware |

## Installation

Developed on Linux; a laptop only needs the software below to drive the rig over USB (one cable to
the ESP32, one to the PicoScope). Works on **Ubuntu** and **Fedora** — the only difference is the
PicoScope C driver (below): Pico ships an official apt package for Ubuntu, while Fedora needs a
manual step. If you are setting up fresh for a PicoScope, Ubuntu LTS (22.04 / 24.04) is the tested,
lower-friction path.

```sh
sudo apt install git python3 python3-pip        # Ubuntu/Debian
sudo dnf install git python3 python3-pip        # Fedora
git clone <this-repo-url> && cd pico-ttest
pip install -r requirements.txt     # numpy, trsfile, pyserial, matplotlib, cryptography, platformio
```

**Scope backend — install only the one for your scope** (both pull extra, hardware-specific deps):

* **PicoScope** (`--scope pico`) — the `picosdk` Python wrapper (via pip) plus Pico's C driver,
  which pip does **not** provide:

  ```sh
  pip install picosdk
  ```

  * **Ubuntu/Debian** (official): add Pico's apt repo per
    <https://www.picotech.com/downloads/linux>, then
    `sudo apt install libps6000` (ps6000 driver for the 6404D; `libps2000a` / `libps3000a` for
    those series).
  * **Fedora** (no official package): use Pico's RPM repo with `dnf`
    (`https://labs.picotech.com/.../rpm`, see the same Linux page), **or** convert the Debian
    package (`sudo dnf install alien; sudo alien --to-rpm libps6000_*.deb; sudo dnf install
    ./libps6000-*.rpm`), **or** drop the `libps6000.so*` files anywhere and set `LD_LIBRARY_PATH`.
    These are unofficial — verify the driver loads before a long run.

  Ubuntu's libraries land under `/opt/picoscope`; if the loader can't find the driver either way,
  point `LD_LIBRARY_PATH` at its `lib/`. Only the driver for the selected series is loaded.

* **ChipWhisperer-Husky** (`--scope husky`, the default) — no Pico driver:

  ```sh
  pip install chipwhisperer
  ```

  First USB use may need the ChipWhisperer udev rules (add yourself to `plugdev`, or follow the
  [ChipWhisperer install docs](https://chipwhisperer.readthedocs.io/en/latest/linux-install.html));
  the examples run it from a `~/.cwvenv` virtualenv.

**Firmware** needs nothing placed by hand: PlatformIO (installed above) pulls libtropic and the
ESP32 toolchain on the first build, and `tvla_capture.py` builds from [firmware/](firmware/)
automatically. See [firmware/README.md](firmware/README.md) for flashing/ports.

Driving the reference rig (PicoScope 6404D, trigger on channel B via a probe):

```sh
python tvla_capture.py --scope pico --pico-series 6000 --trigger-source B \
    --trigger-level 0.2 --trigger-range 0.5 \
    --sample-rate 1.25e9 --samples 62.5e6 --pre-trigger 2% \
    -n 2000 --traces-per-file 500 --probe "x1 passive on shunt" --port /dev/ttyUSB0
```

## Quick start

```sh
source ~/.cwvenv/bin/activate          # chipwhisperer env, for --scope husky
python trigger_check.py --trigger-pin tio4        # verify the trigger first
python sign_loop.py                               # or: keep signing (Ctrl-C stops) and watch in the GUI
python tvla_capture.py -n 3000 -c ed -m message   # collect (flashes firmware unless --no-flash)
python trs_info.py traces/*.trs                    # inspect what was recorded
```

## Examples

**PicoScope 6404D** — fixed-vs-random message TVLA, full 50 ms window at 1.25 GS/s (here a 2-trace
smoke test; raise `-n`/`--traces-per-file` for a real run):

```sh
python tvla_capture.py --scope pico --pico-series 6000 --trigger-source B \
    --trigger-level 0.2 --trigger-range 0.5 \
    --sample-rate 1.25e9 --samples 62.5e6 --pre-trigger 2% \
    -n 2 --traces-per-file 5 \
    --probe "x1 passive on shunt" --note "trigger on B via x10 probe; shunt 25 or 50 ohm, unverified"
```

**PicoScope 6404D on the custom TVLA board** (rev H, production TROPIC01) — the same campaign, with
the board's own outputs: `J1 MEAS_LO` → channel A, `J2 TRIG` (or TP4) → channel B, a jumper on
`J10` in the `IO22` row, and only SW1 switch 1 (10R) on. The trigger is 3.3 V into the scope's
1 MΩ input, hence the 1.5 V level. Not yet run on this board; start with the 2-trace smoke test:

```sh
python tvla_capture.py --scope pico --pico-series 6000 \
    --env esp32dev_tvla_pcb_prod --project-dir firmware \
    --trigger-source B --trigger-level 1.5 --trigger-range 5 \
    --sample-rate 1.25e9 --samples 62.5e6 --pre-trigger 2% \
    -n 2 --traces-per-file 5 --sign-delay 200 \
    --shunt-ohm 10 --supply-v 3.36 --probe "J1 MEAS_LO direct, AC" \
    --note "custom TVLA board rev H, trigger J10=IO22 via J2, C4/C5 not fitted"
```

For a 3000 Series scope drop `--pico-series 6000` and use `--sample-rate 500e6` (channel trigger)
or `--trigger-source ext --sample-rate 1e9` on a D model. With the J10 jumper in the `CSN` row the
capture starts when the command frame ends instead of before it is sent; the command is the same.
To only pulse the trigger while setting a scope up by hand:
`python sign_loop.py --env esp32dev_tvla_pcb_prod --project-dir firmware`.

**ChipWhisperer-Husky** — a short full-bandwidth window (131,070 samples = Husky's non-stream
buffer) at 100 MS/s, skipping 13.5 ms past the trigger onto the signature:

```sh
python tvla_capture.py -n 15000 -c ed -m message \
    --no-stream --sample-rate 100e6 --samples 131070 \
    --skip-ms 13.5 --tiles 1 --gain-db 28 --traces-per-file 1000
```

## Wiring

### Husky (default)

Trigger is a **logic pin**, so the 3.3 V GPIO drives it directly (no threshold, no probe attenuation):

| ESP32 | Husky 20-pin header |
| --- | --- |
| `GPIO4` (`TVLA_TRIGGER_PIN`) | pin 16 — TIO4 (`--trigger-pin` for others) |
| `GND` | pin 17 or 19 — GND |

Leave Husky's power pins (+3.3 V, +5 V) unconnected — the ESP32 has its own supply. GPIO4 is only
free while `LT_USE_INT_PIN` is off (else it is TROPIC01's INT pin and the build fails).

**Measurement:** the two MEASURE SMAs feed one AC-coupled LNA (gain −6.5…55 dB via `--gain-db`).
Measure the **TROPIC01 side of the shunt, referenced to board 0 V** — single-ended, one MEASURE
port, short-circuit cap on the other. Never land a shield/ground clip on the supply side of a
high-side shunt or the chip side of a low-side one: the 20-pin cable already ties Husky ground to
board ground, so that shorts the shunt (and, high-side, the 3.3 V rail). Using both MEASURE ports
**differentially** across the shunt rejects rail noise (needs a second SMA cable).

### PicoScope (`--scope pico`)

GPIO4 → **Ext** on a D model such as the 3406D (`--trigger-source ext`, the default). Ext leaves
only the measured channel enabled, so it can run at 1 GS/s; a channel trigger halves that. A/B
models have no Ext - use a channel there, `--trigger-source B`. Shunt/EM
probe → channel A, AC coupled (`--coupling AC --volt-div 0.01`). Mind ×10 probe attenuation on both
the trigger (drop `--trigger-level`) and the measurement (use ×1).

**6404D** (`--pico-series 6000`, ps6000 driver; the newer 6000E models use ps6000a and are not
covered). Here "ext" is the **AUX** BNC: 50 Ω, with a fixed ±1 V threshold range. Don't wire the GPIO
straight to it, because 3.3 V into 50 Ω asks the ESP32 pin for ~66 mA. Put a ~470 Ω resistor in series
instead (≈0.3 V at the input); `--trigger-level` defaults to 0.15 V on AUX. Alternatively, trigger on
a 1 MΩ channel (`--trigger-source B`, the usual 1.5 V). Other differences:

* AC coupling exists only at 1 MΩ, so keep the shunt on `--coupling AC`. `--coupling DC50` is for
  an amplifier output, never a shunt that carries DC.
* The smallest range is ±50 mV, which is the `--volt-div 0.01` default.
* `--bw-limit` is 25 MHz (not 20).
* The timebase grid is 156.25 MHz / n, so 12.5 MS/s lands on 13.02 MS/s. The achieved rate is the
  one recorded; `--sample-rate 15.625e6` hits the grid exactly.

### Serial

ESP32 is `/dev/ttyUSB0` (`--port`). A plugged-in Husky claims a `/dev/ttyACM*` — that is not the target.

## Capture options

* **Gain** — set from the run's own warnings, not calculation. It flags >0.1% clipped (too high)
  and <¼ ADC range used (too low). A residual ~0.006% always clips: ESP32 SPI-polls `CHIP_STATUS`
  every 25 ms, spiking the shared supply; host-induced, equal in both classes, mask it in analysis.
* **`--skip-ms`** discards the trigger edge (which couples in and clips the ADC) so the gain can be
  set for the signature.
* **Depth vs bandwidth** — Husky holds 131,070 samples regardless of rate (traced window ~101 ms):
  | goal | how |
  | --- | --- |
  | full signature, moderate BW | `--stream` (default) 10 MS/s, `--samples 1.05e6` = 105 ms, decimate 1 |
  | short window, full BW | `--no-stream --sample-rate 200e6 --samples 131070` = 0.66 ms |
  | wide span **and** full BW | `--tiles N` |

  `--tiles N` captures N consecutive windows and concatenates them (stepping `adc.offset`), one Sign
  per tile with the same key+message. Tiles are separate executions — per-sample TVLA is fine, but
  analysis must not cross a tile boundary. Use **100 MS/s / 39 tiles** for campaigns (200 MS/s has
  no FIFO drain margin and wedges the device after a few hundred windows; only a replug clears it).
* **`--traces-per-file N`** rolls to a new file every N traces (a `.trs` is only readable once
  closed); rejoin with `merge_trs.py`.

## Firmware

`tvla_capture.py` flashes `esp32dev_tvla` each run unless `--no-flash`. It builds from
`~/Documents/PlatformIO/Projects/Tropic test` when that project exists (the lab machine's), else
from the in-repo `firmware/`; `--project-dir` overrides both. By hand:

```sh
pio run -d firmware -e esp32dev_tvla -t upload
```

**Serial protocol** — ASCII, newline terminated (`+…` ok, `-ERR …` fail, `#…` info):

| Command | Meaning |
| --- | --- |
| `p` / `v` | ping → `+PONG` / version → `+VERSION tvla-target 3` |
| `g ed` / `g ec` | erase slot + generate Ed25519 / P256 key → `+OK <pubkey hex>` |
| `k ed <hex>` / `k ec <hex>` | erase slot + store the given 32-byte private key → `+OK` |
| `s <hex>` | sign with the trigger asserted → `+OK <signature hex> <l3 nonce hex>` |
| `e` | erase the active slot → `+OK` |

The trigger is raised for exactly the libtropic sign call, bracketing the whole L3 Sign transaction
(~101 ms pulse; the host-measured ~123 ms includes serial round-trip).

## What each trace file records

* **Campaign metadata** (`TRACE_SET_PARAMETERS`, once per file): target, curve, mode, public key
  (message mode) or fixed scalar (scalar mode), the full scope setup, firmware version, this code's
  git commit, a UTC timestamp, and the exact command line.
* **Per-trace fields**: `ttest` (0 = fixed / 1 = random), `msg` (bytes signed), `sig` (signature),
  `nonce` (the 12-byte secure-channel L3 IV for that Sign — differs per trace even for the same
  message), and in `--mode scalar` also `key` (the scalar written that trace).

Message mode generates the key on-chip, so only the **public** key is knowable. Pass
`--priv-key <64 hex>` to store a known key instead (recorded as `private_key`) — ground truth for
validating a recovered key. `trs_info.py` reads all of this back (structured params survive a
viewer re-saving the file, unlike the free-text description).

## Two modes

* **`-m message`** (default): one key for the whole run; the signed payload is `FIXED_PAYLOAD` or
  random. For Ed25519 the nonce `r = H(h_b ‖ M)` follows the message, so the classes differ in the
  nonce too.
* **`-m scalar`**: message fixed; the stored key is `FIXED_SCALAR` or random, rewritten per trace
  (outside the trigger window). Targets the scalar multiplication. ⚠️ one slot write per trace —
  check the ECC-slot write-endurance figure before long runs.

## Troubleshooting

**`Tropic01.begin()` / `sign failed` `ret=10 (LT_L1_CHIP_ALARM_MODE)`** — TROPIC01 tripped its tamper
detection and refuses to operate. **Only a full power cycle clears it** (unplug the ESP32's USB;
an EN reset leaves the shield powered). Alarms follow bursts of rapid signing, so `--tiles`
provokes them most; `--sign-delay` paces the run. If it re-alarms immediately, the shunt is
perturbing the supply — shrink it, move it to the ground return, or use an EM probe. Never rewire
the measurement with the rail live.

**`ret=11 (LT_L1_CHIP_BUSY)`** — no SPI response. Check CS on GPIO5, SCK/MISO/MOSI, shield power,
common grounds.

**"scope did not trigger"** — run `trigger_check.py --trigger-pin tio4`. A flat line = GPIO not
driving / wrong pin / grounds not common / pin contended. `LIBUSB_ERROR_OVERFLOW` means the Husky
desynced and needs a replug.

**PlatformIO "CMakeCache.txt directory is different"** — CMake baked an old absolute path. From
`firmware/`, delete the generated build dirs and let them regenerate:

```sh
find .pio/libdeps -maxdepth 3 -type d \( -name libtropic_build -o -name hal_cal_vars_build \) -exec rm -rf {} +
```

## Requirements

`pip install -r requirements.txt` covers the pip-installable parts; see that file for the full,
grouped list. In short:

* **Analysis only** (handed a `.trs`): `numpy`, `trsfile`, `matplotlib`, `cryptography` — pure
  Python, no hardware. This is all the Tropic-side analysis scripts need.
* **Capture** additionally needs `pyserial`, the PlatformIO CLI (builds/flashes the ESP32
  firmware), and one scope backend:
  * `--scope husky`: `chipwhisperer` (in `~/.cwvenv`).
  * `--scope pico`: `picosdk` bindings **plus** Pico Technology's PicoSDK C libraries for your
    series (`libps3000a`, `libps2000a` or `libps6000`) — a vendor download, not pip. Only the
    selected series' library is loaded; if the SDK sits outside the linker path, point
    `LD_LIBRARY_PATH` at its `lib/`.
