# fpctrl installation

How to get `fpctrl` and `npdaemon` running on a Pi after cloning this repo.
Written from a deployment on a Raspberry Pi 1 Model B+ running Raspberry Pi OS (Legacy) Lite 32-bit (Bookworm).

## Prerequisites

- SPI and I2C enabled (`raspi-config`), Pi rebooted since.
- This repo cloned to `/home/tech/projects/wifire` as user `tech`.
- The CC1101 HAT installed.

## 1. System packages

```
sudo apt install -y pigpio python3-pigpio python3-spidev python3-rpi.gpio python3-dev
sudo systemctl enable --now pigpiod
```

`tech` must be in the `gpio` group (RAD_EN/PWRGD are driven through RPi.GPIO):

```
id tech
```

## 2. Python venv

The unit file runs `/home/tech/projects/wifire/.venv/bin/python`, so the venv must be at `.venv`.
`--system-site-packages` lets the venv see the apt-installed `pigpio`, `spidev` and `RPi.GPIO`.

```
cd ~/projects/wifire
python3 -m venv --system-site-packages .venv
.venv/bin/pip install -r requirements.txt
```

On a Pi 1, creating the venv takes 2+ minutes, and pip may compile `RPi.GPIO`, `spidev` and `rpi_ws281x` from source. That's normal.

pip may print `Not uninstalling spidev at /usr/lib/python3/dist-packages, outside environment`. That's harmless: the venv gets its own copy and the system package is untouched.

Check:

```
.venv/bin/python -c "import RPi.GPIO, spidev, paho.mqtt, pigpio; print('ok')"
```

`fpctrl` needs paho-mqtt 2.x (`CallbackAPIVersion.VERSION2`). Bookworm's apt package is 1.6.x, which is why the venv is required.

## 3. Files not in git

### `device_config.py`

Per-board and per-fireplace values. Create `~/projects/wifire/device_config.py`:

```python
RAD_EN = 27
PWRGD = 22
GDO0 = 5
GDO2 = 6
BUZZER = 21
XOSC_HZ = 26_000_000
TARGET_FREQ_HZ = 314_973_000
SERIAL_NUMBER = 0xA3D502
CHECKSUM_C1 = 0x7
CHECKSUM_D1 = 0x5
CHECKSUM_C2 = 0x4
CHECKSUM_D2 = 0xD
```

`ccrx.py` imports `GDO0`, `XOSC_HZ` and `TARGET_FREQ_HZ` from this file, so it fails to import without them. Check with:

```
.venv/bin/python -c "import ccrx; print('ok')"
```

GPIO numbers are BCM numbers. On the current HAT:

| Signal | Physical pin | BCM GPIO |
|---|---|---|
| NeoPixel data | 12 | 18 |
| RAD_EN (MCP1727 SHDN) | 13 | 27 |
| PWRGD (MCP1727 power-good) | 15 | 22 |
| Spare breakout ("Header 23") | 16 | 23 |
| CC1101 GDO0 (async serial data) | 29 | 5 |
| CC1101 GDO2 | 31 | 6 |
| Piezo buzzer | 40 (GND on 39) | 21 |

RAD_EN is GPIO27 on this board, not GPIO16. Getting this wrong produces `PWRGD is LOW - LDO did not come up`.

### `fpctrl.env`

Broker settings, read by `fpctrl.py`. At minimum:

```
MQTT_HOST=172.16.187.5
```

To list every variable the daemon reads:

```
grep -n 'os.environ\|getenv' ~/projects/wifire/fpctrl.py | cat
```

Lock it down, since it can hold broker credentials:

```
chmod 600 ~/projects/wifire/fpctrl.env
```

## 4. Install the fpctrl service

```
sudo cp ~/projects/wifire/fpctrl.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now fpctrl
systemctl status fpctrl | cat
```

## 5. npdaemon (NeoPixel status)

`fpctrl` runs without it, logging `npdaemon unreachable` as a warning. Install it for the status LED.

Repo: `git@github.com:chrishem/PiNeopixelDaemon.git`, cloned to `~/projects/npdaemon`.

### Free up the PWM hardware

`rpi_ws281x` drives GPIO18 with PWM, which conflicts with onboard audio. In `/boot/firmware/config.txt`:

```
dtparam=audio=off
```

`snd_bcm2835` can still load with that set, so blacklist it too:

```
echo "blacklist snd_bcm2835" | sudo tee /etc/modprobe.d/snd-blacklist.conf
sudo reboot
```

After the reboot, this should print nothing:

```
lsmod | grep snd_bcm2835
```

### Venv and service

The npdaemon unit's `ExecStart` must match the venv directory name used here (`venv`).

```
cd ~/projects/npdaemon
python3 -m venv --system-site-packages venv
venv/bin/pip install -r requirements.txt
```

Install its unit file the same way as `fpctrl`'s, then:

```
sudo systemctl daemon-reload
sudo systemctl enable --now npdaemon
```

It runs as root (PWM/DMA access) and creates `/run/npdaemon/npdaemon.sock`, owned `tech:tech`, mode 660.

## 6. Verify

### Radio power path

With `fpctrl` stopped:

```
sudo systemctl stop fpctrl
pinctrl set 27 op dh; sleep 1
pinctrl set 22 ip pu; pinctrl get 22
pinctrl set 27 op dl
sudo systemctl start fpctrl
```

`pinctrl get 22` should show `hi`. With RAD_EN high, 3v3RAD measures about 3.27 V.

### End to end

Watch both logs:

```
journalctl -u fpctrl -f
journalctl -u npdaemon -f
```

Then run the smoke test, with someone watching the fireplace, since it will light:

```
cd ~/projects/wifire
./test_fp.sh
```

Expect `Connected to MQTT broker, subscribing to fireplace/set`, commands applied with no `PWRGD` errors, and the fireplace responding. Make sure it's left off.

On first start, `fpctrl` logs `No state file at .../fireplace_state.json - starting from baseline`. That's expected until the first command is applied.

## Troubleshooting

| Error | Cause / fix |
|---|---|
| `ModuleNotFoundError: No module named 'RPi'` | `sudo apt install -y python3-rpi.gpio`, and make sure the venv uses `--system-site-packages` (`include-system-site-packages = true` in `.venv/pyvenv.cfg`). |
| `ModuleNotFoundError: No module named 'device_config'` | Create `device_config.py` (section 3). |
| `MQTT_HOST is not set in .../fpctrl.env` | Create `fpctrl.env` (section 3). |
| `PWRGD is LOW - LDO did not come up` | Wrong `RAD_EN`/`PWRGD` pins in `device_config.py`. Verify with the radio power path check. |
| `npdaemon unreachable ([Errno 2] No such file or directory)` | npdaemon isn't running, so the socket doesn't exist. |

## Known issues

- **NeoPixel stays dark on the Pi 1 B+.** npdaemon and a direct `rpi_ws281x` test both run without errors, but the LED doesn't light. The LED's VDD measures about 5.17 V, while GPIO18's high level is about 3.26 V, below the WS2812B's specified 0.7 × VDD data-high threshold (about 3.6 V). This is the suspected cause. It doesn't affect fireplace control.
- **3v3RAD reads about 1.8 V with the LDO off.** On this board revision, the Pi's live SPI lines back-feed the radio rail through the CC1101's ESD clamp diodes. The TXS0104E isolation buffer in the respin fixes it.
