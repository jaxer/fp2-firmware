# Install the ESP32 firmware

The first install is wired; later updates go over Wi-Fi. Supported: 16 MiB flash, secure boot and
flash encryption disabled, and a bootloader and partition table that `project.py esp32 install-plan`
accepts. Do not bypass its refusal.

Needs a 3.3 V USB-to-serial adapter with DTR and RTS, five wires, soldering tools, Python 3.13,
[uv](https://docs.astral.sh/uv/), `make` and a C++ compiler. Run commands from the repository root.

## 1. Wire the adapter

Unplug the FP2, remove the four rubber plugs and four screws on the back, open the case. Solder
points: the annotated diagram (not the photograph with wires) in
[hansihe's guide](https://github.com/hansihe/esphome_fp2/blob/main/FLASHING.md#connecting-wires).
Leave the adapter's power pin disconnected; power the FP2 from its own USB connector.

| Adapter | FP2 |
| --- | --- |
| GND | GND |
| RX | TX |
| TX | RX |
| DTR | GPIO0 |
| RTS | RST / EN |

## 2. Back up the factory flash

```sh
FP2_PORT=/dev/ttyUSB0   # macOS: /dev/cu.usbserial-*
uv run --with esptool==5.6.0 esptool --chip esp32 --port "$FP2_PORT" get-security-info
mkdir -p .tools
uv run --with esptool==5.6.0 esptool --chip esp32 --port "$FP2_PORT" --baud 115200 read-flash 0 0x1000000 .tools/factory.bin
```

Stop if secure boot or flash encryption is enabled. The backup must be exactly 16 MiB and is the only
way back to the factory firmware: keep a second private copy. It does not contain the radar's flash.

## 3. Download

Take `fp2-esp32.bin` and `SHA256SUMS` from the
[latest release](https://github.com/jaxer/fp2-firmware/releases/latest) into `.tools/release/` and check
them with `shasum -a 256 -c SHA256SUMS --ignore-missing`. The image is the same for every unit: it holds
no network, key or password, and embeds the radar firmware. GitHub Actions builds it from the tagged
source (`.github/workflows/release.yml`); `python3 project.py release -- --version X` repeats the build.

## 4. Flash

```sh
python3 project.py esp32 install-plan .tools/factory.bin --app .tools/release/fp2-esp32.bin   # prints "offset"
uv run --with esptool==5.6.0 esptool --chip esp32 --port "$FP2_PORT" --baud 115200 write-flash OFFSET .tools/install/app.bin
uv run --with esptool==5.6.0 esptool --chip esp32 --port "$FP2_PORT" --baud 115200 verify-flash OFFSET .tools/install/app.bin
```

**Never write this image at offset 0 and never run an erase command.** Only the app slot is written;
bootloader, partition table, NVS and calibration stay. `install-plan` writes `app.bin`, `plan.json`
and `restore-app.bin` (the slot's previous contents) to `.tools/install/`, which must not exist yet.

## 5. Wi-Fi and Home Assistant

On first start the image takes over the Wi-Fi network the factory firmware used. Without one, or when
that network is gone, it opens the hotspot **FP2 Setup**: join it, and the captive portal asks for the
network ([onboarding.md](onboarding.md)). The unit is then `fp2-XXXXXX.local` (the last six MAC digits).

Home Assistant discovers it; adding it stores a new API encryption key on the unit. Allow the device to
perform Home Assistant actions (the live target map needs it), then set up [the cards](home-assistant.md).
Disconnect the adapter, power the FP2 from USB alone, check it comes back online, close the case. The
zone editor also needs the optional radar helper ([radar.md](radar.md#first-install)).

## Updates

The **Firmware release** update entity offers each new release and installs it over HTTPS (the image's MD5 comes
from the release manifest, the server certificate is checked). The unit needs outbound HTTPS to
`github.com` and its download hosts; on a network that blocks it, the entity shows no version and
updates go over the native OTA. The **Radar firmware** update entity then
offers the radar firmware it carries. Settings survive both; each release migrates them
([onboarding.md](onboarding.md#settings-and-migrations)).

Own builds go over the native OTA, which stays closed until the owner sets a password with the
`set_ota_password` action. Then:

```sh
python3 project.py esp32 build -- --radar-recovery
FP2_OTA_PASSWORD=... uv run --python 3.13 --with esphome==2026.8.2 esphome upload \
  esp32/profiles/fp2-radar-recovery.yaml --device fp2-XXXXXX.local
```

## Restore the factory firmware

Wire the adapter as in step 1 and write the full backup back:

```sh
uv run --with esptool==5.6.0 esptool --chip esp32 --port "$FP2_PORT" --baud 115200 write-flash 0 .tools/factory.bin
```

Use only the backup of this same unit. Before the first Wi-Fi update, writing
`.tools/install/restore-app.bin` at the same `OFFSET` is enough; after one, only the full backup
restores the unit. This does not undo radar-chip changes ([radar.md](radar.md)).
