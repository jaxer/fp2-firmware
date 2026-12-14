# Development

Everything goes through `python3 project.py`; `--help` lists options. Only `bench`,
`radar helper install|inspect|dump` and `radar upload --execute` touch a device.

## Setup

Python 3.13+, a C/C++17 compiler, Node 24, and [uv](https://docs.astral.sh/uv/) for the pinned
ESPHome.

```sh
python3 -m venv .tools/host-env && . .tools/host-env/bin/activate
pip install -r tools/build/requirements.txt
```

`.tools/` is git-ignored: toolchains, build output, recordings, private inputs.

## Checks

| Command | What it does |
| --- | --- |
| `project.py test [pytest args]` | Host tests in `tests/`. Tests that need the Arm toolchain, `unicorn` or the TI GTRACK sources skip when those are missing |
| `project.py sim` | Runs the radar sources natively on modelled scenes and compares with `sim/baseline.json`. Update the baseline only for an intended behaviour change |
| `project.py card install`, `card test`, `card build`, `card ui` | Card dependencies, unit tests, bundle, browser tests (`card ui` needs `ha-card/node_modules/.bin/playwright install chromium --only-shell`) |
| `project.py esp32 compile [--profile normal\|recovery]` | Compiles the ESPHome component with placeholder secrets (the recovery profile with a synthetic radar firmware, so the updater is always compiled). The image is not for flashing |
| `project.py esp32 build -- --radar-recovery --radar-firmware FILE` | Real recovery image that carries `radar-firmware.bin` ([radar.md](radar.md#update-over-wi-fi)); fails if it no longer fits the factory OTA slot |
| `project.py esp32 build -- … --seed --name N --friendly-name F` | Adds `secrets.yaml` and the names as onboarding seeds, for moving a unit off a credential-baked build ([onboarding.md](onboarding.md)). Never publish it |
| `project.py release -- --version X` | The released files, as the release workflow builds them |

## Radar toolchains

| Core | Compiler |
| --- | --- |
| MSS (Cortex-R4F), loader | Arm GNU Toolchain 13.3.Rel1 |
| DSS (C674x) | TI C6000 CGT 8.3.13, run in a pinned Debian linux/amd64 container (needs Docker) |
| Sleep tracker | TI GTRACK sources, downloaded and checked against pinned digests |

```sh
python3 project.py toolchains acquire --ti-installer PATH --accept-ti-license
python3 project.py toolchains verify
```

Download the TI 8.3.13 Linux installer yourself, or pass `--adopt-ti DIR`.

## Radar build

```sh
python3 project.py build all          # loader, three MSS and three DSS images
python3 project.py package --vendor-bundle BUNDLE
```

`package` needs the radio (BSS) firmware, which is TI's binary and is not distributed here.
`project.py radar vendor-bundle BACKUP --output BUNDLE` extracts it from your own ESP32 flash
backup. Installing the result is described in [radar.md](radar.md).

`project.py identity --vendor-bundle BUNDLE --output A.json` records the hash of every product
artifact; `project.py compare A.json B.json` compares two records (proves a refactoring left the
images unchanged). Compile and link order is part of the build: `tools/build/sources.json`, `ti.json`,
`commands.json`.

## Bench

`project.py bench --device PROFILE …` drives one explicitly named unit. The profile is a private JSON
file; [bench.example.json](bench.example.json) shows the keys. `--dry-run` prints the plan. Diagnostic
builds (`FP2_RADAR_CAPTURE*`, `FP2_RADAR_BENCH*`, `FP2_SLEEP_BENCH_*`) are never product images.

## Releasing

One version covers the cards and the firmware. Set `version` in `ha-card/package.json` and
`package-lock.json`, merge, push a matching tag (`v0.3.0`). The release workflow runs the host tests,
builds the radar firmware from the pinned public vendor bundle with the pinned Arm and TI compilers,
builds the generic ESP32 image that embeds it, and publishes `fp2-local-card.js`, `fp2-esp32.bin`,
`radar-firmware.bin`, `manifest.json` (read by each unit's **Firmware release** update entity), both build
records and `SHA256SUMS`. Run it by hand (`workflow_dispatch`) to build the same files as an artifact
without publishing. Locally: `python3 project.py release -- --version X --allow-dirty`. Radar images
are byte-identical only for the same toolchain host: the Arm archives for Linux and macOS order
`libm.a` differently, which moves those functions (same code, other addresses).

## Contributing

- Run `project.py test` before a change; add `card test` for cards and `sim` for radar changes.
- Tests never touch hardware; use small synthetic fixtures.
- Never commit recordings, zone maps, credentials, flash dumps or vendor images.
- A protocol change states the firmware version it was observed on and what remains uncertain.
- A build, an ACK or a reset is not proof that something works; say what was observed on hardware.

## Security

Device backups, flash dumps, Wi-Fi credentials, API keys, OTA passwords and recordings are private,
even when git-ignored. The radar monitor is a memory read/write interface on the internal UART; never
expose the UART bridge to a network. Report a vulnerability as an issue with a non-sensitive summary;
attach no dumps or configuration exports.
