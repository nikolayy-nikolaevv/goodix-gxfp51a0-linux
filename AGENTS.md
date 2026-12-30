# AGENTS.md

Guidance for coding agents working in `goodix-gxfp51a0-linux`.

## Project Overview

This repository provides a Linux kernel SPI transport driver and `libfprint-2-tod` plugin for the **Goodix GXFP51A0** (Milan-SPI / STM32F411) fingerprint sensor (ACPI HID `GXFP51A0`, Chip ID `0x2504`, firmware `GF_ST411SEC_APP_14115`, active sensing area 80×64).

- **Verified environment:** Huawei MateBook D 14 (`NBLB-WAX9N`), Linux Mint 27 / Ubuntu 26.04 base, Linux `7.0.0-56-generic` (`x86_64`), `fprintd 1.94.5`, `libfprint-2-tod1`.
- **Licensing (preserve SPDX headers; see `LICENSE` and `LICENSES/`):**
  - `kernel/` — **GPL-2.0** (`kernel/gxfp51a0_uapi.h` uses `GPL-2.0 WITH Linux-syscall-note`)
  - `tod-driver/`, `tools/`, scripts & configs — **LGPL-2.1-or-later**

## Repository Layout

- `kernel/`
  - `gxfp51a0.c` — ACPI SPI driver exposing `/dev/gxfp51a0` (`miscdevice`), dynamic ACPI `_CRS` GPIO/IRQ resolution, mutex-serialized `spi_sync` ioctls, level-HIGH IRQ handling with `poll()`, and S3 suspend/resume PM callbacks (`suspend_count`).
  - `gxfp51a0_uapi.h` — Shared kernel/userspace ioctl ABI (`GXFP51A0_IOC_*`, `GXFP51A0_MAX_XFER_LEN = 32768U`). Keep kernel, `tod-driver/`, and `tools/` in sync when changing this file.
  - `Makefile`, `dkms.conf` — Out-of-tree kbuild and DKMS (`gxfp51a0/1.0.0`) definitions.
- `tod-driver/`
  - `gxfp51a0_tod.c` — `libfprint-2-tod` `FpiDeviceGxfp51a0` (`FP_DEVICE_TYPE_VIRTUAL`, `GXFP51A0_DEVICE` env var, exports `fpi_tod_shared_driver_get_type`). Handles warm session reuse, S3 pause/resume, FDT polling, dirty-background self-healing, 15-stage enrollment, and 3-pass matching.
  - `gxfp_proto.{c,h}` — Milan-SPI framing (`0xA0` plain / `0xB0` TLS), `0xA6` OTP CRC8 validation and calibration, `0x90` 256-byte sensor config patching/upload, `0xF2` boot-staging read, `0xE4` factory sanity check, FDT probe, and background/finger/cleanup capture recipes.
  - `gxfp_pmk.{c,h}` — 48-byte TLS PSK (PMK) recovery from `0xF2` staging (`0x08004000`) with first-byte brute-force recovery and AES-128-CBC decryption, plus `0600` cache at `/var/lib/fprint/.gxfp51a0-pmk`.
  - `gxfp_tls.{c,h}` — OpenSSL custom-BIO TLS 1.2 PSK server (`PSK-AES128-GCM-SHA256`, non-EMS, `@SECLEVEL=0`) and direct AES-128-GCM application-record decryption (`gxfp_tls_decrypt_record`).
  - `gxfp_image.{c,h}` — 12-bit packed (6 bytes → 4 pixels) `88×80` → `64×80` → transposed `80×64` decoder (`GXFP_IMG_PLAINTEXT_LEN = 10573`), 54th-percentile adaptive DC subtraction, and 2–98% `u8` conversion.
  - `goodix_sift.{c,h}` — 1–99% percentile stretch + 3×3 unsharp mask (`4*img - 3*blur`) wrapper around `fastbrief/sigfm`.
  - `fastbrief/sigfm.{c,h}` — Pure-C 2-scale FAST-9 + unsteered BRIEF-256 + 64-bit hardware `POPCNT` (`-mpopcnt`) + Lowe ratio (`0.80`) + single-pass reciprocal cross-check + deterministic 200-iter RANSAC rigid transform + least-squares refinement + pixel-overlap ZNCC/agreement metrics + v3 binary serialization (`SIGM`).
  - `gxfp51a0_test.c` — Standalone end-to-end hardware test CLI (`--capture` writes `/tmp/gxfp_test.pgm`).
  - `meson.build` — Builds `libfprint-2-tod-1-gxfp51a0.so` and `gxfp51a0_test` (`c_std=gnu11`, `warning_level=2`, `buildtype=release`, `-mpopcnt`).
- `tools/`
  - `gxfp51a0_probe.c`, `Makefile` — Minimal safe SPI probe (`--reset`, `--chip-id`, `--speed HZ`), compiled with `-O2 -Wall -Wextra -Werror`.
- `udev/70-gxfp51a0.rules` — Sets `/dev/gxfp51a0` to `0600 root:root`.
- `systemd/gxfp51a0.conf` — `fprintd.service.d` drop-in (`GXFP51A0_DEVICE=/dev/gxfp51a0`, `DeviceAllow=/dev/gxfp51a0 rw`).
- `install.sh`, `uninstall.sh` — Full DKMS + TOD plugin + udev + systemd installer/uninstaller.

## Build, Test, and Install Commands

### Build (no root required)

```bash
# Kernel module
make -C kernel

# Safe SPI probe utility
make -C tools

# libfprint-2-tod plugin + standalone test binary
meson setup tod-driver/build tod-driver   # first-time setup only
ninja -C tod-driver/build
```

Clean build outputs:

```bash
make -C kernel clean
make -C tools clean
rm -rf tod-driver/build
```

### Hardware & Integration Tests (root required on target hardware)

Stop `fprintd` before running direct `/dev/gxfp51a0` utilities so the device is not contended:

```bash
# Safe firmware/chip-id query
sudo systemctl stop fprintd
sudo ./tools/gxfp51a0_probe --chip-id

# End-to-end PMK + OTP + 0x90 config + TLS + capture + keypoint test
sudo ./tod-driver/build/gxfp51a0_test --capture
sudo systemctl start fprintd
```

Install / uninstall on the host (`install.sh` expects `tod-driver/build/libfprint-2-tod-1-gxfp51a0.so` to be built first):

```bash
sudo ./install.sh
sudo ./uninstall.sh
```

Live diagnostics:

```bash
fprintd-list "$USER"
fprintd-enroll
fprintd-verify
journalctl -u fprintd -n 30 --no-pager
sudo dmesg | grep -i gxfp51a0
```

## Non-Negotiable Safety & Hardware Invariants

1. **Never implement or transmit command `0xF0` (MCU firmware/flash upgrade).** Both `gxfp_write_frame()` (`tod-driver/gxfp_proto.c`, returns `-EPERM`) and `send_frame()` (`tools/gxfp51a0_probe.c`) explicitly refuse `0xF0`. Never bypass or remove this check; bad flash writes can permanently brick the STM32F411 MCU.
2. **Never hardcode platform GPIO numbers.** `kernel/gxfp51a0.c` resolves GPIOs from ACPI `_CRS` via `devm_gpiod_get_index_optional()` (`index 0` = IRQ `GpioInt`, level active-HIGH; `index 1` = Reset `GpioIo`, output active-HIGH where `0` = running and `1` = reset asserted).
3. **Preserve Milan-SPI bus and framing rules:**
   - Bus config: `SPI_MODE_0 | SPI_CS_HIGH`, 8 bits/word, max 10 MHz in kernel (`1 MHz` default in userspace).
   - Outer header: `[type, len_lo, len_hi, (b0+b1+b2) & 0xFF]` followed by a **mandatory 2 ms delay** before the body transfer.
   - Inner plain body checksum: `(uint8_t)(0xAAU - sum(bytes))`.
   - TLS transport: emit **exactly one TLS record per `0xB0` SPI frame** (`bio_write_cb` in `tod-driver/gxfp_tls.c`).
4. **Maintain level-HIGH IRQ storm protection.** `gxfp51a0_isr` masks the IRQ immediately via `disable_irq_nosync()` and wakes `irq_wq`. The IRQ is only re-enabled once the line returns LOW (`GXFP51A0_IOC_WAIT_IRQ` with `want_level=0`, `gxfp51a0_poll()`, reset, or resume). Keep `irq_masked` / `irq_lock` transitions balanced.
5. **Respect TLS sequence numbering & deferred cleanup.**
   - `gxfp_tls.c` decrypts application records directly via AES-128-GCM with `read_seq` starting at `1` (Client Finished = `0`). Every `0x20` image record sent by the MCU must be decrypted to keep `read_seq` synchronized.
   - In `gxfp51a0_tod.c`, `verify`/`identify` defers `gxfp_run_cleanup_recipe()` (`cleanup_pending = TRUE`) so match results return immediately, then drains the cleanup frame before the next FDT poll or retry. Do not break this handoff or `read_seq` will desync and subsequent decrypts will fail.
6. **Protect secrets and biometric buffers.**
   - Keep `/dev/gxfp51a0` at `0600 root:root` and `/var/lib/fprint/.gxfp51a0-pmk` at `0600` owned by `geteuid()`.
   - Always cleanse PMK, TLS key/nonce/AAD, decrypted plaintext frames, and temporary pixel buffers using `OPENSSL_cleanse()` / `gx_secure_clear()` / `memset()`.
   - Never log raw PMK bytes or raw fingerprint pixel rasters.

## Key Implementation Details & Gotchas

- **Warm session retention & S3 PM:** `gxfp_dev_close()` intentionally leaves the TLS session and background frame alive for fast unlocks. Teardown happens in `gxfp_dev_suspend()`, `gxfp_finalize()`, on capture/cleanup failure, or when `gxfp_transport_check_suspended()` observes a kernel `suspend_count` change.
- **Dirty-background self-healing:** Never overwrite `fdt_base` or `clean_bg` while a finger is resting on the sensor (`__builtin_popcount(tf & 0x3FU) != 0 || fdt_mean(zones) < 325`). When `bg_dirty` is set, `capture_step_thread()` recaptures a clean background as soon as the sensor is clear.
- **Threading in `gxfp51a0_tod.c`:** All blocking hardware I/O runs inside `GTask` worker threads protected by `self->hw_lock`. Never run blocking SPI/FDT loops on the GLib main loop.
- **Enrolled print ABI compatibility:** `fastbrief/sigfm.c` serializes views with magic `0x4D474653` (`"SIGM"`) and `SIGFM_VERSION = 3` (header + keypoints + 32-byte BRIEF descriptors + 80×64 normalized raster for pixel-overlap/rotation rescue). Changing the binary format or `init_brief_pattern()` breaks existing enrolled templates in `/var/lib/fprint/`.
- **Matching pipeline (`gxfp51a0_tod.c`):** Threshold is `GXFP_MATCH_THRESHOLD = 7` RANSAC inliers across 15 enrolled views (`GXFP_ENROLL_STAGES`). Matching proceeds in 3 passes: (1) unrotated RANSAC score, (2) pixel-overlap rescue (score 4–6, overlap ≥ 1200, ZNCC ≥ 0.700, sign agreement ≥ 0.820), (3) rotation rescue at `±6°, ±12°, ±18°` (score ≥ 7, overlap ≥ 1200, ZNCC ≥ 0.650, agreement ≥ 0.800).
- **Architecture & compiler assumptions:** `tod-driver/meson.build` hardcodes `-mpopcnt` and `tod_dir = '/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1'`. `tools/Makefile` builds with `-Werror`. Keep all targets warning-free.
- **Git hygiene:** `.gitignore` excludes kbuild artifacts (`kernel/*.ko`, `kernel/*.o`, `kernel/*.mod*`, `kernel/.*.cmd`, `kernel/Module.symvers`, `kernel/modules.order`), `tools/gxfp51a0_probe`, and `tod-driver/build/`. Keep build outputs untracked.
