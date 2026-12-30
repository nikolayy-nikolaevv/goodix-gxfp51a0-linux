# goodix-gxfp51a0-linux

An unofficial, community-developed Linux kernel SPI transport driver (`gxfp51a0.ko`, DKMS-ready) and `libfprint-2-tod` plugin for the **Goodix GXFP51A0** (Milan-SPI / STM32F411) fingerprint sensor, providing native `fprintd`, lock-screen, `sudo`, and Linux Mint **Fingerprints** (`fingwit`) support without replacing system `libfprint` packages or requiring Windows driver binaries.

> **Disclaimer:** This project is an independent open-source Linux interoperability driver and is not affiliated with, endorsed by, or supported by Goodix or Huawei. All trademarks belong to their respective owners.
>
> **AI-Generated Code Notice:** Significant portions of this repository (including code, scripts, and documentation) were generated or assisted by AI coding tools. While it has been verified on the author's Huawei MateBook D 14 (`NBLB-WAX9N`), it is provided **"as is"** without warranty of any kind—please review the source before loading kernel modules or modifying PAM configuration on your system.

## Verified Hardware & Environment

- **Laptop:** Huawei MateBook D 14 (`NBLB-WAX9N`)
- **Sensor:** Goodix `GXFP51A0` (ACPI HID `GXFP51A0`, Chip ID `0x2504`, firmware `GF_ST411SEC_APP_14115`, active sensing area 80×64 / ~2.5×3.2 mm)
- **OS:** Linux Mint 27 (`adrien`, Ubuntu 26.04 `resolute` base)
- **Kernel:** Linux `7.0.0-56-generic` (`x86_64`)
- **Stack:** `fprintd 1.94.5`, `libfprint-2-2 1.95.1+tod1`, `libfprint-2-tod1`, `fingwit`

> **No hardcoded GPIOs:** Unlike board-specific scripts that hardcode `WRTB-WXX9` GPIO numbers, `gxfp51a0.ko` dynamically resolves the IRQ (`ACPI index 0`) and active-HIGH reset (`ACPI index 1`) pins from ACPI `_CRS` via `devm_gpiod_get_index_optional()`, making it portable across MateBook variants with different DSDT pin mappings.

---

## Architecture

```text
ACPI GXFP51A0 (SPI1)
  └─ kernel/gxfp51a0.ko          (DKMS SPI driver -> /dev/gxfp51a0, mode 0600 root:root)
       • Dynamic ACPI _CRS GPIO/IRQ resolution
       • SPI_MODE_0 | SPI_CS_HIGH, 8-bit, mutex-serialized ioctl transfers
       • Storm-free poll()-able level-HIGH IRQ handling
       • S3 suspend/resume PM callbacks + suspend counter
  └─ tod-driver/libfprint-2-tod-1-gxfp51a0.so  (libfprint-2-tod plugin)
       • Milan-SPI outer (0xA0/0xB0) & inner (0xAA - sum) framing
       • 48-byte TLS PSK recovery via 0xF2 boot-staging + AES-128-CBC (cached 0600 in /var/lib/fprint/)
       • OTP CRC8 calibration & 0x90 256-byte sensor config upload
       • OpenSSL TLS 1.2 PSK server (PSK-AES128-GCM-SHA256, non-EMS)
       • 12-bit 88×80 -> 64×80 -> 80×64 decoder & 54th-percentile adaptive DC subtraction
       • Hardware-POPCNT FAST/BRIEF/RANSAC partial-print matcher with pixel-overlap & rotation rescue
       • Warm session retention, dirty-background self-healing, and S3 pause/resume support
  └─ fprintd -> PAM (pam_fingwit / pam_fprintd) -> Lock screen, sudo, Fingwit GUI
```

### Measured Performance (MateBook D 14)
- **Touch → Match latency:** ~470 ms (`~460 ms` SPI capture/decrypt + `8–10 ms` unrotated match, `12–63 ms` pixel/rotation rescue)
- **Matcher throughput:** 60 view comparisons in `~22 ms` (using 64-bit hardware `POPCNT` and fused reciprocal cross-check)

---

## Safety & Important Notes

1. **Firmware safety:** Command `0xF0` (MCU firmware/flash upgrade) is never implemented and is explicitly blocked in the transport layer (`-EPERM`) to prevent bricking the STM32F411 MCU.
2. **Secure Boot:** Check `mokutil --sb-state` before loading out-of-tree kernel modules. If Secure Boot is enabled, sign the DKMS module with an enrolled MOK key (Ubuntu/Mint DKMS automatically signs with `/var/lib/shim-signed/mok/MOK.priv` when enrolled) or disable Secure Boot.
3. **Small-area sensor notice:** The GXFP51A0 active die is only ~2.5×3.2 mm. Enrolling **two finger slots with the same primary finger** at slightly different positions and natural angles significantly improves first-touch recognition rate.

---

## Prerequisites

Install build dependencies and `libfprint-2-tod` headers (Ubuntu 26.04 / Linux Mint 27):

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential \
  "linux-headers-$(uname -r)" \
  dkms \
  meson \
  ninja-build \
  pkg-config \
  libssl-dev \
  libglib2.0-dev \
  libfprint-2-tod-dev \
  fprintd \
  libpam-fprintd \
  mokutil
```

---

## Build & Install

### 1. Clone and build the TOD plugin and diagnostic tools

```bash
git clone https://github.com/nikolayy-nikolaevv/goodix-gxfp51a0-linux.git
cd goodix-gxfp51a0-linux

# Build kernel module (for local verification; install.sh registers it with DKMS)
make -C kernel

# Build standalone hardware probe
make -C tools

# Build libfprint-2-tod plugin and end-to-end capture test
meson setup tod-driver/build tod-driver
ninja -C tod-driver/build
```

### 2. Install (DKMS, udev, systemd drop-in, TOD plugin)

```bash
sudo ./install.sh
```

What `install.sh` installs:
- `/usr/src/gxfp51a0-1.0.0/` — registered & built with DKMS (auto-rebuilds on kernel updates)
- `/etc/modules-load.d/gxfp51a0.conf` — loads `gxfp51a0` at boot
- `/etc/udev/rules.d/70-gxfp51a0.rules` — sets `/dev/gxfp51a0` to `0600 root:root`
- `/usr/lib/x86_64-linux-gnu/libfprint-2/tod-1/libfprint-2-tod-1-gxfp51a0.so` — `libfprint-2-tod` plugin
- `/etc/systemd/system/fprintd.service.d/gxfp51a0.conf` — sets `GXFP51A0_DEVICE=/dev/gxfp51a0` and `DeviceAllow=/dev/gxfp51a0 rw`

### 3. Verify Device Detection & Enroll

```bash
fprintd-list "$USER"
fprintd-enroll
fprintd-verify
```

**Tip:** For higher hit rate on this small sensor, enroll your primary finger into a second slot too (shifting/angling slightly across the fingertip pad):

```bash
fprintd-enroll -f right-middle-finger
```

---

## PAM & Desktop Integration

Always back up `/etc/pam.d/common-auth` first:

```bash
sudo cp -a /etc/pam.d/common-auth /etc/pam.d/common-auth.bak-pre-fprintd
```

### Linux Mint 27 (with built-in **Fingerprints** / `fingwit` app)

Enable Mint's `fingwit` PAM profile (includes keyring unlocking and enables the built-in **Fingerprints** GUI):

```bash
sudo pam-auth-update --package --disable fprintd --enable fingwit
```

Optional — allow 3 fingerprint retries instead of 1 before falling back to password:

```bash
sudo sed -i 's/max-tries=1/max-tries=3/' /usr/share/pam-configs/fingwit
sudo pam-auth-update --package
```

> **Note:** Close the **Fingerprints** (`fingwit`) GUI window when finished managing prints. While open, it holds an exclusive D-Bus `Claim` on the reader, which will cause the lock screen to fall back to password.

### Generic Ubuntu / Debian (without `fingwit`)

```bash
sudo pam-auth-update
# Check "Fingerprint authentication"
```

---

## Diagnostics & Troubleshooting

- **Safe hardware probe** (stop `fprintd` first if running; queries `0xA8` firmware version & resolved ACPI GPIOs):
  ```bash
  sudo systemctl stop fprintd
  sudo ./tools/gxfp51a0_probe --chip-id
  sudo systemctl start fprintd
  ```
- **Standalone TLS + capture test** (stop `fprintd` first so the device isn't busy; saves a preview frame to `/tmp/gxfp_test.pgm`):
  ```bash
  sudo systemctl stop fprintd
  sudo ./tod-driver/build/gxfp51a0_test --capture
  sudo systemctl start fprintd
  ```
- **Live driver logs & match timings:**
  ```bash
  journalctl -u fprintd -n 30 --no-pager
  sudo dmesg | grep -i gxfp51a0
  ```

---

## Repository Layout

```text
.
├── kernel/
│   ├── gxfp51a0.c          # Linux SPI kernel module (ACPI, dynamic GPIO/IRQ, poll, S3 PM)
│   ├── gxfp51a0_uapi.h     # Kernel/userspace ioctl ABI
│   ├── Makefile
│   └── dkms.conf
├── tod-driver/
│   ├── gxfp51a0_tod.c      # libfprint-2-tod FpDevice driver plugin
│   ├── gxfp_proto.{c,h}    # Milan-SPI framing, OTP calibration, 0x90 config, capture recipes
│   ├── gxfp_pmk.{c,h}      # 0xF2 boot-staging factory PMK decrypt & secure cache
│   ├── gxfp_tls.{c,h}      # OpenSSL TLS 1.2 PSK server & AES-128-GCM record decryption
│   ├── gxfp_image.{c,h}    # 12-bit 88×80 -> 80×64 decoder & adaptive DC subtraction
│   ├── goodix_sift.{c,h}   # FAST/BRIEF/RANSAC wrapper
│   ├── fastbrief/sigfm.*   # POPCNT-accelerated FAST/BRIEF/RANSAC partial-print matcher
│   ├── gxfp51a0_test.c     # Standalone end-to-end TLS & capture CLI test
│   └── meson.build
├── tools/
│   ├── gxfp51a0_probe.c    # Safe 0xA8 / 0x82 SPI probe utility
│   └── Makefile
├── udev/
│   └── 70-gxfp51a0.rules   # Least-privilege 0600 root:root udev rule
├── systemd/
│   └── gxfp51a0.conf       # fprintd.service.d drop-in
├── LICENSES/
│   ├── GPL-2.0.txt         # Full GPL-2.0 license text
│   └── LGPL-2.1-or-later.txt # Full LGPL-2.1 license text
├── LICENSE                 # Dual-component licensing summary
├── AGENTS.md               # Guidance and safety invariants for coding agents
├── install.sh              # Full DKMS + TOD + udev + systemd installer
└── uninstall.sh            # Clean uninstaller
```

---

## Uninstall

To cleanly revert all kernel, DKMS, udev, systemd, and TOD plugin changes:

```bash
sudo ./uninstall.sh
```

To also disable PAM fingerprint auth, run `sudo pam-auth-update` and uncheck **Fingwit** / **Fingerprint authentication** (or restore `/etc/pam.d/common-auth.bak-pre-fprintd`).

---

## Credits & References

This driver builds on protocol reverse-engineering, configuration constants, and matching research from the open-source Goodix Linux community:

- [GodsQuantum/Huawei-Matebook-13-Linux](https://github.com/GodsQuantum/Huawei-Matebook-13-Linux) — `GXFP51A0` target configuration, `0xF2` factory PMK recovery, capture recipes, and FAST/BRIEF/RANSAC matcher
- [szlukabence/goodix-fingerprint-spi-linux](https://github.com/szlukabence/goodix-fingerprint-spi-linux) — Milan-SPI wire protocol, checksum rules, TLS-PSK research, and imaging analysis
- Benjamin Allègre ([Sigfrodr](https://github.com/Sigfrodr)), [goodix-fp-dump](https://github.com/goodix-fp-linux-dev/goodix-fp-dump), and [lexakimov](https://github.com/lexakimov/goodix51c0_spi-reversing)

## License

See [LICENSE](LICENSE) for full details:

- Kernel module (`kernel/`): **GPL-2.0** ([LICENSES/GPL-2.0.txt](LICENSES/GPL-2.0.txt)); `kernel/gxfp51a0_uapi.h` uses `GPL-2.0 WITH Linux-syscall-note`
- Userspace protocol, matcher, `libfprint-2-tod` plugin, tools, and scripts (`tod-driver/`, `tools/`, `udev/`, `systemd/`, `install.sh`, `uninstall.sh`): **LGPL-2.1-or-later** ([LICENSES/LGPL-2.1-or-later.txt](LICENSES/LGPL-2.1-or-later.txt))
