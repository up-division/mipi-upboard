# GMSL cameras on UP Xtreme PTL (UPX-PTL01)

GMSL2 camera support for UP Xtreme PTL, which uses the Intel Panther Lake IPU7.
The UP-PTL-CSI adapter board carries two MAX96724 deserializers (CRD1 and CRD2),
four cameras each, so eight cameras can run at the same time.

| | |
|---|---|
| Board | UP Xtreme PTL (UPX-PTL01), Intel Panther Lake IPU7 |
| Adapter | UP-PTL-CSI, 2 x MAX96724, 4 GMSL2 links each |
| Camera | Sensing SG3S-ISX031C-GMSL2F (ISX031 sensor + MAX96717F serializer, GMSL2 3 Gbps) |
| Image | 1920x1536 UYVY, 30 fps per camera |
| Tested on | Ubuntu 26.04, kernel 7.0.0-43-generic |
| Video nodes | CRD1: `/dev/video0`-`3`, CRD2: `/dev/video16`-`19` |

Ubuntu ships no ISX031 or MAX9x driver, so the whole stack is built out of tree
from the sources in `driver/`.

## Contents

| Path | What it is |
|---|---|
| `driver/` | Complete, buildable driver sources: IPU7 (`ipu7/`), IPU ACPI (`acpi/`), SerDes (`max9x/`), sensor (`isx031/`) |
| `package/` | Installer: `gmsl-camera/` (install.sh, uninstall.sh, the `gmsl_camera` command, systemd service) and `make_package.sh`, which builds the release tarball |
| `patches/` | Unified diffs of every file changed against upstream, with an explanation of each change |
| `tools/` | Bring-up and debug scripts: I2C register dumps, GMSL link tests, stream diagnostics, bus scan |

## Quick start

```bash
cd package
./make_package.sh                      # builds package/out/gmsl-camera-<ver>.tar.gz
cd out/gmsl-camera
./install.sh --dry-run                 # check the machine, change nothing
sudo ./install.sh                      # builds the modules here, installs to /opt/gmsl
```

Reboot, then:

```bash
gmsl_camera check                      # drivers, deserializers, every GMSL link
gmsl_camera                            # pick cameras to open, one window each with FPS
```

The installer needs no network connection: it builds from the source it carries,
using the kernel headers and compiler already on the machine. BIOS settings,
hot-plug behaviour and troubleshooting are in
[`package/gmsl-camera/README.md`](package/gmsl-camera/README.md) and in
`docs/md/upx_ptl_gmsl_setup.md`.

## Upstream sources and changes

| Part | Upstream |
|---|---|
| `driver/ipu7/` | Linux kernel v7.0, `drivers/staging/media/ipu7` |
| `driver/acpi/`, `driver/include/media/` | [intel/ipu7-drivers](https://github.com/intel/ipu7-drivers), tag `20261112_0356_536` |
| `driver/max9x/`, `driver/isx031/` | [edge-microvisor-toolkit](https://github.com/open-edge-platform/edge-microvisor-toolkit) kernel patches, commit `6b26a4e` |

Eight files were changed; the rest are unmodified copies. Each changed file
carries a modification notice, and `patches/` holds the diff and the reason for
every change. In short: GMSL2 3 Gbps, the real MAX96717F device id, out-of-bounds
array writes that panicked the kernel, I2C address translation behind the
serializer, the stream id the serializer actually sends, default routing for four
links (this kernel's videodev has the streams API disabled), UYVY colorimetry so
GStreamer accepts the nodes, and hot-plug.

## Licence

The drivers are GPL-2.0, copyright their original authors (Intel Corporation,
D3 Engineering, Define Design Deploy Corp); the original copyright and SPDX lines
are kept. The scripts added here are GPL-2.0, copyright AAEON Technology Inc.
