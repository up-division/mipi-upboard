# mipi-upboard

MIPI and GMSL camera support for UP platforms, using the native Intel IPU
drivers from the Linux kernel. The repository holds the out-of-tree kernel
drivers, ready-to-run demo scripts and the documentation needed to bring
cameras up on a UP board.

For support of the Intel PSYS driver, please contact your camera manufacturer
or us at <https://up-board.org/contact-us/>.

## Supported platforms

| Product | Model | IPU | Kernel | Cameras |
|---|---|---|---|---|
| UP Xtreme i12 | UPX-ADLP01 | IPU6 | 6.17 | MIPI, GMSL |
| UP Xtreme i14 | UPX-MTL01 | IPU6 | 6.17 | MIPI, GMSL |
| UP Xtreme ARL | UPX-ARL01 | IPU6 | 6.17 | MIPI, GMSL |
| UP Squared Pro 7000 | UPN-ADLN01 | IPU6 | 6.17 | MIPI |
| UP Squared i12 | UPS-ADLP01 | IPU6 | 6.17 | MIPI |
| UP Xtreme PTL | UPX-PTL01 | IPU7 | 7.0 | GMSL |

## Supported cameras

**MIPI CSI-2 sensors** (IPU6 platforms): AR0234, OV5647, IMX219, IMX477, IMX708

**GMSL2 cameras**, connected through a MAX96724 deserializer:

| Camera | Sensor + serializer | Resolution | Platforms |
|---|---|---|---|
| Sensing SG3S-ISX031C-GMSL2F | ISX031 + MAX96717F | 1920x1536 | UP Xtreme i12, i14, ARL, PTL |
| Sensing SG8S-AR0820C-5300-G2A-H | AR0820C | 3840x2160 | UP Xtreme i12, i14, ARL |

## Repository layout

| Path | Contents |
|---|---|
| `upmipi/` | Out-of-tree driver tree for IPU6 platforms: Intel IPU6 driver, MIPI sensor drivers, GMSL drivers, and `env_setup.sh` to build and install them |
| `upmipi/drivers/media/i2c/gmsl/` | GMSL drivers for IPU6 platforms (MAX96724) |
| `upmipi/drivers/media/i2c/gmsl/aaeon_upx_ptl/` | Self-contained GMSL package for UP Xtreme PTL (IPU7): drivers, installer, patches and debug tools |
| `demos/mipi/` | MIPI camera demo: live view, photo and recording |
| `demos/gmsl/OneCam/` | GMSL demo for one camera, with optional software ISP |
| `demos/gmsl/EightCam/` | GMSL demo showing eight cameras in one grid |
| `docs/md/` | Setup, application, debug and I2C guides |
| `docs/datasheets/` | Board, camera and SerDes datasheets |
| `docs/i2c_scripts/` | Reference I2C register scripts from the camera vendor |

## Getting started

Pick the section that matches your board. Check the kernel version first; the
drivers are built for the running kernel.

```bash
cat /etc/os-release
uname -r
```

> After the cameras work, hold the kernel packages. An automatic kernel update
> boots a kernel the drivers were not built for, and the cameras disappear.

### MIPI cameras (IPU6 platforms)

Build and install the drivers, then reboot:

```bash
cd upmipi
./env_setup.sh
```

Run a camera:

```bash
cd demos/mipi
./live_stream.sh 'ov5647' 0 0 1296x972 SBGGR10_1X10 live
```

Arguments are `[DeviceName] [Port] [ISYS Capture Channel] [Resolution] [Format] [Mode]`,
where mode is `live`, `picture` or `record`. Run the script without arguments
for more examples.

### GMSL cameras (IPU6 platforms)

The same driver tree covers GMSL, so install it as above with
`upmipi/env_setup.sh`, then follow
[docs/md/driver_setup.md](docs/md/driver_setup.md) for the BIOS settings and
link checks. To stream:

```bash
cd demos/gmsl/OneCam
./live_stream.sh 4 35 "isx031"            # one camera
cd ../EightCam && sudo ./start_8cams.sh   # eight cameras in a grid
```

### GMSL cameras on UP Xtreme PTL (IPU7)

UP Xtreme PTL uses IPU7 and has its own self-contained package. It does **not**
use `upmipi/env_setup.sh`.

```bash
cd upmipi/drivers/media/i2c/gmsl/aaeon_upx_ptl/package
./make_package.sh
cd out/gmsl-camera
./install.sh --dry-run      # check the machine, change nothing
sudo ./install.sh           # builds the modules here, installs to /opt/gmsl
```

Reboot, then:

```bash
gmsl_camera check           # drivers, deserializers and every GMSL link
gmsl_camera                 # pick cameras to open, one window each with FPS
```

The installer needs no network connection, and `gmsl_camera doctor` collects a
report when something is wrong. BIOS settings and troubleshooting are in
[docs/md/upx_ptl_gmsl_setup.md](docs/md/upx_ptl_gmsl_setup.md).

## Documentation

| Document | Contents |
|---|---|
| [driver_setup.md](docs/md/driver_setup.md) | GMSL driver setup on IPU6 platforms: tools, BIOS, build, port mapping, I2C addresses |
| [upx_ptl_gmsl_setup.md](docs/md/upx_ptl_gmsl_setup.md) | GMSL on UP Xtreme PTL (IPU7): BIOS settings, install, use, hot-plug, troubleshooting |
| [gmsl_camera_application_guide.md](docs/md/gmsl_camera_application_guide.md) | How an image travels from the camera to the display; ISYS, PSYS and media-ctl |
| [debug_gmsl.md](docs/md/debug_gmsl.md) | Debugging: I2C bus checks, expected addresses, media topology |
| [manual_i2c.md](docs/md/manual_i2c.md) | Driving the SerDes by hand over I2C |

The wiki has the installation and user manual:
<https://github.com/up-division/mipi-upboard/wiki>

---------------
