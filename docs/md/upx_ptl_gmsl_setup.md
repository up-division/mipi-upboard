# <b> UP Xtreme PTL GMSL Camera Setup Guide </b>

This guide covers GMSL2 cameras on **UP Xtreme PTL (UPX-PTL01)**, which uses the
Intel Panther Lake **IPU7**. For the older UP Xtreme ADL / IPU6 platform, see
[driver_setup.md](driver_setup.md) instead.

| | |
|---|---|
| Board | UP Xtreme PTL (UPX-PTL01) |
| Adapter | UP-PTL-CSI, two MAX96724 deserializers (CRD1, CRD2), four GMSL2 links each |
| Camera | Sensing SG3S-ISX031C-GMSL2F (ISX031 + MAX96717F, GMSL2 3 Gbps) |
| Operating system | Ubuntu 26.04 |
| Kernel | 7.0.0-43-generic (other kernels: the drivers are rebuilt at install time) |
| Image | 1920x1536 UYVY, 30 fps per camera |
| Video nodes | CRD1 `/dev/video0`-`3`, CRD2 `/dev/video16`-`19` |

Sources and installer:
`upmipi/drivers/media/i2c/gmsl/aaeon_upx_ptl/`

---

## <b> 1. Requirements </b>

Check the system first:

```bash
cat /etc/os-release
uname -r
```

> **Lock the kernel version**
>
> The drivers are built for the running kernel. After the cameras work, hold the
> kernel packages so an automatic update does not boot a kernel the drivers were
> not built for. If the GMSL messages disappear from `dmesg`, check `uname -r`
> first; after a kernel update run `sudo gmsl_camera rebuild` and reboot.

To build the drivers:

```bash
sudo apt install -y build-essential linux-headers-$(uname -r)
```

To run the cameras (normally already present on Ubuntu Desktop):

```bash
sudo apt install -y v4l-utils psmisc i2c-tools \
  python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-tools \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good
```

The installer names the exact packages if any is missing, so it can also be run
first to find out what the machine needs.

---

## <b> 2. BIOS Configuration </b>

Enter the BIOS setup at power-on. All camera items are under
`System Agent (SA) Configuration`. Press **F4** to save and exit.

**Secure Boot must be disabled** (Security page); the out-of-tree modules are
not signed.

### <b> 2.1 IPU and Control Logic </b>

```
System Agent (SA) Configuration -> IPU Device                                    [Enabled]
System Agent (SA) Configuration -> MIPI Camera Configuration -> CVF Support      [Disabled]

System Agent (SA) Configuration -> MIPI Camera Configuration -> Control Logic 1  [Enabled]
    Control Logic Type              [Discrete]
    CRD Version                     [CRD-D]
    Input Clock                     [19.2 MHz]
    PCH Clock Source                [IMGCLKOUT_0]
    Number of GPIO Pins             4

System Agent (SA) Configuration -> MIPI Camera Configuration -> Control Logic 2  [Enabled]
    Control Logic Type              [Discrete]
    CRD Version                     [CRD-D]
    Input Clock                     [19.2 MHz]
    PCH Clock Source                [IMGCLKOUT_1]
    Number of GPIO Pins             4

System Agent (SA) Configuration -> MIPI Camera Configuration -> Control Logic 3  [Disabled]
System Agent (SA) Configuration -> MIPI Camera Configuration -> Control Logic 4  [Disabled]
```

Leave the GPIO pin entries of Control Logic 1 and 2 at their defaults. The
cameras themselves use `No Control Logic` (see below): the deserializers have
their own 25 MHz crystal and power-up circuit, and the drivers control the
cameras over I2C.

### <b> 2.2 Camera1 (CRD1) and Camera2 (CRD2) </b>

```
System Agent (SA) Configuration -> MIPI Camera Configuration -> Camera1  [Enabled]
System Agent (SA) Configuration -> MIPI Camera Configuration -> Camera2  [Enabled]
System Agent (SA) Configuration -> MIPI Camera Configuration -> Camera3  [Disabled]
System Agent (SA) Configuration -> MIPI Camera Configuration -> Camera4  [Disabled]
```

| Item | Camera1 (CRD1) | Camera2 (CRD2) |
|---|---|---|
| Sensor Model | [User Custom] | [User Custom] |
| Custom HID | INTC031M | INTC031M |
| Lanes Clock division | [4 4 2 2] | [4 4 2 2] |
| CRD Version | [CRD-D] | [CRD-D] |
| GPIO control | [No Control Logic] | [No Control Logic] |
| Camera position | [Back] | [Back] |
| Flash Support | [Disabled] | [Disabled] |
| Privacy LED | [Driver default] | [Driver default] |
| Rotation | **[0]** | **[180]** |
| PhyConfiguration | **[CPHY]** | **[CPHY]** |
| PPR Value | 2 | 2 |
| PPR Unit | 4 | 4 |
| Camera module name | MAX96724 | MAX96724 |
| MIPI port | **0** | **2** |
| LaneUsed | [x4] | [x4] |
| MCLK | 19200000 | 19200000 |
| EEPROM Type | [ROM_NONE] | [ROM_NONE] |
| VCM Type | [VCM_NONE] | [VCM_NONE] |
| Number of I2C Components | 3 | 3 |
| I2C Channel | **[I2C0]** | **[I2C1]** |
| Device 0: I2C Address / Device Type | 27 / [Sensor] | 27 / [Sensor] |
| Device 1: I2C Address / Device Type | 44 / [Sensor] | 44 / [Sensor] |
| Device 2: I2C Address / Device Type | **58** / [Sensor] | **54** / [Sensor] |
| Customize Device1/2/3 ID Number | 17 / 18 / 19 | 17 / 18 / 19 |
| Flash Driver Selection | [Disabled] | [Disabled] |

Values in **bold** differ between the two cameras or are easy to get wrong.

### <b> 2.3 What the fields mean for GMSL </b>

The IPU ACPI driver reuses several camera fields for the deserializer:

| Item | Meaning for GMSL |
|---|---|
| Custom HID `INTC031M` | ISX031 camera behind a MAX96724 deserializer |
| Camera module name | Deserializer chip (MAX96724) |
| I2C Channel | Host I2C bus of the deserializer (CRD1 = I2C0, CRD2 = I2C1) |
| Device 0 = 27 | Deserializer address (0x27) |
| Device 1 = 44 | First serializer address (0x44; links B-D use 0x45-0x47) |
| Device 2 = 54 / 58 | First sensor address (links B-D use the next three addresses) |
| MIPI port | IPU CSI-2 port (CRD1 = 0, CRD2 = 2; only 0-3 are valid) |
| Rotation | Deserializer CSI output port x 90 (0 = PHY0 for CRD1, 180 = PHY2 for CRD2) |
| PhyConfiguration | The adapter is wired as C-PHY; D-PHY does not work |
| LaneUsed | CSI lanes between sensor and serializer (x4) |
| PPR Value | CSI lanes (trios) between deserializer and IPU (2) |
| PPR Unit | GMSL links per deserializer (4) |

Two things that will otherwise cost hours:

* **Camera1 must use sensor address 58.** Address 0x54 on I2C0 belongs to the
  ADC081C on the main board, and the clash stops all four CRD1 cameras.
* **Both deserializers answer at 0x27**, so they must sit on different host
  buses; the CRD2 deserializer is wired to I2C1.

---

## <b> 3. Installation </b>

```bash
cd upmipi/drivers/media/i2c/gmsl/aaeon_upx_ptl/package
./make_package.sh
cd out/gmsl-camera
./install.sh --dry-run        # check only, change nothing
sudo ./install.sh
```

The installer checks the platform, Secure Boot, the IPU, the BIOS camera
entries, the packages and the build tools, builds the modules for the running
kernel (about a minute) and installs to `/opt/gmsl` with the command
`/usr/local/bin/gmsl_camera`. It asks whether to load the drivers at every boot;
`--autoload` or `--manual` answer that in advance. No network connection is
needed.

Reboot afterwards. In manual mode, load the drivers once per boot:

```bash
sudo gmsl_camera load
```

> Load the drivers only once per boot. Unloading them can reset this platform,
> so reboot instead of reloading.

To remove everything:

```bash
sudo /opt/gmsl/uninstall.sh
```

---

## <b> 4. Using the cameras </b>

| Command | Purpose |
|---|---|
| `gmsl_camera` | Interactive menu: list cameras, open one, several or all |
| `gmsl_camera list` | List the cameras and their state |
| `gmsl_camera all` | Open every connected camera, each in its own window |
| `gmsl_camera 1 3` | Open cameras 1 and 3 |
| `gmsl_camera check` | Check drivers, deserializers and every GMSL link |
| `gmsl_camera status` | Installation and boot auto-load state |
| `gmsl_camera doctor` | Run all checks and save `~/gmsl-report.txt` |
| `sudo gmsl_camera load` | Load the drivers (once per boot) |
| `sudo gmsl_camera autoload on\|off` | Turn boot auto-load on or off |
| `sudo gmsl_camera rebuild` | Rebuild the drivers after a kernel update |

Each window shows the camera name and the measured frame rate. When more than
one camera is opened, all windows are shown side by side (GNOME Activities
overview, as the Super key does); `GMSL_OVERVIEW=0` turns that off. Open cameras
as a normal user, not with sudo.

Other applications can use `/dev/videoN` directly once `gmsl_camera` has
configured the pipeline, for example:

```bash
gst-launch-1.0 v4l2src device=/dev/video0 ! \
  video/x-raw,format=UYVY,width=1920,height=1536 ! videoconvert ! autovideosink
```

---

## <b> 5. Hot-plug </b>

`gmsl_camera check` reports one state per GMSL link:

| State | Meaning | What to do |
|---|---|---|
| connected | Camera ready | - |
| disconnected | Camera was unplugged after the drivers loaded | Plug it in, wait 2-3 s, reopen the window |
| new | Camera plugged into a link that was empty when the drivers loaded | Reboot |
| empty | No camera | Check the cable and the FAKRA connector |

A link that already had a camera when the drivers were loaded recovers by
itself: the deserializer re-maps the serializer address and re-initialises the
camera in a few milliseconds. A link that was empty gets no media node until the
drivers are loaded again, which on this platform means a reboot.

---

## <b> 6. Troubleshooting </b>

Every command prints a `Next step:` line when something is wrong.

| Problem | Next step |
|---|---|
| `Secure Boot is enabled` | Disable Secure Boot in the BIOS |
| `Missing packages` / `Kernel headers ... not installed` | `sudo apt install <packages shown>` |
| `Intel IPU ... not found on the PCI bus` | `IPU Device` is disabled in the BIOS |
| `No GMSL camera entry (ACPI INTC031M)` | Set up Camera1 / Camera2 (section 2) |
| `Building the modules failed` | The kernel may be too new; boot a supported kernel |
| `no GMSL drivers for the running kernel` | `sudo gmsl_camera rebuild` |
| `GMSL drivers are not loaded` | `sudo gmsl_camera load` |
| No deserializer found | Check the adapter 12 V supply and the BIOS, then reboot |
| All links `empty` | Cable, FAKRA connector or camera power |
| `already in use` | Close the other window, or kill the listed process |
| `no image received` | Check the cable, then `gmsl_camera check` |
| No window appears | Run from a terminal on the desktop, not plain SSH, and without sudo |
| Auto-load skipped at boot | The previous load did not finish; run `sudo gmsl_camera load` |

`sudo gmsl_camera doctor` collects everything above plus the media graph and the
kernel log into `~/gmsl-report.txt`.

To skip auto-load once, add `gmsl.noload` to the kernel command line in GRUB
(press `e` at the boot menu). To skip it permanently, `sudo gmsl_camera autoload off`.
If a driver load hangs or resets the system, the next boot skips auto-load by
itself.

For register-level debugging (I2C dumps, link lock, packet counters) see
[debug_gmsl.md](debug_gmsl.md) and the scripts in `aaeon_upx_ptl/tools/`.
