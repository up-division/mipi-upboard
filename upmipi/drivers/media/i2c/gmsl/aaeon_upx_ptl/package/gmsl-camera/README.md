# GMSL Camera Package for UP Xtreme PTL

Drivers and tools for GMSL2 cameras (Sensing SG3S-ISX031C-GMSL2F: ISX031 sensor +
MAX96717F serializer) connected through the UP-PTL-CSI adapter board
(two MAX96724 deserializers, CRD1 and CRD2, four cameras each).

Supported system: UP Xtreme PTL, Ubuntu (x86_64). Developed and tested on
Ubuntu 26.04 with kernel `7.0.0-43-generic`. The package ships source only;
the drivers are built on the machine during installation.

## 1. Requirements

- BIOS: Secure Boot **disabled**, cameras configured (see section 5).
- Adapter board powered from its own 12 V DC jack.
- To build the drivers: `linux-headers-$(uname -r)`, the gcc version the kernel
  was built with, and `make`. The installer names the exact packages if any is missing.
- To run the cameras (normally already present on Ubuntu Desktop):
  `v4l-utils psmisc python3-gi gir1.2-gstreamer-1.0 gstreamer1.0-tools
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good`

The installer works **offline**: it builds from the source in the package and
downloads nothing. A network connection is needed only to install packages it
reports as missing.

## 2. Install

```bash
tar xzf gmsl-camera-1.0.0.tar.gz
cd gmsl-camera
./install.sh --dry-run      # optional: check only, change nothing
sudo ./install.sh
```

The installer asks whether to load the drivers automatically at boot.
Options: `--autoload` (yes) or `--manual` (no) skip the question.
Building the modules takes about a minute. Then reboot.

Installed files: `/opt/gmsl`, command `/usr/local/bin/gmsl_camera`,
service `gmsl-camera.service`. Your user is added to the `video` group if needed
(log out and log in again).

## 3. Use

| Command | Purpose |
|---|---|
| `gmsl_camera` | Interactive menu: list cameras, open one, several or all |
| `gmsl_camera list` | List cameras and their state |
| `gmsl_camera all` | Open every connected camera, each in its own window |
| `gmsl_camera 1 3` | Open cameras 1 and 3 |
| `gmsl_camera check` | Check drivers, deserializers and every GMSL link |
| `gmsl_camera status` | Installation and auto-load state |
| `gmsl_camera doctor` | Run all checks, save `~/gmsl-report.txt` |
| `sudo gmsl_camera load` | Load the drivers (manual mode, once per boot) |
| `sudo gmsl_camera autoload on\|off` | Turn boot auto-load on or off |
| `sudo gmsl_camera rebuild` | Rebuild the drivers after a kernel update |

Each window shows the camera name and the measured frame rate (about 30 fps).
When more than one camera is opened, all windows are shown side by side
(GNOME Activities overview, like pressing the Super/Windows key); click a
window to bring it to the front. Set `GMSL_OVERVIEW=0` to turn this off.
Close a window or press Ctrl-C to stop. Open cameras as a normal user, not with sudo.

Video nodes: CRD1 cameras `/dev/video0`-`3`, CRD2 cameras `/dev/video16`-`19`
(1920x1536 UYVY). Other applications can use these nodes after
`gmsl_camera` has configured them once.

## 4. Hot-plug

| Link state | Meaning | What to do |
|---|---|---|
| connected | Camera ready | - |
| disconnected | Camera unplugged after loading | Plug it in, wait 2-3 s, reopen the window |
| new | Camera plugged in after loading on a link that was empty | Reboot |
| empty | No camera | Check the cable and FAKRA connector |

## 5. BIOS settings

Enter the BIOS setup at power-on. All camera items are under
`System Agent (SA) Configuration`. Press F4 to save and exit when done.

### 5.1 IPU and Control Logic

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

Leave the GPIO pin entries of Control Logic 1 and 2 at their defaults.
The cameras themselves do not use Control Logic (see `GPIO control` below):
the deserializers have their own clock and power-up, and the drivers control
the cameras over I2C.

### 5.2 Camera1 (adapter CRD1) and Camera2 (adapter CRD2)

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

### 5.3 Meaning of the important items

The driver reuses some BIOS fields for the GMSL deserializer:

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
| PPR Unit | Number of GMSL links per deserializer (4) |

Notes:
- Camera1 must use sensor address 58: address 54 on I2C0 is already used by an
  ADC on the main board, which stops the CRD1 cameras.
- Both deserializers use address 0x27, so they must be on different I2C buses
  (the CRD2 deserializer is wired to I2C1).
- Secure Boot must be disabled (Security page).

## 6. Troubleshooting

Every command prints a `Next step:` line when something is wrong. Common cases:

| Problem | Next step |
|---|---|
| `Secure Boot is enabled` | Disable Secure Boot in the BIOS |
| `Missing packages` / `Kernel headers ... not installed` | `sudo apt install <packages shown>` (needs network) |
| `Building the modules failed` | The running kernel may be too new; boot a supported kernel from the GRUB menu |
| `No GMSL camera entry (ACPI INTC031M)` | Set up the BIOS (section 5) |
| `no GMSL drivers for the running kernel` | The kernel changed: `sudo gmsl_camera rebuild` |
| `GMSL drivers are not loaded` | `sudo gmsl_camera load` |
| No deserializer found | Check adapter 12 V power and BIOS, reboot |
| `already in use` | Close the other window, or kill the listed process |
| `no image received` | Check the cable, `gmsl_camera check`, then `gmsl_camera doctor` |
| No window appears | Run from a terminal on the desktop (not plain SSH), without sudo |
| Auto-load skipped at boot | The previous load did not finish; run `sudo gmsl_camera load` |

Safety:
- Load the drivers only once per boot. Reboot to reload them; unloading can reset the system.
- To skip auto-load once, add `gmsl.noload` to the kernel command line in GRUB
  (press `e` at the boot menu). To skip it permanently: `sudo touch /etc/gmsl/disable`
  or `sudo gmsl_camera autoload off`.
- If a driver load hangs or resets the system, the next boot skips auto-load automatically.

For support, run `sudo gmsl_camera doctor` and send `~/gmsl-report.txt`.

## 7. Uninstall

```bash
sudo /opt/gmsl/uninstall.sh
```

Then reboot to return to the stock Ubuntu camera drivers.
