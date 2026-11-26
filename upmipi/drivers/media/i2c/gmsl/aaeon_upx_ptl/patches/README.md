# Patches against the upstream sources

`../driver/` already contains the complete, buildable sources, so these patches
do not have to be applied to anything. They are here to show exactly what was
changed for UP Xtreme PTL and where each file came from.

Each patch is a unified diff of one file, upstream (`a/`) against the copy in
`../driver/` (`b/`). All upstream files are GPL-2.0; the changed files carry a
modification notice under their original copyright lines.

## Upstream sources

| Patch | Upstream file | Source |
|---|---|---|
| `serdes.c.patch`, `serdes.h.patch`, `max96717.c.patch` | `drivers/media/i2c/max9x/*` | [edge-microvisor-toolkit](https://github.com/open-edge-platform/edge-microvisor-toolkit) `SPECS/kernel/0002-Add-serdes-drivers.ipu` and the later max9x patches, commit `6b26a4e` |
| `isx031.c.patch` | `drivers/media/i2c/isx031.c` | same repo, `SPECS/kernel/0029-media-i2c-add-gmsl-isx031-support.ipu` |
| `ipu7-isys-subdev.c.patch`, `ipu7-isys-video.c.patch` | `drivers/staging/media/ipu7/*` | Linux kernel [v7.0](https://github.com/torvalds/linux) staging IPU7 driver |
| `ipu-acpi.c.patch`, `ipu-acpi-pdata.c.patch` | `drivers/media/platform/intel/*` | [intel/ipu7-drivers](https://github.com/intel/ipu7-drivers) tag `20261112_0356_536` |

Everything else in `../driver/` is an unmodified copy of those sources.

## What each patch does

| Patch | Change |
|---|---|
| `serdes.c.patch` | GMSL2 link rate 6 Gbps -> 3 Gbps (MAX96717F supports 3 Gbps only); MAX96717 device id 0x91 -> 0xC8; `>` -> `>=` in the serial/pipe/CSI/channel id bounds checks (the old test wrote past the arrays and corrupted the heap); serializer pipe and CSI ids clamped to 0 on single-pipe parts; serializer route source pad taken from `num_csi_links`; new module parameters `des_num_routes` (default route per GMSL link, needed because this kernel's videodev has the streams API disabled) and `des_src_stream` (MAX96717 pipe Z sends stream 2); `get_frame_desc` skips links whose remote descriptor fails instead of failing the whole deserializer; only links with a camera are registered, and a failed link no longer aborts the others; hot-plug (link poll work, re-map and re-init on re-plug, `hotplug_status` sysfs); `link-lock` sysfs read fixed (it dereferenced a v4l2_subdev as a `max9x_common` and panicked the kernel) |
| `serdes.h.patch` | Fields used by the above: `present`, `locked`, `lock_count`, `hw_present`, GPIO mask and the hot-plug work item |
| `max96717.c.patch` | Data type limit raised so four maps fit; I2C address translation implemented (registers 0x42-0x45) so the sensor is reachable behind the serializer; `-ENOSYS` from `of_property_read_u32` treated as "not set" (this kernel has `CONFIG_OF` off); fixed `gpio_chip.label` removed so each serializer gets its own chip; GPIO values cached and rewritten after a re-plug; gpiochip registered once |
| `isx031.c.patch` | Sensor is identified and initialised again at every stream start, so a camera that was unplugged works after being plugged back in; no stop call after `-ENXIO` |
| `ipu7-isys-subdev.c.patch` | `csi2_default_streams` parameter: sink stream *i* is routed to source pad *i*+1, giving one capture node per GMSL link; default format UYVY 1920x1536 |
| `ipu7-isys-video.c.patch` | YUV formats report SMPTE170M colorimetry instead of RAW, so GStreamer's `v4l2src` accepts the node |
| `ipu-acpi.c.patch`, `ipu-acpi-pdata.c.patch` | Build without the LT6911UXE driver, which is not part of this package |
