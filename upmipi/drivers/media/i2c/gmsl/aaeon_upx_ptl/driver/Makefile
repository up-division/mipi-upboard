KERNELRELEASE ?= $(shell uname -r)
KERNEL_SRC ?= /lib/modules/$(KERNELRELEASE)/build

ifneq ($(KBUILD_EXTMOD),)
export EXTERNAL_BUILD = 1
export CONFIG_VIDEO_INTEL_IPU7 = m
GMSL_FLAGS := -I$(src)/include -I$(src)/ipu7 \
	-DCONFIG_INTEL_IPU_ACPI -DCONFIG_INTEL_IPU_ACPI_MODULE=1 \
	-DCONFIG_VIDEO_MAX9X_MODULE=1 -DCONFIG_VIDEO_ISX031_MODULE=1 \
	-DCONFIG_IPU_BRIDGE

intel-ipu7-y := ipu7/ipu7.o ipu7/ipu7-bus.o ipu7/ipu7-dma.o ipu7/ipu7-mmu.o \
	ipu7/ipu7-buttress.o ipu7/ipu7-cpd.o ipu7/ipu7-syscom.o ipu7/ipu7-boot.o
intel-ipu7-isys-y := ipu7/ipu7-isys.o ipu7/ipu7-isys-csi2.o ipu7/ipu7-isys-csi-phy.o \
	ipu7/ipu7-fw-isys.o ipu7/ipu7-isys-video.o ipu7/ipu7-isys-queue.o \
	ipu7/ipu7-isys-subdev.o
max9x-y := max9x/regmap-retry.o max9x/serdes.o max9x/max9296.o max9x/max96724.o \
	max9x/max9295.o max9x/max96717.o
obj-m += intel-ipu7.o intel-ipu7-isys.o max9x.o
obj-m += acpi/ipu-acpi.o acpi/ipu-acpi-pdata.o acpi/ipu-acpi-common.o
obj-m += isx031/isx031.o
ccflags-y += $(GMSL_FLAGS) -I$(src)/max9x -I$(src)/include/media
else
all:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) modules
clean:
	$(MAKE) -C $(KERNEL_SRC) M=$(CURDIR) clean
endif
