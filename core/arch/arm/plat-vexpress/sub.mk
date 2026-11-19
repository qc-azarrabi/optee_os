global-incdirs-y += .
srcs-y += main.c
ifeq ($(PLATFORM_FLAVOR_juno),y)
srcs-$(CFG_ARM32_core) += juno_core_pos_a32.S
srcs-$(CFG_ARM64_core) += juno_core_pos_a64.S
endif

ifneq ($(filter qemu_armv8a qemu_sbsa,$(PLATFORM_FLAVOR)),)
ifneq ($(strip $(CFG_VIRTIO_FFA_SERVER_ID)),)
srcs-$(call cfg-all-enabled,CFG_VIRTIO_FFA CFG_VIRTIO_DEVICE) += \
	virtio_ffa_devices.c
endif
endif
