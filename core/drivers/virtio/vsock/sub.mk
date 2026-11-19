srcs-y += virtio_vsock_common.c
srcs-$(CFG_VIRTIO_VSOCK_DRIVER) += virtio_vsock.c
srcs-$(CFG_VIRTIO_VSOCK_DEVICE) += virtio_vsock_be.c
