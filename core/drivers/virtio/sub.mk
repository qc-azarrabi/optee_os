srcs-$(CFG_VIRTIO_DRIVER) += virtio.c
srcs-$(CFG_VIRTIO_DRIVER) += virtqueue_split_ring.c
srcs-$(CFG_VIRTIO_DEVICE) += virtio_be.c virtqueue_be_split_ring.c
srcs-$(CFG_VIRTIO_MSG) += virtio_msg_common.c
ifeq ($(CFG_VIRTIO_MSG),y)
srcs-$(CFG_VIRTIO_DRIVER) += virtio_msg.c
srcs-$(CFG_VIRTIO_DEVICE) += virtio_msg_be.c
endif
ifeq ($(CFG_VIRTIO_FFA),y)
srcs-y += virtio_ffa_common.c
srcs-$(CFG_VIRTIO_DRIVER) += virtio_ffa_fe.c
srcs-$(CFG_VIRTIO_DEVICE) += virtio_ffa_be.c
endif
subdirs-$(CFG_VSOCK) += vsock
