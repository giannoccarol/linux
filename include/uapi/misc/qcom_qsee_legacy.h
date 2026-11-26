/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Userspace interface to QSEE trusted apps on QSEE 1.x TrustZone.
 *
 * Every open file is one client: an app session (QSEE_IOC_LOAD_APP) or a
 * listener service (QSEE_IOC_LISTENER_REGISTER). Its shared buffer, set up by
 * QSEE_IOC_SET_SB or the listener registration, is mapped with mmap() at
 * offset 0.
 */
#ifndef _UAPI_MISC_QCOM_QSEE_LEGACY_H
#define _UAPI_MISC_QCOM_QSEE_LEGACY_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define QSEE_APP_NAME_LEN	64
#define QSEE_SEND_MAX_FDS	4

/**
 * struct qsee_load_image - an app or the common library image
 * @data:    user pointer to the .mdt followed by every .bNN segment file
 * @mdt_len: size of the .mdt part
 * @img_len: size of the whole image, 0 to only look the app up
 * @name:    app name (QSEE_IOC_LOAD_APP)
 * @app_id:  app ID (output of QSEE_IOC_LOAD_APP)
 */
struct qsee_load_image {
	__u64 data;
	__u32 mdt_len;
	__u32 img_len;
	char name[QSEE_APP_NAME_LEN];
	__u32 app_id;
	__u32 reserved;
};

/**
 * struct qsee_send_fd - a buffer from the ION device handed to the app
 * @fd:     dma-buf file descriptor
 * @offset: where in the request the buffer's 32-bit physical address goes
 */
struct qsee_send_fd {
	__s32 fd;
	__u32 offset;
};

/**
 * struct qsee_send - a command to the client's app
 * @req_off: request offset in the shared buffer
 * @req_len: request length
 * @rsp_off: response offset in the shared buffer
 * @rsp_len: response length
 * @nfds:    number of entries in @fds
 * @fds:     buffers whose addresses are patched into the request
 */
struct qsee_send {
	__u32 req_off;
	__u32 req_len;
	__u32 rsp_off;
	__u32 rsp_len;
	__u32 nfds;
	__u32 reserved;
	struct qsee_send_fd fds[QSEE_SEND_MAX_FDS];
};

/**
 * struct qsee_listener - a listener service
 * @id:     listener ID the TZ calls it by
 * @sb_len: size of its shared buffer
 */
struct qsee_listener {
	__u32 id;
	__u32 sb_len;
};

#define QSEE_IOC_MAGIC			0xd7

#define QSEE_IOC_SET_SB			_IOW(QSEE_IOC_MAGIC, 1, __u32)
#define QSEE_IOC_LOAD_SERVICES		_IOW(QSEE_IOC_MAGIC, 2, struct qsee_load_image)
#define QSEE_IOC_LOAD_APP		_IOWR(QSEE_IOC_MAGIC, 3, struct qsee_load_image)
#define QSEE_IOC_SEND			_IOW(QSEE_IOC_MAGIC, 4, struct qsee_send)
#define QSEE_IOC_APP_SHUTDOWN		_IO(QSEE_IOC_MAGIC, 5)
#define QSEE_IOC_LISTENER_REGISTER	_IOW(QSEE_IOC_MAGIC, 6, struct qsee_listener)
#define QSEE_IOC_LISTENER_RECV		_IO(QSEE_IOC_MAGIC, 7)
#define QSEE_IOC_LISTENER_SEND_RESP	_IO(QSEE_IOC_MAGIC, 8)

#endif
