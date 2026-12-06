/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Qualcomm Camera Post Processor (CPP) userspace interface
 */

#ifndef _UAPI_LINUX_QCOM_CPP_H
#define _UAPI_LINUX_QCOM_CPP_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* Firmware 1.8 frame message limits */
#define QCOM_CPP_MSG_MAX_WORDS		4096

/**
 * struct qcom_cpp_frame - one frame, processed synchronously
 * @in_fd: dma-buf of the input frame
 * @out_fd: dma-buf of the output frame
 * @in_offset: byte offset of the input frame in its dma-buf
 * @out_offset: byte offset of the output frame in its dma-buf
 * @msg: user pointer to the firmware frame message (__u32 words)
 * @words: number of words in @msg, the trailer included
 *
 * The stripe read and write pointer words of @msg hold byte offsets into
 * the input and output frames; the driver adds the buffer addresses.
 */
struct qcom_cpp_frame {
	__s32 in_fd;
	__s32 out_fd;
	__u32 in_offset;
	__u32 out_offset;
	__u64 msg;
	__u32 words;
	__u32 reserved;
};

#define QCOM_CPP_IOC_PROCESS	_IOW('C', 0x01, struct qcom_cpp_frame)

#endif /* _UAPI_LINUX_QCOM_CPP_H */
