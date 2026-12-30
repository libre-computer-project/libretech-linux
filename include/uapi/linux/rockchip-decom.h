/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_ROCKCHIP_DECOM_H
#define _UAPI_LINUX_ROCKCHIP_DECOM_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define RK_DECOM_MODE_LZ4	0
#define RK_DECOM_MODE_GZIP	1
#define RK_DECOM_MODE_ZLIB	2

#define RK_DECOM_MAX_BYTES	(16U * 1024U * 1024U)

struct rk_decom_req {
	__u64 src_ptr;		/* user pointer to compressed input */
	__u64 dst_ptr;		/* user pointer to output buffer */
	__u32 src_len;		/* compressed input bytes */
	__u32 dst_cap;		/* output buffer capacity in bytes */
	__u32 mode;		/* RK_DECOM_MODE_* */
	__u32 flags;		/* reserved, must be 0 */
	__u64 out_len;		/* returned decompressed byte count */
};

#define RK_DECOM_IOC_MAGIC	'D'
#define RK_DECOM_IOC_RUN	_IOWR(RK_DECOM_IOC_MAGIC, 1, struct rk_decom_req)

#endif /* _UAPI_LINUX_ROCKCHIP_DECOM_H */
