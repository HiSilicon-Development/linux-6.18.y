/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_HISTB_VPSS_H
#define _UAPI_LINUX_HISTB_VPSS_H

#include <linux/types.h>
#include <linux/videodev2.h>

/* Progressive 8-bit linear NV12/NV21 up to 1920x1088 (CV200, MV310, GK6323). */
#define V4L2_CID_HISTB_VPSS_TNR		(V4L2_CID_USER_HISTB_VPSS_BASE + 0)
/* Progressive 8-bit linear NV12/NV21 up to 1920x1088 (MV310, GK6323). */
#define V4L2_CID_HISTB_VPSS_SNR		(V4L2_CID_USER_HISTB_VPSS_BASE + 1)
#define V4L2_CID_HISTB_VPSS_DB		(V4L2_CID_USER_HISTB_VPSS_BASE + 2)
/* Enable hardware MCDI for 4-field DEI on MV310 / GK6323. */
#define V4L2_CID_HISTB_VPSS_MCDI	(V4L2_CID_USER_HISTB_VPSS_BASE + 3)

#define HISTB_VPSS_DEI_TOP_FIELD_FIRST 1U
#define HISTB_VPSS_DEI_MCDI_EN         2U
#define HISTB_VPSS_DEI_TNR_EN          4U

/*
 * Submit on the decoder video node, not the standalone VPSS M2M node.
 * The source indices name four fields in dequeued, driver-owned MMAP NV12
 * capture surfaces: LAST, CUR (the output field), NEXT1, NEXT2.
 * Bit i of bottom_mask is set for a bottom field at source[i]. The
 * destination is a distinct, dequeued capture surface.
 * Userspace must retain every source/destination buffer until ioctl returns.
 * target_width and target_height must be zero or the negotiated size.
 * MCDI uses stream-local feedback on CV200. Submit consecutive windows in
 * display order; changing geometry, parity order or history starts a new
 * sequence. At the start and end, repeat edge fields in the window as needed.
 * MV310 and GK6323 support motion-adaptive DEI only; the MCDI flag is not
 * supported on either. The TNR flag is reserved on all four-field nodes.
 */
struct histb_vpss_dei_request {
	__u32 source[4];
	__u32 bottom_mask;
	__u32 destination;
	__u32 target_width;
	__u32 target_height;
	__u32 flags;
};

#define VIDIOC_HISTB_VPSS_DEI \
	_IOW('V', BASE_VIDIOC_PRIVATE, struct histb_vpss_dei_request)

#endif
