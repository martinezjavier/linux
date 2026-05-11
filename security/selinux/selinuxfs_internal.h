/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SELINUX_SELINUXFS_INTERNAL_H
#define _SELINUX_SELINUXFS_INTERNAL_H

#include <linux/fs.h>

/**
 * selinuxfs_iattr_ignore_truncate - strip ATTR_SIZE from setattr requests.
 *
 * Shell redirection opens with O_TRUNC; letting simple_setattr() run would call
 * truncate_setsize() and unmap mmap-backed selinuxfs nodes (status page,
 * policy blob, etc.).  Same mask as ocfs2 dlmfs (commit e8fce482f370).
 */
static inline void selinuxfs_iattr_ignore_truncate(struct iattr *attr)
{
	attr->ia_valid &= ~ATTR_SIZE;
}

#endif /* _SELINUX_SELINUXFS_INTERNAL_H */
