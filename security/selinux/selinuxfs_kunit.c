// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for selinuxfs setattr helpers (truncate / O_TRUNC interaction).
 */

#include <kunit/test.h>
#include <linux/fs.h>
#include <linux/module.h>

#include "selinuxfs_internal.h"

static void selinuxfs_test_iattr_ignore_truncate(struct kunit *test)
{
	struct iattr attr = {
		.ia_valid = ATTR_SIZE | ATTR_MODE | ATTR_UID,
		.ia_size = 0,
		.ia_mode = 0644,
	};

	selinuxfs_iattr_ignore_truncate(&attr);

	KUNIT_EXPECT_FALSE(test, attr.ia_valid & ATTR_SIZE);
	KUNIT_EXPECT_TRUE(test, attr.ia_valid & ATTR_MODE);
	KUNIT_EXPECT_TRUE(test, attr.ia_valid & ATTR_UID);
}

static struct kunit_case selinuxfs_kunit_cases[] = {
	KUNIT_CASE(selinuxfs_test_iattr_ignore_truncate),
	{}
};

static struct kunit_suite selinuxfs_kunit_suite = {
	.name = "selinux_selinuxfs",
	.test_cases = selinuxfs_kunit_cases,
};
kunit_test_suite(selinuxfs_kunit_suite);

MODULE_DESCRIPTION("KUnit tests for selinuxfs setattr / truncate");
MODULE_LICENSE("GPL");
