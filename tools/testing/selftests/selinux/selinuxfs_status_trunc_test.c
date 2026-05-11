// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regression test for selinuxfs: root-level pseudo-files from simple_fill_super()
 * must ignore truncate from O_TRUNC opens (shell redirection).  Otherwise
 * truncate_pagecache() unmaps mmap clients (e.g. libselinux mapping status),
 * and the next read faults (SIGBUS on arm64).
 *
 * Requires: selinuxfs mounted at /sys/fs/selinux, root (CAP_DAC_OVERRIDE) to
 * open 0444 nodes for write.
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "../kselftest.h"

static const char status_path[] = "/sys/fs/selinux/status";

static int mmap_after_trunc(void)
{
	long psz = sysconf(_SC_PAGESIZE);
	int fd;
	void *map;
	int wfd;
	volatile unsigned char *p;

	if (psz < 1)
		return 1;

	fd = open(status_path, O_RDONLY);
	if (fd < 0)
		return 1;

	map = mmap(NULL, psz, PROT_READ, MAP_SHARED, fd, 0);
	if (map == MAP_FAILED) {
		close(fd);
		return 1;
	}
	close(fd);

	wfd = open(status_path, O_WRONLY | O_TRUNC);
	if (wfd < 0) {
		munmap(map, psz);
		if (errno == EACCES)
			return 4;
		return 1;
	}

	if (write(wfd, "x\n", 2) < 0 && errno != EINVAL)
		/* EINVAL expected when ->write is absent */
		;
	close(wfd);

	p = (volatile unsigned char *)map;
	(void)*p;

	munmap(map, psz);
	return 0;
}

int main(void)
{
	pid_t pid;
	int st;

	ksft_print_header();
	ksft_set_plan(1);

	if (access(status_path, R_OK) != 0) {
		ksft_print_msg("%s not available\n", status_path);
		ksft_test_result_skip("no selinuxfs status node");
		ksft_finished();
		return KSFT_SKIP;
	}

	if (geteuid() != 0) {
		ksft_print_msg("requires root for write-open on 0444 status\n");
		ksft_test_result_skip("not root");
		ksft_finished();
		return KSFT_SKIP;
	}

	pid = fork();
	if (pid < 0) {
		perror("fork");
		ksft_test_result_error("fork failed");
		ksft_finished();
		return KSFT_FAIL;
	}

	if (pid == 0)
		exit(mmap_after_trunc());

	waitpid(pid, &st, 0);

	if (WIFSIGNALED(st) && WTERMSIG(st) == SIGBUS) {
		ksft_test_result_fail("SIGBUS reading mmap after O_TRUNC (kernel regression)");
		ksft_finished();
		return KSFT_FAIL;
	}

	if (WIFEXITED(st) && WEXITSTATUS(st) == 4) {
		ksft_test_result_skip("child could not write-open status");
		ksft_finished();
		return KSFT_SKIP;
	}

	if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) {
		ksft_test_result_fail("unexpected child exit");
		ksft_finished();
		return KSFT_FAIL;
	}

	ksft_test_result_pass("mmap readable after O_TRUNC open on selinuxfs status");
	ksft_finished();
	return KSFT_PASS;
}
