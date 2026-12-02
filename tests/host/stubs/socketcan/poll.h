// SPDX-License-Identifier: MIT
// Host wrapper over <poll.h> declaring ppoll() for non-Linux hosts.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_POLL_H_
#define TESTS_HOST_STUBS_SOCKETCAN_POLL_H_

#include_next <poll.h>

#include <signal.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef __linux__
int ppoll(
  struct pollfd * fds,
  nfds_t nfds,
  const struct timespec * tmo_p,
  const sigset_t * sigmask);
#endif

#ifdef __cplusplus
}
#endif

#endif  // TESTS_HOST_STUBS_SOCKETCAN_POLL_H_
