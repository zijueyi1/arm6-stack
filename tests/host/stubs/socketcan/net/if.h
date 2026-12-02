// SPDX-License-Identifier: MIT
// Host wrapper over <net/if.h> adding Linux SIOCGIFINDEX and ifr_ifindex.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_NET_IF_H_
#define TESTS_HOST_STUBS_SOCKETCAN_NET_IF_H_

#include_next <net/if.h>

#ifndef SIOCGIFINDEX
#define SIOCGIFINDEX 0x8933
#endif
#ifndef ifr_ifindex
#define ifr_ifindex ifr_ifru.ifru_metric
#endif

#endif  // TESTS_HOST_STUBS_SOCKETCAN_NET_IF_H_
