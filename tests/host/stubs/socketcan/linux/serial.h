// SPDX-License-Identifier: MIT
// Minimal Linux serial definitions needed when compiling moteus_transport.h on host.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_LINUX_SERIAL_H_
#define TESTS_HOST_STUBS_SOCKETCAN_LINUX_SERIAL_H_

struct serial_struct {
  int flags;
};

#ifndef TIOCGSERIAL
#define TIOCGSERIAL 0x541E
#endif
#ifndef TIOCSSERIAL
#define TIOCSSERIAL 0x541F
#endif
#ifndef ASYNC_LOW_LATENCY
#define ASYNC_LOW_LATENCY (1 << 13)
#endif

#endif  // TESTS_HOST_STUBS_SOCKETCAN_LINUX_SERIAL_H_
