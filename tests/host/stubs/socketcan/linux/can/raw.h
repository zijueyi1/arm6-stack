// SPDX-License-Identifier: MIT
// Minimal Linux SocketCAN raw socket options for host unit tests.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_RAW_H_
#define TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_RAW_H_

#include <linux/can.h>

#ifndef SOL_CAN_BASE
#define SOL_CAN_BASE 100
#endif
#ifndef SOL_CAN_RAW
#define SOL_CAN_RAW (SOL_CAN_BASE + CAN_RAW)
#endif

#ifndef CAN_RAW_FILTER
#define CAN_RAW_FILTER 1
#endif
#ifndef CAN_RAW_ERR_FILTER
#define CAN_RAW_ERR_FILTER 2
#endif
#ifndef CAN_RAW_FD_FRAMES
#define CAN_RAW_FD_FRAMES 5
#endif

#endif  // TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_RAW_H_
