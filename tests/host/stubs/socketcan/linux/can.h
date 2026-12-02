// SPDX-License-Identifier: MIT
// Minimal Linux SocketCAN definitions for host unit tests on non-Linux hosts.

#ifndef TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_H_
#define TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_H_

#include <stdint.h>
#include <sys/socket.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PF_CAN
#define PF_CAN 29
#endif
#ifndef AF_CAN
#define AF_CAN PF_CAN
#endif
#ifndef CAN_RAW
#define CAN_RAW 1
#endif

#ifndef CAN_EFF_FLAG
#define CAN_EFF_FLAG 0x80000000U
#endif
#ifndef CAN_RTR_FLAG
#define CAN_RTR_FLAG 0x40000000U
#endif
#ifndef CAN_ERR_FLAG
#define CAN_ERR_FLAG 0x20000000U
#endif
#ifndef CAN_SFF_MASK
#define CAN_SFF_MASK 0x000007FFU
#endif
#ifndef CAN_EFF_MASK
#define CAN_EFF_MASK 0x1FFFFFFFU
#endif
#ifndef CAN_ERR_MASK
#define CAN_ERR_MASK 0x1FFFFFFFU
#endif

#ifndef CANFD_BRS
#define CANFD_BRS 0x01
#endif
#ifndef CANFD_ESI
#define CANFD_ESI 0x02
#endif
#ifndef CANFD_FDF
#define CANFD_FDF 0x04
#endif

typedef uint32_t canid_t;

struct can_frame {
  canid_t can_id;
  uint8_t can_dlc;
  uint8_t __pad;
  uint8_t __res0;
  uint8_t __res1;
  uint8_t data[8];
};

struct canfd_frame {
  canid_t can_id;
  uint8_t len;
  uint8_t flags;
  uint8_t __res0;
  uint8_t __res1;
  uint8_t data[64];
};

struct sockaddr_can {
  sa_family_t can_family;
  int can_ifindex;
  union {
    struct {
      canid_t rx_id;
      canid_t tx_id;
    } tp;
    struct {
      uint64_t name;
      uint32_t pgn;
      uint8_t addr;
    } j1939;
  } can_addr;
};

#ifdef __cplusplus
}
#endif

#endif  // TESTS_HOST_STUBS_SOCKETCAN_LINUX_CAN_H_
