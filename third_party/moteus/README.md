# third_party/moteus

The Moteus C++ driver, headers only. **Not this project's code.**

| | |
|---|---|
| upstream | `mjbots/moteus`, `lib/cpp/mjbots/moteus/` |
| licence | Apache-2.0, `Copyright 2023 mjbots Robotic Systems, LLC` (headers keep their own licence text; full text in `LICENSE` here) |
| files | `moteus.h`, `moteus_protocol.h`, `moteus_transport.h`, `moteus_multiplex.h`, `moteus_optional.h`, `moteus_tokenizer.h` (4641 lines) |
| provenance | copied verbatim from the DummyX2 MIT source tree (`actuator/moteus/lib/cpp/mjbots/moteus/`, base commit `b0c5b8e`), which vendored the same upstream headers |

Why vendored rather than fetched: the only consumer is `stack/arm6_hw`, which
already has no network step, and the alternative in that tree was a
relative include path that did not resolve (`../../../acuator/...`). A pinned
copy plus an explicit `MOTEUS_INCLUDE_DIR` makes the include reproducible and
makes the boundary visible: everything under this directory is third-party.

What this means for the split in `stack/arm6_hw`: `mjbots::moteus::CanFdFrame`,
`mjbots::moteus::Transport`, `Controller`, `Query`, `PositionMode` and
`Fdcanusb` are **upstream API**. The project's own classes are `CanFdTransport`
(a `Transport` implementation over a raw CAN-FD socket) and the `ros2_control`
`SystemInterface`. Do not describe either of them as a Moteus protocol
implementation - they speak the protocol, they do not define it.

To update: drop in a newer copy of the six headers, keep their licence headers
intact, and re-run `tools/check_transport.sh` plus a `colcon build` of
`stack/arm6_hw`.
