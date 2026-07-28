# KTH7824 raw angle stuck at 0xFFFF

- Case ID: `kth7824-raw-ffff`
- Opened: 2026-07-28T10:51+08:00
- Status: `investigating`
- Owner: TBD

## Problem Statement

### Expected behavior

`BoardFoc_DebugEncoderRawAngle` changes continuously in the 0~65535 range when
the motor shaft is rotated.

### Reported behavior

User observed `BoardFoc_DebugEncoderRawAngle = 65535` (`0xFFFF`) and
`BoardFoc_DebugEncoderMechanicalRad` near `2*pi`, while sample count increments
and `BoardFoc_DebugEncoderValid = 1`.

### Impact and scope

KTH7824 readout is not usable yet. Encoder is still in observation mode and is
not used for FOC closed-loop control.

## Environment

- Version/commit: TBD
- Build/configuration: TBD
- Hardware/OS/runtime: STM32G431 bare-metal bring-up, SPI3 KTH7824 encoder
- Frequency: TBD
- First observed: TBD
- Recent changes: SPI3 and KTH7824 readout added; CubeMX regenerated SPI3 and
  PA4 GPIO output. User confirmed the encoder CS wire is now connected to PA4.

## Boundaries and Completion Criteria

Complete when raw angle changes with shaft rotation and no longer sticks at
`0xFFFF`.

## Links

- [Investigation](investigation.md)
- [Experience report](experience.md)
- [Artifacts](artifacts/)
