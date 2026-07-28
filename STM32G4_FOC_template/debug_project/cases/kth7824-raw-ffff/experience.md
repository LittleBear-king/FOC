# Experience: KTH7824 raw angle stuck at 0xFFFF

## Summary

For SPI absolute encoders, `HAL_OK` does not prove the encoder responded. A raw
frame of `0xFFFF` usually means the slave is not driving MISO or the line is
pulled high.

## Symptom Versus Root Cause

- Visible symptom: raw angle stuck at 65535.
- Actual root cause: not fully verified yet; strongest candidate is CS wiring
  and firmware CS pin mismatch during bring-up.
- Why they were easy to confuse: TBD

## Evidence That Mattered

- Historical working KTH7824 platform used PB9 as active-low CS, but that
  evidence belongs to the reference project wiring.
- Current CubeMX regeneration configured PA4 as GPIO output, and the user
  confirmed the encoder CS wire is now connected to PA4.
- The raw value `0xFFFF` is a hardware-communication signature, not an angle
  algorithm failure.

## Investigation Lessons

- Useful signals: TBD
- Misleading signals or rejected hypotheses: TBD
- Fastest distinguishing experiment: TBD

## Fix and Validation

Firmware now uses PA4 active-low CS and no longer initializes PB9 as a
temporary encoder CS. Hardware validation is still required: raw angle must
change with shaft rotation before this case can be closed.

## Prevention

- Code/design guard: TBD
- Test or monitor: TBD
- Documentation/process update: TBD

## Reusable Checklist

- [ ] Confirm CS pin against schematic/history before editing protocol code.
- [ ] Scope CS/SCK/MISO if raw data is all zeros or all ones.
- [ ] Do not add DMA before blocking SPI returns changing raw angle data.

## Unresolved Risks

TBD
