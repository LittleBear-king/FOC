# Investigation: KTH7824 raw angle stuck at 0xFFFF

## Reproduction Baseline

- Steps: TBD
- Input/workload: TBD
- Expected result: TBD
- Actual result: raw angle stuck at `0xFFFF`
- Reproduction rate: TBD
- Observation window: TBD

## Known Facts and Constraints

- SPI3 generated as full duplex, 8-bit, CPOL high, CPHA 2-edge, prescaler 32.
- HAL transfer success only proves SPI peripheral transaction completed.
- `0xFFFF` means all received bits are high; common causes are wrong CS,
  floating MISO, encoder not powered, or wrong SPI mode.
- Historical ODrive KTH7824 platform code selected the encoder with PB9
  active-low, but this is no longer the current hardware wiring.
- Current CubeMX regeneration created PA4 as GPIO output high.
- User confirmed the encoder CS wire is now connected to PA4, so board-port
  firmware must use PA4 active-low CS and must not keep the temporary PB9
  bring-up path.

## System and Failure Path

Record the last known-good state, first known-bad state, and relevant data/control flow.

## Hypotheses

| ID | Hypothesis | Supporting evidence | Falsifier | Next experiment | Status |
| --- | --- | --- | --- | --- | --- |
| H1 | Firmware CS pin does not match actual wiring | Raw frame is all ones; current hardware wiring is PA4; previous temporary firmware path tried PB9 from historical ODrive evidence | PA4 toggles during read and raw data changes with shaft rotation | Restore board port CS to PA4 and retest | testing |
| H2 | MISO disconnected/floating | `0xFFFF` is consistent with pulled-high MISO | MISO waveform shows encoder response | Probe PB4/MISO while reading | pending |
| H3 | SPI mode incompatible | Wrong CPOL/CPHA can corrupt data | Known-good mode still returns valid changing data | Keep Mode 3 from historical code and retest after CS fix | less likely |

## Experiment Log

| Time | Change or probe | Controlled variables | Observation | Interpretation | Artifact |
| --- | --- | --- | --- | --- | --- |
| 2026-07-28 | Changed KTH7824 CS in board port from PA4 to PB9 and initialized PB9 output-high | SPI3 mode unchanged; no DMA | Build passed | Prepares distinguishing test for wrong-CS hypothesis | none |
| 2026-07-28 | User confirmed the CS wire had been connected incorrectly and is now connected to PA4; firmware restored PA4 active-low CS and removed temporary PB9 GPIO setup | SPI3 mode unchanged; no DMA; encoder still observation-only | Build passed with `cmake --build --preset Debug` | Retest on hardware should distinguish fixed CS wiring from remaining MISO/power/SPI-mode issues | none |

## Root Cause

- Symptom: KTH7824 raw angle reads `0xFFFF`
- Trigger: TBD
- Failure mechanism: TBD
- Direct root cause: TBD
- Contributing factors: TBD
- Detection/containment gaps: TBD
- Distinguishing evidence: TBD
- Counterfactual check: TBD

## Fix and Verification

- Fix: firmware restored active-low KTH7824 CS to PA4 and removed the temporary PB9 GPIO setup.
- Why it breaks the causal chain: TBD
- Original reproduction result: TBD
- Regression result: TBD
- Performance/resource result: TBD or not applicable
- Remaining risks: TBD
