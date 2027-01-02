# RX7 fork notes

Fork of [corygrant/dingoFW](https://github.com/corygrant/dingoFW) (MIT, copyright Cory Grant) for the RX7 FD EV conversion's CAN I/O node.
This node runs cooling and auxiliary loads only. It must never switch contactors, precharge, HV isolation
monitoring, the OBC enable chain or anything the Orion BMS interlocks in hardware.

## Changes on `rx7-safety`

| Change | Files | Effect |
| --- | --- | --- |
| Independent watchdog (IWDG) on dingoPDM V7 | `core/watchdog.*`, `core/device.cpp`, `boards/dingopdm_v7/port.h`, `cfg/halconf.h`, `cfg/mcuconf.h` | 500 ms nominal (0.34 to 0.94 s over the LSI tolerance). Kicked by the device thread only while the slow thread has reported within 1 s. A stall resets the MCU and every PROFET IN line returns low, so all outputs turn off. |
| Sleep with the watchdog running | `core/watchdog.cpp`, `core/device.cpp`, `main.cpp` | STM32F4 cannot freeze the IWDG in STOP mode. Sleep now sets a flag in no-init RAM and resets (which stops the IWDG), then enters STOP early in boot. Wake-up still resets as before. |
| Fatal error latch | `core/error.cpp` | The fatal loop keeps the IWDG fed so a fatal error stays latched with outputs off, instead of reset-looping and re-energising outputs each boot. |
| CAN input timeout fallback | `functions/can_input.*`, `core/param_defs.h` | Two new CAN input parameters: `0x1300+i` sub-index 14 `bTimeoutUseValue` and 15 `fTimeoutValue`. On timeout the input goes to that value (for example a limp pump duty) instead of zero. Defaults keep upstream behaviour. |
| Config layout version | `core/config.h` | `CONFIG_VERSION` is `0x8006`. A unit flashed with this build reloads defaults once; reconfigure it. |

Other boards (dingoPDM-Max, PT DPDM4, CANBoard) build unchanged: `HAS_IWDG` defaults to FALSE.

## Bench checks before car use

1. **Watchdog bites.** Build with `-DRX7_IWDG_SELFTEST` added to `USE_CPPOPT`. Turn an output on, wait 10 s, then hold
   digital input 1 active. The output must drop within 1 s and the board must reboot. Note that a debugger halt
   freezes the IWDG, so test without one attached.
2. **Sleep still works.** With sleep enabled, remove all CAN traffic and turn every output off. After 30 s the board
   must sleep (current well under the awake draw) and stay asleep for at least 10 minutes. CAN traffic or a digital
   input change must wake it.
3. **CAN timeout fallback.** Map a PWM output's duty to a CAN input with timeout 300 ms, `bTimeoutUseValue` = 1 and
   `fTimeoutValue` set to the limp duty. Unplug CAN: the output must go to the limp duty within about 0.3 s.
4. **Config save.** Save a config from the configurator ten times in a row: no watchdog resets.

## Known follow-ups

- dingoConfig does not show the two new CAN input parameters yet; set them over the parameter protocol or extend the
  configurator.
- No status signal reports a watchdog reset yet. The reset cause is read at boot in `Watchdog::ConsumeSleepRequest()`
  and could be published in the status frame.
