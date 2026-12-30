#pragma once

#include <cstdint>
#include "port.h"

//=============================================================================
// Independent watchdog (IWDG) supervision - RX7 fork
//=============================================================================
// The IWDG runs from the LSI RC oscillator, independent of the main clock.
// Once started it cannot be stopped until the next reset.
//
// Kick policy: the device thread (which drives every output) calls Service()
// each cycle. Service() only kicks the IWDG if the slow thread (battery
// voltage + board temperature) has also reported in recently. If either
// thread stalls, the IWDG resets the MCU; on reset every PROFET IN line
// returns to its default low state, so all outputs turn off.
//
// Sleep: on STM32F4 the IWDG keeps counting in STOP mode and there is no
// option byte to freeze it. To sleep, the firmware sets a flag in
// non-initialised RAM and does a software reset (which stops the IWDG),
// then enters STOP early in boot before the IWDG is started again.
//=============================================================================

#ifndef HAS_IWDG
#define HAS_IWDG FALSE
#endif

// Nominal timeout. LSI is 17-47 kHz on STM32F4 (32 kHz nominal), so the
// real timeout is between ~0.34 s and ~0.94 s for a 500 ms nominal setting.
#ifndef IWDG_TIMEOUT_MS
#define IWDG_TIMEOUT_MS 500
#endif

// Slow thread runs every 250 ms; allow a few missed cycles before refusing
// to kick.
#ifndef IWDG_SLOW_THREAD_MAX_AGE_MS
#define IWDG_SLOW_THREAD_MAX_AGE_MS 1000
#endif

namespace Watchdog
{
    // Start the IWDG. superviseSlowThread = also require SlowThreadAlive().
    void Start(bool superviseSlowThread);

    bool IsRunning();

    // Heartbeat from the slow thread.
    void SlowThreadAlive();

    // Called by the device thread every cycle.
    void Service();

    // Called from the fatal error loop. Outputs are already off there, and
    // kicking keeps the error blink code visible instead of reset-looping.
    void ServiceFatal();

    // Set the sleep flag and reset. Does not return.
    [[noreturn]] void ResetIntoSleep();

    // True once, at boot, if the last reset was a software reset requested
    // by ResetIntoSleep(). Clears the flag.
    bool ConsumeSleepRequest();
}
