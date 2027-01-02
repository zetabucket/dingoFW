#include "watchdog.h"
#include "hal.h"

#if HAS_IWDG

// Two words in RAM that crt0 does not clear (.ram0 is NOLOAD, no-init).
// Both must match, and the reset must be a software reset, before the boot
// code treats it as a sleep request. Random power-up RAM content is very
// unlikely to pass all three checks.
static constexpr uint32_t SLEEP_MAGIC = 0x534C4550; // "SLEP"
__attribute__((section(".ram0"))) static volatile uint32_t nSleepMagic;
__attribute__((section(".ram0"))) static volatile uint32_t nSleepMagicInv;

// LSI nominal 32 kHz / 64 = 500 Hz, so one reload count = 2 ms.
static constexpr uint32_t IWDG_TICK_MS = 2;
static constexpr uint32_t IWDG_RELOAD = IWDG_TIMEOUT_MS / IWDG_TICK_MS;
static_assert(IWDG_RELOAD >= 1 && IWDG_RELOAD <= 0x0FFF, "IWDG reload out of range");

static const WDGConfig wdgCfg = {
    .pr = STM32_IWDG_PR_64,
    .rlr = STM32_IWDG_RL(IWDG_RELOAD)
};

static volatile bool bRunning = false;
static volatile bool bSuperviseSlow = false;
static volatile uint32_t nSlowLastMs = 0;

static uint32_t NowMs()
{
    return TIME_I2MS(chVTGetSystemTimeX());
}

void Watchdog::Start(bool superviseSlowThread)
{
    bSuperviseSlow = superviseSlowThread;
    nSlowLastMs = NowMs();
    wdgStart(&WDGD1, &wdgCfg);
    bRunning = true;
}

bool Watchdog::IsRunning()
{
    return bRunning;
}

void Watchdog::SlowThreadAlive()
{
    nSlowLastMs = NowMs();
}

void Watchdog::Service()
{
    if (!bRunning)
        return;

    if (bSuperviseSlow)
    {
        uint32_t nAge = NowMs() - nSlowLastMs;
        if (nAge > IWDG_SLOW_THREAD_MAX_AGE_MS)
            return; // Slow thread stalled: stop kicking, let the IWDG reset us
    }

    wdgReset(&WDGD1);
}

void Watchdog::ServiceFatal()
{
    if (bRunning)
        wdgReset(&WDGD1);
}

void Watchdog::ResetIntoSleep()
{
    nSleepMagic = SLEEP_MAGIC;
    nSleepMagicInv = ~SLEEP_MAGIC;
    __DSB();
    NVIC_SystemReset();
    while (true) {}
}

bool Watchdog::ConsumeSleepRequest()
{
    uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF; // Reset flags are sticky; clear them for next boot

    bool bRequested = (nSleepMagic == SLEEP_MAGIC) &&
                      (nSleepMagicInv == ~SLEEP_MAGIC) &&
                      ((csr & RCC_CSR_SFTRSTF) != 0) &&
                      ((csr & RCC_CSR_IWDGRSTF) == 0);

    nSleepMagic = 0;
    nSleepMagicInv = 0;

    return bRequested;
}

#else // !HAS_IWDG

void Watchdog::Start(bool) {}
bool Watchdog::IsRunning() { return false; }
void Watchdog::SlowThreadAlive() {}
void Watchdog::Service() {}
void Watchdog::ServiceFatal() {}
void Watchdog::ResetIntoSleep() { NVIC_SystemReset(); while (true) {} }
bool Watchdog::ConsumeSleepRequest() { return false; }

#endif
