#include "ch.h"
#include "hal.h"
#include "device.h"
#include "watchdog.h"

/*
 * Application entry point.
 */
int main(void) {
  
  halInit();
  chSysInit();

  // RX7 fork: finish a sleep request that reset the MCU to stop the IWDG.
  if (Watchdog::ConsumeSleepRequest())
    SleepAtBoot();
  
  chThdSleepMilliseconds(500);
  
  InitDevice();
  
  while (true) {
    chThdSleepMilliseconds(500);
  }
}
