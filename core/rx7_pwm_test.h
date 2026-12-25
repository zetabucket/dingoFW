#pragma once

// RX-7 bench test build (make RX7_PWM_TEST=1): the dingoPDM configures itself
// at every power-up to follow the ZombieVerter keypad dimmer, with nothing to
// set in dingoConfig. See core/rx7_pwm_test.cpp.
#ifdef RX7_PWM_TEST
void Rx7PwmTestConfig();
#endif
