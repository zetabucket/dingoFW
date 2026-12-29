// RX-7 bench test build (make RX7_PWM_TEST=1) for checking a dingoPDM PCBA.
//
// At every power-up the stored configuration is replaced, in RAM only, by:
//   - CAN 250 kbit/s (ZombieVerter CAN3, with the Grayhill J1939 keypads)
//   - CAN inputs 1-8: standard ID 0x2E5 from the VCU, byte n-1 = PWM duty %
//     for output n, "on" when the duty is above 0, 500 ms timeout
//   - outputs 1-8: switched by CAN input n, PWM 200 Hz, duty = CAN input n
//     value (0-100 %), no soft start
//   - conservative protection for test loads: 5 A limit, 10 A inrush for
//     200 ms, latch off on overcurrent (no auto reset)
// Everything else is the firmware default. Flash is not written unless you
// press Burn in dingoConfig, and a normal build ignores all of this.
//
// Fail-safe: if 0x2E5 stops for 500 ms the CAN inputs read 0 and every
// output turns off.
#ifdef RX7_PWM_TEST

#include "rx7_pwm_test.h"
#include "config.h"
#include "param_protocol.h"
#include "can_input.h"

extern CanInput canIn[NUM_CAN_INPUTS];

namespace {

constexpr uint32_t kDimmerId = 0x2E5;
constexpr uint8_t kTestOutputs = (NUM_OUTPUTS < 8) ? NUM_OUTPUTS : 8;

// Position of a variable in pVarMap, the index the config fields use.
uint16_t VarIndex(const float *p)
{
    for (uint16_t i = 0; i < VAR_MAP_SIZE; i++)
        if (pVarMap[i] == p)
            return i;
    return 0; // ALWAYS_FALSE: an unmatched input keeps the output off
}

}

void Rx7PwmTestConfig()
{
    SetAllDefaultParams();

    stConfig.stDevice.eCanSpeed = CanBitrate::Bitrate_250K;

#if NUM_OUTPUTS > 0
    for (uint8_t i = 0; i < kTestOutputs; i++)
    {
        Config_CanInput &in = stConfig.stCanInput[i];
        in.bEnabled = true;
        in.bTimeoutEnabled = true;
        in.nTimeout = 500;
        in.nIDE = 0;
        in.nID = kDimmerId;
        in.nStartBit = i * 8;
        in.nBitLength = 8;
        in.fFactor = 1.0f;
        in.fOffset = 0.0f;
        in.eByteOrder = ByteOrder::LittleEndian;
        in.bSigned = false;
        in.eOperator = Operator::GreaterThan;
        in.fOperand = 0.0f;
        in.eMode = InputMode::Momentary;

        Config_Output &out = stConfig.stOutput[i];
        out.bEnabled = true;
        out.nInput = VarIndex(&canIn[i].fOutput);
        out.fCurrentLimit = 5.0f;
        out.fInrushLimit = 10.0f;
        out.nInrushTime = 200;
        out.eResetMode = ProfetResetMode::None;
        out.nPrimaryOutput = -1;

        out.stPwm.bEnabled = true;
        out.stPwm.bSoftStart = false;
        out.stPwm.bVariableDutyCycle = true;
        out.stPwm.nDutyCycleInput = VarIndex(&canIn[i].fVal);
        out.stPwm.nDutyCycleInputDenom = 1;
        out.stPwm.nMinDutyCycle = 0;
        out.stPwm.nFreq = 200;
    }
#endif
}

#endif // RX7_PWM_TEST
