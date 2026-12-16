#include "grayhill_button.h"
#include "keypad_button.h"

void UpdateButtonLedGrayhill(KeypadButton* btn)
{
    if (!btn->pConfig->bEnabled)
        return;

    // Start from off each update, so an LED goes dark when no value selects it
    btn->bLed[0] = false;
    btn->bLed[1] = false;
    btn->bLed[2] = false;

    for (uint8_t i = 0; i < 4; i++)
    {
        // Test the mapped value, not the pointer (the pointer is never null)
        if (static_cast<uint8_t>(*btn->pLedVars[i]) == 1)
        {
            btn->bLed[0] = (btn->pConfig->nColors[i] & 0x01) > 0; // Bit 0
            btn->bLed[1] = (btn->pConfig->nColors[i] & 0x02) > 0; // Bit 1
            btn->bLed[2] = (btn->pConfig->nColors[i] & 0x04) > 0; // Bit 2
        }
    }

    // Fault LEDs takes precedence over value LEDs
    if (*btn->pFaultLedVar == 1)
    {
        btn->bLed[0] = (btn->pConfig->nFaultColor & 0x01) > 0; // Bit 0
        btn->bLed[1] = (btn->pConfig->nFaultColor & 0x02) > 0; // Bit 1
        btn->bLed[2] = (btn->pConfig->nFaultColor & 0x04) > 0; // Bit 2
    }
}