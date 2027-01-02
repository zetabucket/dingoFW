#include "can_input.h"
#include "dbc.h"

bool CanInput::CheckMsg(CANRxFrame rx)
{
    if (!pConfig->bEnabled)
        return false;
    if (pConfig->nIDE &&
        (pConfig->nID != rx.EID))
        return false;
    if (!pConfig->nIDE &&
        (pConfig->nID != rx.SID))
        return false;
    if (pConfig->nBitLength == 0)
        return false;

    nLastRxTime = SYS_TIME;

    fVal = Dbc::DecodeFloat(rx.data8, pConfig->nStartBit, pConfig->nBitLength,
                            pConfig->fFactor, pConfig->fOffset,
                            pConfig->eByteOrder, pConfig->bSigned);

    // Use Input to enable momentary/latching
    fOutput = input.Check(pConfig->eMode, false, Evaluate(fVal));

    return true;
}

bool CanInput::Evaluate(float fValue)
{
    switch (pConfig->eOperator)
    {
    case Operator::Equal:
        return fValue == pConfig->fOperand;
    case Operator::NotEqual:
        return fValue != pConfig->fOperand;
    case Operator::GreaterThan:
        return fValue > pConfig->fOperand;
    case Operator::LessThan:
        return fValue < pConfig->fOperand;
    case Operator::GreaterThanOrEqual:
        return fValue >= pConfig->fOperand;
    case Operator::LessThanOrEqual:
        return fValue <= pConfig->fOperand;
    case Operator::BitwiseAnd:
        return ((uint32_t)fValue & (uint32_t)pConfig->fOperand) > 0;
    case Operator::BitwiseNand:
        return !(((uint32_t)fValue & (uint32_t)pConfig->fOperand) > 0);
    }

    return false;
}

void CanInput::CheckTimeout()
{
    if (!pConfig->bTimeoutEnabled)
    {
        bTimedOut = false;
        return;
    }

    if (SYS_TIME - nLastRxTime > pConfig->nTimeout)
    {
        bTimedOut = true;

        if (pConfig->bTimeoutUseValue)
        {
            // RX7 fork: go to the configured safe value. The latch logic is
            // bypassed so the fallback state cannot toggle.
            fVal = pConfig->fTimeoutValue;
            fOutput = Evaluate(fVal) ? 1.0f : 0.0f;
        }
        else
        {
            fVal = 0;
            fOutput = 0;
        }
    }
    else
    {
        bTimedOut = false;
    }
}