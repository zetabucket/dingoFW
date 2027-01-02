#include "error.h"
#include "config.h"
#include "infomsg.h"
#include "watchdog.h"

Led* Error::statusLed = nullptr;
Led* Error::errorLed = nullptr;

void Error::Initialize(Led *status, Led *error)
{
    statusLed = status;
    errorLed = error;
}

void Error::SetFatalError(FatalErrorType err, MsgSrc src)
{
    static InfoMsg FatalErrorMsg(MsgType::Error, src);
    FatalErrorMsg.Check(true, stConfig.stDevice.nBaseId, static_cast<uint8_t>(err), 0, 0);
    statusLed->Solid(false);
    while (true)
    {
        errorLed->Code(static_cast<uint8_t>(err));

        // RX7 fork: outputs are off in every fatal path; keep the IWDG fed
        // so the error stays latched with its blink code, rather than
        // reset-looping and briefly re-energising outputs on each boot.
        Watchdog::ServiceFatal();
    }
}