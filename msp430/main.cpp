#include <msp430.h>

#include "drivers/clock/clock.h"
#include "drivers/somfy/somfy.h"
#include "drivers/wdt/wdt.h"

volatile unsigned countdown = 0;

void initRelay()
{
    P2DIR |= BIT5;
    P2OUT &= ~BIT5;
}

void relayOn()
{
    P2OUT |= BIT5;
}

void relayOff()
{
    P2OUT &= ~BIT5;
}

class SomfyRtsListenerImpl : public SomfyRtsListener
{
public:
    SomfyRtsListenerImpl(SomfyRtsReceiver& somfy)
        : m_somfy(somfy)
    {
        initRelay();
        m_somfy.setListener(*this);
    }

    void onReceiveFinished() final
    {
        // we're in interrupt context here

        // ignore result
        m_somfy.receive();

        Message msg = m_somfy.getMessage();
        // try matching anyway, it looks like there is a difference between 'super short' button press and normal button press
        if ((msg.frame.remoteId0 == 0x9c) && (msg.frame.remoteId1 == 0x32) && (msg.frame.buttonId == 0xE0)) {
          relayOn();
          countdown = 0xF000;
        }

        m_somfy.clear();

        // will go back to LPM in main loop
    }

    void onReceiveFailed() final
    {
        // we're in interrupt context here

        m_somfy.clear();

        // will go back to LPM in main loop
    }

private:
    SomfyRtsReceiver& m_somfy;
};

SomfyRtsReceiver somfy;
SomfyRtsListenerImpl somfyListener(somfy);

int main()
{
    Wdt().enable(Wdt::WdtTimeoutSlow);

    // set P3 for power saving
    P3DIR = 0xFF;
    P3OUT = 0;

    initFastClock();
    countdown = 0;

    SomfyRtsReceiver somfy;
    somfy.init();
    somfy.enableReceive();

    while(1) {
        if (countdown) {
          countdown--;

          if (countdown == 0) {
              relayOff();
          }
        }

        WDTCTL = WDTPW | WDTCNTCL;
    }
}
