// Native PWM backlight for the supported DSI panel profile. The Apple adapter
// owns serialization/power and keeps requested brightness across panel-off.
// PWM register layout and VBT minimum scaling follow Linux intel_backlight.c.
#ifndef KERN_DSI_BACKLIGHT_HPP
#define KERN_DSI_BACKLIGHT_HPP
#include "kern_dsi_profile.hpp"
#include "kern_xelp_panel_pwm.hpp"
namespace XELP { namespace DSI {
struct Backlight {
    static constexpr uint32_t Control=0xC8250,Period=0xC8254,Duty=0xC8258,Maximum=65535;
    PanelPWM pwm;
    uint32_t control {},minimum {},requested {},applied {},requests {},writes {};
    bool initialized {},faulted {};
    // Stage73: dual-link profile has precision=0/pwmHz=0 by
    // construction (72 readout: capture failMask=8 precision only,
    // PWM ctl enabled/period/duty live), so the precision gate is
    // waived for transport=1 only; single-link criteria unchanged.
    // Capture then seeds requested from duty/period as before.
    // Bits: 1 already,2 profile invalid,4 controller,8 precision!=8,
    // 16 ctl unreadable,32 ctl disabled,64 period zero,
    // 128 period unreadable,256 duty>period.
    uint32_t captureAttempts {},captureFailMask {};
    uint32_t lastCtl {},lastPeriod {},lastDuty {};
    uint32_t profPrecision {},profPwmHz {},profBrightness {};
    uint32_t profMinimum {},profController {},profTransport {};
    bool profBtaDisabled {};
    // setDSIBrightness outcome: branch 0 ok,1 value,2 lock/target,
    // 3 not owned (ownedFailMask),4 not accepted,5 apply incomplete.
    uint32_t reqSeen {},reqRejected {},lastReqValue {},lastReqBranch {};
    uint32_t ownedFailMask {};
    uint32_t bksvSeen {},lastBksvValue {},lastBksvResult {};
    // Stage74 DCS 0x51 receipt: attempts,last 12-bit level,
    // outcome bits 1 precheckA 2 precheckC 4 feA 8 feC
    // 16 dcsA 32 dcsC 64 drainA 128 drainC, host errors.
    uint32_t dcsAttempts {},dcsLevel {},dcsOutcome {},dcsErrorA {},dcsErrorC {};
    uint32_t dcsCreditsA {},dcsCreditsC {},dcsLpA {},dcsLpC {};
    // Stage82 panel reassert receipt (INIT tail): outcome bits
    // 1 preA 2 preC 4 53A 8 53C 16 35A 32 35C 64 44A 128 44C
    // 256 11A 512 11C 1024 29A 2048 29C 4096 drainA 8192 drainC;
    // 0x3FFF = full success, stops retrying.
    uint32_t panelAttempts {},panelOutcome {},panelErrorA {},panelErrorC {};
    // Stage115 brightness formalization: 113 settled DCS
    // acceptance (S1 dual-port LP fe+51, long latch
    // 0x0FFF/0x02AA, Feng saw bright/dark). Probe removed.
    // Runtime bklt requests queue here (coalesced to latest)
    // and publisher thread sends S1 async; 94 Dry-Run
    // swallow retired. bkltState mirrors to BkltReceipt
    // [21]=pending|seq<<8|sentSeq<<24|reqValue<<40
    // [22]=sends|outcome<<32 [23]=level|lastReq<<32
    // [26]=spare [27]=creditsA|creditsC<<32.
    uint64_t bkltState {},bkltOutcome {},bkltLevel {};
    uint64_t bkltExtra {},bkltCredits {};
    uint32_t bkltPending {},bkltSeq {},bkltSentSeq {};
    uint32_t bkltSends {},bkltLastOutcome {};
    // Stage80 BTA: outcome 1 preA 2 preC 4 maxRetA 8 maxRetC
    // 16 anyRxA 32 anyRxC 64 drainA 128 drainC.
    uint32_t btaAttempts {},btaOutcome {};
    // VBT precision=12 max4095. Stage122 perceptual curve:
    // stage121 linear remap proved the chain, but its
    // 0x0555 floor (33% DBV) read as ~60% brightness and
    // the AppleBacklight profile's exponential request
    // curve passed straight through, jumping near full.
    // Floor drops to 0x02AA (stage113 dark phase, proven
    // visible, still never black) and a concave sqrt
    // expands the low end / compresses the high end:
    // level=0x02AA+(0x0FFF-0x02AA)*sqrt(req/65535),
    // integer-only. Boot request 0x0FF1 -> 0x05FE (near
    // stage121 boot level), midpoint 0x0C17, full 0x0FFF.
    static uint32_t dcsLevelFor(uint32_t requested) {
        constexpr uint32_t floor=0x02AA,ceiling=0x0FFF;
        const auto bounded=requested>Maximum?Maximum:requested;
        // scaled = sqrt(bounded/Maximum)*Maximum, i.e.
        // isqrt(bounded*Maximum) in [0,Maximum].
        uint64_t value=uint64_t(bounded)*Maximum;
        uint64_t root=0,bit=uint64_t(1)<<30;
        while(bit>value)bit>>=2;
        while(bit) {
            if(value>=root+bit) { value-=root+bit;root=(root>>1)+bit; }
            else root>>=1;
            bit>>=2;
        }
        return floor+uint32_t((root*(ceiling-floor)+32767)/Maximum);
    }
    bool capture(const Profile &p,uint32_t ctl,uint32_t period,uint32_t duty) {
        ++captureAttempts;lastCtl=ctl;lastPeriod=period;lastDuty=duty;
        profPrecision=p.precision;profPwmHz=p.pwmHz;
        profBrightness=p.brightness;profMinimum=p.minimum;
        profController=p.controller;profTransport=p.transport;
        profBtaDisabled=p.btaDisabled;
        captureFailMask=(initialized?1U:0)|(!p.valid()?2U:0)|
            (p.controller?4U:0)|(p.transport!=1 && p.precision!=8?8U:0)|
            (ctl==UINT32_MAX?16U:0)|(!(ctl&(1U<<31))?32U:0)|
            (!period?64U:0)|(period==UINT32_MAX?128U:0)|
            (duty>period?256U:0);
        if(captureFailMask)return false;
        pwm={period,ctl&(1U<<29)};control=ctl;
        const auto vbtMin=p.minimum>64?64:p.minimum;
        minimum=uint32_t((uint64_t(period)*vbtMin+127)/255);
        applied=duty;requested=uint32_t((uint64_t(duty)*Maximum+period/2)/period);
        initialized=true;return true;
    }
    bool request(uintptr_t value) {
        if(!initialized || faulted || value>Maximum)return false;
        requested=static_cast<uint32_t>(value);++requests;return true;
    }
    uint32_t target() const {
        uint32_t duty=0;pwm.duty(requested,duty);
        // Apple brightness zero is dark. Positive requests respect the panel's
        // VBT minimum; turning the panel off is a separate lifecycle operation.
        return requested && duty<minimum?minimum:duty;
    }
    template<class IO> bool apply(IO &io) {
        if(!initialized || faulted || !io.ready() || !io.readable(Control) ||
           !io.readable(Period) || !io.readable(Duty))return false;
        if(io.read(Control)!=control || io.read(Period)!=pwm.period){faulted=true;return false;}
        const auto duty=target();io.write(Duty,duty);++writes;
        if(!io.ready() || io.read(Duty)!=duty){faulted=true;return false;}
        applied=duty;return true;
    }
};
}}
#endif
