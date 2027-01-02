#include "kern_dsi_backlight.hpp"
#include <cassert>
#include <cstdio>
#include <map>
using namespace XELP::DSI;
struct IO {
    bool owned=true,drop=false;unsigned writes=0;
    std::map<uint32_t,uint32_t> regs{{Backlight::Control,0x80000000},{Backlight::Period,480},{Backlight::Duty,154}};
    bool ready(){return owned;}
    bool readable(uint32_t reg){return regs.count(reg);}
    uint32_t read(uint32_t reg){return regs.at(reg);}
    void write(uint32_t reg,uint32_t value){assert(reg==Backlight::Duty && owned);++writes;if(!drop)regs[reg]=value;}
};
int main() {
    Profile p;p.status=ProfileStatus::Valid;p.precision=8;p.minimum=6;
    Backlight b;IO io;
    assert(b.capture(p,0x80000000,480,154) && b.requested==21026 && b.minimum==11);
    assert(!b.capture(p,0x80000000,480,154));
    for(auto value:{0U,1U,32768U,65535U}) {
        assert(b.request(value));const auto before=io.writes;
        // Deferred requests have no IO dependency and must not relight the panel.
        assert(io.writes==before);assert(b.apply(io));
        assert(b.applied==(value==0?0U:value==1?11U:value==32768?240U:480U));
    }
    const auto requested=b.requested;
    assert(!b.request(65536) && !b.request(0x100000001ULL) && b.requested==requested);
    io.owned=false;auto writes=io.writes;assert(!b.apply(io) && io.writes==writes && !b.faulted);
    io.owned=true;io.regs[Backlight::Period]=481;
    assert(!b.apply(io) && b.faulted && io.writes==writes && !b.request(123));
    Backlight dropped;IO bad;assert(dropped.capture(p,0x80000000,480,154));
    assert(dropped.request(0));bad.drop=true;
    assert(!dropped.apply(bad) && dropped.faulted && dropped.applied==154);
    for(unsigned which=0;which<5;++which) {
        Backlight invalid;auto profile=p;
        if(which==0)profile.controller=1;if(which==1)profile.precision=16;
        assert(!invalid.capture(profile,which==2?0:0x80000000,which==3?0:480,which==4?481:154));
    }
    // Stage73: dual-link precision=0 waived (transport=1 only);
    // capture seeds requested from duty/period. Single-link
    // precision!=8 still fails (multi below).
    Backlight dual;auto dp=p;dp.precision=0;dp.pwmHz=0;dp.transport=1;dp.minimum=0;
    assert(dual.capture(dp,0x80000000,480,154) && dual.initialized);
    assert(dual.requested==21026 && dual.minimum==0);
    assert(dual.captureAttempts==1 && dual.captureFailMask==0);
    assert(dual.lastCtl==0x80000000 && dual.lastPeriod==480 && dual.lastDuty==154);
    assert(dual.profPrecision==0 && dual.profPwmHz==0 && dual.profTransport==1);
    Backlight multi;auto mp=p;mp.precision=0;
    assert(!multi.capture(mp,0,0,1) && multi.captureFailMask==(8|32|64|256));
    assert(b.captureAttempts==2 && b.captureFailMask==1);
    Backlight wide;assert(wide.capture(p,0x80000000,1000000,500000));
    assert(wide.captureFailMask==0 && wide.profPrecision==8);
    assert(wide.request(65535) && wide.target()==1000000);
    // Stage122: perceptual sqrt curve on [0x02AA,0x0FFF];
    // zero is the proven-visible floor, never black, and
    // the concave shape counters the profile exponential.
    assert(Backlight::dcsLevelFor(0)==0x02AA);
    assert(Backlight::dcsLevelFor(4081)==0x05FE);
    assert(Backlight::dcsLevelFor(8734)==0x0788);
    assert(Backlight::dcsLevelFor(17497)==0x098E);
    assert(Backlight::dcsLevelFor(32768)==0x0C17);
    assert(Backlight::dcsLevelFor(65535)==0x0FFF);
    assert(Backlight::dcsLevelFor(65536)==0x0FFF);
    uint32_t previous=Backlight::dcsLevelFor(0);
    for(uint32_t request=1;request<=65535;++request) {
        const auto level=Backlight::dcsLevelFor(request);
        assert(level>=previous && level>=0x02AA && level<=0x0FFF);
        previous=level;
    }
    puts("PASS DSI backlight: Apple range, VBT floor, zero duty, deferred request, 64-bit scaling, ownership/readback failure");
}
