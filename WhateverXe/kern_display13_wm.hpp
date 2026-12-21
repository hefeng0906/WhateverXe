// Display 13 RGB watermarks (linear and uncompressed, unrotated Y-tiled). Equations follow Linux v6.12 i915
// skl_watermark.c (MIT): skl_wm_method1/2, skl_compute_plane_wm and
// skl_compute_transition_wm, plus native programming and direct-writer latch
// conditions. CPU fixtures alone do not qualify hardware scanout.
#ifndef KERN_DISPLAY13_WM_HPP
#define KERN_DISPLAY13_WM_HPP
#include <stdint.h>
#include "kern_display13_fb_irq.hpp"
namespace Display13WM {
constexpr uint32_t Enabled=1U<<31;
// Caller holds the display owner lock. Shared clock/engine changes need all
// pipes idle; a power release only tests the pipes in its actual domain mask.
// Pending latches count for power release, but cold clock invalidation may
// retire a stopped pipe's old certificate after the hardware stop is proven.
template<class Pipe,unsigned N> uint32_t busyPipes(const Pipe (&pipes)[N],bool pending=false) {
    static_assert(N<=32,"pipe mask overflow");
    uint32_t mask=0;
    for(unsigned i=0;i<N;++i)
        if(pipes[i].wmProgramming || pipes[i].wmCommitting || (pending && pipes[i].wmPending))mask|=1U<<i;
    return mask;
}
enum class Status : uint32_t {Unavailable,Complete,Input,WM0,SAGV,MailboxBusy,MailboxTimeout,MailboxError,Readback,Power,CommitTimeout,Conflict};
// CPU certificates are prerequisites only. The caller still owns each active
// FB mutex and validates hardware at current/target Hz before a shared crawl.
template<class Pipe,unsigned N> bool clockConsumersReady(const Pipe (&pipes)[N],uint32_t active,uint64_t hz) {
    static_assert(N<32,"pipe mask overflow");
    if(!hz || !active || (active&~((1U<<N)-1)) || busyPipes(pipes))return false;
    for(unsigned p=0;p<N;++p)if(active&(1U<<p))
        if(!pipes[p].memoryFramebuffer || pipes[p].destroyingPath || pipes[p].wmPending ||
           pipes[p].wmLatch.status!=Status::Complete || pipes[p].watermarkClockHz!=hz)return false;
    return true;
}
struct Latency {
    Status status {Status::Unavailable};
    uint32_t raw[2] {},us[6] {},sagvUs {},mailboxStatus {},writes {},delayUs {};
};
// Linux gen12_get_dram_info explicitly disables the older WM0 DIMM adjustment.
// Callers pass a newly queried PCODE reply; the Linux table is only a fixture.
inline Latency decodeLatency(uint32_t first,uint32_t second,uint32_t sagvUs) {
    Latency l;l.raw[0]=first;l.raw[1]=second;l.sagvUs=sagvUs;
    if(!sagvUs || sagvUs>65535) {l.status=Status::SAGV;return l;}
    for(unsigned i=0;i<6;++i)l.us[i]=(l.raw[i/4]>>(8*(i%4)))&255;
    unsigned valid=6;
    for(unsigned i=1;i<6;++i)if(!l.us[i]) {
        valid=i;for(unsigned j=i+1;j<6;++j)l.us[j]=0;break;
    }
    if(!l.us[0])for(unsigned i=0;i<valid;++i)l.us[i]+=3;
    l.status=Status::Complete;return l;
}
constexpr uint32_t Mailbox=0x138124,Data=0x138128,Data1=0x13812C;
// Caller owns the common PCODE/display lock. Refuse a busy predecessor without
// touching its data. Linux's read uses 500us fast + 20ms slow polling.
template<class IO> bool readMailbox(IO &io,Latency &l,uint32_t command,uint32_t input,uint32_t &reply) {
    if(!io.readable(Mailbox) || !io.readable(Data) || !io.readable(Data1)) {l.status=Status::Unavailable;return false;}
    auto status=io.read(Mailbox);l.mailboxStatus=status;
    if(status==UINT32_MAX) {l.status=Status::Readback;return false;}
    if(status&Enabled) {l.status=Status::MailboxBusy;return false;}
    io.write(Data,input);io.write(Data1,0);io.write(Mailbox,Enabled|command);l.writes+=3;
    unsigned elapsed=0;
    for(;;) {
        status=io.read(Mailbox);l.mailboxStatus=status;
        if(status==UINT32_MAX) {l.status=Status::Readback;return false;}
        if(!(status&Enabled))break;
        if(elapsed>=20500) {l.status=Status::MailboxTimeout;return false;}
        const auto delay=elapsed<500 ? 10U : 1000U;
        io.delayUs(delay);elapsed+=delay;l.delayUs+=delay;
    }
    if(status&255) {l.status=Status::MailboxError;return false;}
    reply=io.read(Data);
    if(reply==UINT32_MAX) {l.status=Status::Readback;return false;}
    l.status=Status::Complete;return true;
}
template<class IO> Latency queryLatency(IO &io) {
    Latency l;uint32_t first=0,second=0,sagv=0;
    if(!readMailbox(io,l,6,0,first))return l;l.raw[0]=first;
    if(!readMailbox(io,l,6,1,second))return l;l.raw[1]=second;
    if(!readMailbox(io,l,0x23,0,sagv))return l;l.sagvUs=sagv;
    auto decoded=decodeLatency(first,second,sagv);
    decoded.mailboxStatus=l.mailboxStatus;decoded.writes=l.writes;decoded.delayUs=l.delayUs;
    return decoded;
}
inline uint64_t ceilDiv(uint64_t n,uint64_t d) {return n/d+(n%d!=0);}
// Display>=9 PIPE_WM_LINETIME is a pixel-rate quantity in 1/8us units,
// rounded up and saturated, not masked and not divided by CDCLK. ADL-N
// does not have the BXT/GLK IPC divide-by-two workaround.
inline uint32_t pipeLineTime(uint32_t htotal,uint64_t pixelHz) {
    if(!htotal || htotal>16384 || !pixelHz || pixelHz>2000000000ULL)return 0;
    const auto value=ceilDiv(uint64_t(htotal)*8000000,pixelHz);
    return value>511 ? 511 : static_cast<uint32_t>(value);
}
inline uint64_t fixedDiv(uint64_t n,uint64_t d) {
    // Avoid shifting a large latency*pixel-rate numerator into overflow.
    return (n/d)*65536+((n%d)*65536)/d;
}
struct Level {
    uint32_t blocks {},lines {},minimum {};
    bool enable {};
    uint32_t encoded() const {return enable ? Enabled|(lines<<14)|blocks : 0;}
};
struct Plan {
    Status status {Status::Unavailable};
    Level normal[6],transition,sagv,sagvTransition;
    uint32_t allocation {},width {},htotal {},height {};
    uint64_t pixelHz {};
    bool yTiled {};
};
// Linear 32bpp RGB8888 or RGB2101010. The +1 block in blocks-per-line and method1, one-line
// minimum, 10% DDB margin and strict allocation inequality are all required.
inline Level linearLevel(uint32_t width,uint32_t htotal,uint64_t pixelHz,uint32_t latencyUs,uint32_t allocation) {
    Level l;
    if(!latencyUs || !width || width>16384 || htotal<width || htotal>16384 ||
       !pixelHz || pixelHz>2000000000ULL || latencyUs>65793 || !allocation || allocation>4096)return l;
    const auto bpl=ceilDiv(uint64_t(width)*4,512)+1;
    const auto lineTime=ceilDiv(uint64_t(htotal)*1000000,pixelHz);
    const auto method1=fixedDiv(uint64_t(latencyUs)*pixelHz*4,512000000)+65536;
    const auto method2=ceilDiv(uint64_t(latencyUs)*pixelHz,uint64_t(htotal)*1000000)*bpl*65536;
    const bool shortLine=uint64_t(htotal)*4<512 && uint64_t(width)*4<512;
    const auto selected=shortLine || latencyUs>=lineTime ? method2 : method1;
    auto blocks=ceilDiv(selected,65536)+1;
    if(blocks<bpl)blocks=bpl;
    const auto lines=ceilDiv(selected,bpl*65536);
    const auto minimum=blocks+ceilDiv(blocks,10)+1;
    if(lines>255 || blocks>4095 || minimum>allocation)return l;
    l.blocks=static_cast<uint32_t>(blocks);l.lines=static_cast<uint32_t>(lines);
    l.minimum=static_cast<uint32_t>(minimum);l.enable=true;return l;
}
// The native primary switches from GOP linear to Y-tiled RGB. Display13
// uses a four-scanline tile minimum and fractional blocks per scanline.
// The writer uses the native VA; the owner has an independent uncached map.
// Bind both by their physical BAR, while checking the writer against native VA.
inline bool writerMapping(uint64_t writerBase,uint64_t nativeBase,uint64_t nativePhysical,uint64_t nativeLength,
                          uint64_t ownerPhysical,uint64_t ownerLength) {
    return writerBase && writerBase==nativeBase && nativePhysical && nativePhysical==ownerPhysical &&
        nativeLength==0x1000000 && ownerLength==nativeLength;
}
inline bool supportedRGBControl(uint32_t ctl) {
    const auto tile=(ctl>>10)&7,format=(ctl>>23)&31;
    // ICL+ RGB2101010 (4) and RGB8888 (8) both use four bytes per pixel.
    // Native dual-display reconfiguration may select the 30-bit format.
    return ctl!=UINT32_MAX && (format==4 || format==8) && (tile==0 || tile==4) &&
        !(ctl&((1U<<15)|(1U<<4)|3U)); // No CCS/media compression or rotation.
}
// Wa_22012358565: ADL-P Display13 needs one programmable slot for a
// four-byte RGB primary. Preserve format, tiling and all unrelated fields.
inline uint32_t arbitrationControl(uint32_t control) {
    return (control&Enabled) && supportedRGBControl(control) ?
        (control&~(7U<<28))|(1U<<28) : control;
}
inline uint32_t cursorWidth(uint32_t control) {
    if(control==UINT32_MAX)return 0;
    switch(control&0x27) {
        case 7:case 39:return 64;
        case 2:case 34:return 128;
        case 3:case 35:return 256;
        default:return 0;
    }
}
inline bool cursorWidthSupported(uint32_t width) {
    return width==64 || width==128 || width==256;
}
inline bool cursorMatches(uint32_t control,uint32_t width,bool allowDisabled=false) {
    if(control==UINT32_MAX || !cursorWidthSupported(width))return false;
    return (!(control&0x27) && allowDisabled) || cursorWidth(control)==width;
}
inline Level yTiledLevel(uint32_t width,uint32_t htotal,uint64_t pixelHz,uint32_t latencyUs,uint32_t allocation) {
    Level l;
    if(!latencyUs || !width || width>16384 || htotal<width || htotal>16384 ||
       !pixelHz || pixelHz>2000000000ULL || latencyUs>65793 || !allocation || allocation>4096)return l;
    const auto tileBlocks=ceilDiv(uint64_t(width)*4*4,512)+1;
    const auto bpl=tileBlocks*65536/4;
    auto selected=ceilDiv(uint64_t(latencyUs)*pixelHz,uint64_t(htotal)*1000000)*bpl;
    if(selected<4*bpl)selected=4*bpl;
    auto blocks=ceilDiv(selected,65536)+1;
    if(blocks<ceilDiv(bpl,65536))blocks=ceilDiv(bpl,65536);
    const auto lines=ceilDiv(selected,bpl);
    const auto extra=lines%4 ? 8-lines%4 : 4;
    auto minimum=ceilDiv((lines+extra)*bpl,65536);
    if(minimum<blocks)minimum=blocks;
    ++minimum;
    if(lines>255 || blocks>4095 || minimum>allocation)return l;
    l.blocks=static_cast<uint32_t>(blocks);l.lines=static_cast<uint32_t>(lines);
    l.minimum=static_cast<uint32_t>(minimum);l.enable=true;return l;
}
inline Level transition(Level wm0,uint32_t allocation,bool ipc,uint32_t yTileMinimum=0) {
    Level l;if(!ipc || !wm0.enable)return l;
    auto selected=wm0.blocks-1;
    if(selected<2*yTileMinimum)selected=2*yTileMinimum;
    const auto blocks=selected+15; // Selected ceil + minimum4 + amount10 +1.
    auto minimum=blocks+1;if(minimum<wm0.minimum)minimum=wm0.minimum;
    if(blocks>4095 || minimum>allocation)return l;
    l.blocks=blocks;l.minimum=minimum;l.enable=true;return l;
}
inline Plan plan(uint32_t width,uint32_t htotal,uint64_t pixelHz,uint32_t allocation,const Latency &latency,bool ipc,bool yTiled=false,uint32_t height=0) {
    Plan p;p.height=height;p.width=width;p.htotal=htotal;p.pixelHz=pixelHz;p.allocation=allocation;p.yTiled=yTiled;
    if(latency.status!=Status::Complete)return p;
    auto level=yTiled ? yTiledLevel : linearLevel;
    for(unsigned i=0;i<6;++i)p.normal[i]=level(width,htotal,pixelHz,latency.us[i],allocation);
    if(!p.normal[0].enable) {p.status=Status::WM0;return p;}
    const auto tileMinimum=yTiled ? static_cast<uint32_t>(ceilDiv(uint64_t(width)*16,512)+1) : 0;
    p.transition=transition(p.normal[0],allocation,ipc,tileMinimum);
    p.sagv=level(width,htotal,pixelHz,latency.sagvUs+latency.us[0],allocation);
    p.sagvTransition=transition(p.sagv,allocation,ipc,tileMinimum);
    // A complete calculation may legitimately disable higher/transition/SAGV
    // levels that exceed this allocation. SAGV admission must inspect enable.
    p.status=Status::Complete;return p;
}
struct Program {
    Status status {Status::Unavailable};
    uint32_t writes {},readbacks {},lastReg {},expected {},observed {};
};
// Caller holds the selected native framebuffer mutex and display owner
// lock, verifies DDB/plane identity, and supplies the native register writer.
// Normal0..5, transition, and the two SAGV registers all precede the surface
// trigger. Posting reads establish programming, never scanout retirement.
template<class IO> Program program(IO &io,const Plan &p,bool cursor,bool wm0Only,unsigned pipeIndex=0) {
    Program r;
    if(pipeIndex>=3) {r.status=Status::Input;return r;}
    if(p.status!=Status::Complete || !p.normal[0].enable)return r;
    if(!p.sagv.enable) {r.status=Status::SAGV;return r;}
    const uint32_t base=(cursor ? 0x70140 : 0x70240)+0x1000*pipeIndex;
    uint32_t regs[9] {},values[9] {};
    for(unsigned i=0;i<6;++i) {regs[i]=base+4*i;values[i]=wm0Only && i ? 0 : p.normal[i].encoded();}
    regs[6]=base+0x28;values[6]=wm0Only ? 0 : p.transition.encoded();
    regs[7]=base+0x18;values[7]=p.sagv.encoded();
    regs[8]=base+0x1C;values[8]=p.sagvTransition.encoded();
    if(!io.readable(0x45404))return r;
    const auto wells=io.read(0x45404);
    if(!Display13FBIRQ::powered(wells,pipeIndex)) {r.status=Status::Power;return r;}
    for(auto reg:regs)if(!io.readable(reg))return r;
    for(unsigned i=0;i<9;++i) {
        r.lastReg=regs[i];r.expected=values[i];
        io.write(regs[i],values[i]);++r.writes;
        r.observed=io.read(regs[i]);++r.readbacks;
        if(r.observed!=values[i]) {r.status=Status::Readback;return r;}
    }
    r.status=Status::Complete;return r;
}
// G11 dual-link WM admission: transport=1 profile, DSI wiring bit0,
// pipe0 owned by DSI0, lifecycle target, and the call site's positive
// identity (binding pipe/ddi or config record). Pure logic so fixture
// extraction of the adapter bodies keeps compiling.
inline bool dualLinkWM(uint32_t transport,uint32_t wiringDSI,unsigned pipe,
                       uint32_t dsi0Pipe,bool lifecycleTarget,bool identity) {
    return transport==1 && wiringDSI==1 && pipe==0 && dsi0Pipe==0 &&
        lifecycleTarget && identity;
}
struct Snapshot {
    const Plan *primary {},*cursor {};
    uint32_t primaryDDB {},cursorDDB {},primarySurface {},cursorSurface {},ipc {};
    uint64_t nativeClockHz {};
    bool wm0Only {},cursorActive {};
    uint32_t pipeLineTime {};
    uint64_t pipePixelHz {};
    unsigned pipeIndex {}; // Display pipe, not physical HDMI DDI or framebuffer index.
    Display13Transcoder::Bindings transcoders;
    // G15: dual-link transcoder timing register holds the per-link total
    // (1440) while the plan carries the logical-pipe canonical htotal
    // (4060). 0 = register total must equal plan htotal (all legacy
    // callers). Nonzero also requires register active == plan width/2.
    uint32_t registerHtotal {};
    // 61a inherited-clock inputs for the true latch/backing
    // paths: firmware CDCLK snapshot (nativeHz units, 0 =
    // unavailable) and pipe underruns since boot (UINT64_MAX =
    // unavailable). Defaults keep legacy callers donor-only.
    uint64_t firmwareNativeHz {};
    uint64_t underruns {UINT64_MAX};
};
// FlushTriggerPackets writes these native packets in append order. A flip
// queued after WM enable may supersede the surface sampled at enable time.
// Take intent before the flush; never turn the post-flush MMIO value into proof.
// c004fc1a hwUpdateCursorMemory gives each actual pipe two 256KiB
// buffers from controller+DC0; hwSetCursorState writes the selected native
// framebuffer+4AD0 buffer directly, outside FlushTriggerPackets.
struct DirectCursorSurface {
    bool valid {},applied {};
    uint32_t surface {};
};
inline DirectCursorSurface directCursorSurface(uint32_t base,unsigned pipe,unsigned index,
                                               uint32_t first,uint32_t second,uint32_t observed) {
    DirectCursorSurface r;
    const auto expected=uint64_t(base)+(uint64_t(pipe)<<19);
    if(pipe>=3 || index>=2 || !base || (base&4095) || expected+0x40000>UINT32_MAX ||
       first!=expected || second!=expected+0x40000)return r;
    r.valid=true;r.surface=index ? second : first;r.applied=observed==r.surface;
    return r;
}
struct TriggerPacket { uint32_t reg,value,dirty; };
struct TriggerSurfaces {
    bool valid {};
    uint32_t primary {},cursor {},changed {};
};
inline TriggerSurfaces triggerSurfaces(const TriggerPacket *packets,uint32_t count,
                                      uint32_t primary,uint32_t cursor,unsigned pipeIndex=0) {
    TriggerSurfaces r {false,primary,cursor,0};
    if(pipeIndex>=3 || count>64 || (count && !packets))return r;
    const uint32_t bank=pipeIndex*0x1000;
    for(unsigned i=0;i<count;++i) {
        const auto &p=packets[i];
        if(p.reg!=0x7019C+bank && p.reg!=0x70084+bank)continue;
        if(p.value==UINT32_MAX || (p.value&4095))return r;
        if(p.reg==0x7019C+bank) {r.primary=p.value;r.changed|=1;}
        else {r.cursor=p.value;r.changed|=2;}
    }
    r.valid=true;return r;
}
// These linear RGB/cursor WM and PIPE_WM_LINETIME equations do not consume
// CDCLK. An unchanged hardware-verified plan is valid at another clock when
// every consumer still fits its bandwidth. A clock request alone is no proof.
inline bool clockFits(const Snapshot &s,uint64_t nativeHz) {
    return s.primary && s.primary->status==Status::Complete && nativeHz &&
        s.primary->pixelHz && s.primary->pixelHz<=nativeHz/2 && s.pipePixelHz &&
        s.pipePixelHz<=nativeHz/2 && s.pipeLineTime==pipeLineTime(s.primary->htotal,s.pipePixelHz) &&
        (!s.cursorActive || (s.cursor && s.cursor->status==Status::Complete &&
            s.cursor->pixelHz && s.cursor->pixelHz<=nativeHz/2));
}
// G16 read-only dual-plan evaluation: canonical and shadow plans
// from identical inputs, shadow computed even when canonical is
// not Complete (the G15r shadow path only recorded on canonical
// success, losing exactly the failure comparison). Primary-only
// clockFits per plan with that plan's own linetime; when the
// CDCLK readout is not Complete, fitsValid is false and the fits
// booleans must be read as unavailable, not false. bareFits is
// the raw pixelHz<=nativeHz/2 comparison, kept separate so a
// non-Complete plan is never confused with insufficient CDCLK.
// CPU only: no register, plane or pipe state is touched.
struct DualEvaluation {
    Plan canonical,shadow;
    bool bareFits {},canonicalFits {},shadowFits {},fitsValid {};
};
inline DualEvaluation evaluateDual(uint32_t width,uint32_t height,
        uint64_t pixelHz,uint32_t allocation,const Latency &latency,
        bool ipc,bool yTiled,uint32_t canonicalHtotal,
        uint32_t shadowHtotal,uint64_t nativeHz,bool clockComplete) {
    DualEvaluation r;
    r.canonical=plan(width,canonicalHtotal,pixelHz,allocation,
        latency,ipc,yTiled,height);
    r.shadow=plan(width,shadowHtotal,pixelHz,allocation,
        latency,ipc,yTiled,height);
    r.fitsValid=clockComplete && nativeHz;
    if(r.fitsValid) {
        r.bareFits=pixelHz && pixelHz<=nativeHz/2;
        const Plan *plans[2]={&r.canonical,&r.shadow};
        bool *fits[2]={&r.canonicalFits,&r.shadowFits};
        for(unsigned i=0;i<2;++i) {
            Snapshot s;s.primary=plans[i];s.pipePixelHz=pixelHz;
            s.pipeLineTime=pipeLineTime(plans[i]->htotal,pixelHz);
            s.cursorActive=false;
            *fits[i]=clockFits(s,nativeHz);
        }
    }
    return r;
}
// G19 inherited-clock ClockFits (adopt-preserve; donor
// clockFits() above is unchanged). Firmware
// already scans this panel at the inherited CDCLK, and the donor
// pixelHz<=CDCLK rule is a voltage-margin rule on this platform
// class (2 pixels per pipe clock), not a functional floor. When
// the CDCLK readback still equals the firmware snapshot and no
// pipe underrun has been counted since boot, ClockFits passes as
// "inherited" with the donor-formula result recorded separately
// (donorFits) so the receipt never claims the formula was
// validated. Any clock change or underrun revokes inheritance.
struct InheritedClock {
    bool donorFits {},inherited {},pass {};
};
inline InheritedClock inheritedClockFits(bool donorFits,bool fitsValid,
        uint64_t currentNativeHz,uint64_t firmwareNativeHz,
        uint64_t underruns) {
    InheritedClock r;
    r.donorFits=donorFits;
    r.inherited=fitsValid && currentNativeHz && firmwareNativeHz &&
        currentNativeHz==firmwareNativeHz && !underruns;
    r.pass=donorFits || r.inherited;
    return r;
}
// 61a: inherited criterion transplanted into the true latch
// and backing-switch paths. Only the bandwidth comparison
// (pixelHz<=nativeHz/2) may pass by inheritance; every
// structural clockFits condition (Complete plans, linetime
// identity, cursor completeness) still applies, so a wrong
// plan can never ride the inherited clock. donorFits keeps
// the verbatim donor result for receipts: a pass by
// inheritance never claims the donor formula was validated.
inline InheritedClock evaluateClockFits(const Snapshot &s,
        uint64_t nativeHz) {
    InheritedClock r;
    r.donorFits=clockFits(s,nativeHz);
    const bool structural=s.primary &&
        s.primary->status==Status::Complete && nativeHz &&
        s.primary->pixelHz && s.pipePixelHz && s.pipeLineTime &&
        s.pipeLineTime==pipeLineTime(s.primary->htotal,
            s.pipePixelHz) &&
        (!s.cursorActive || (s.cursor &&
            s.cursor->status==Status::Complete &&
            s.cursor->pixelHz));
    r.inherited=structural && s.firmwareNativeHz &&
        nativeHz==s.firmwareNativeHz && !s.underruns;
    r.pass=r.donorFits || r.inherited;
    return r;
}
// G17 read-only hardware WM comparison. Observed order mirrors
// program(): normal0..5, transition, SAGV, SAGV transition, then
// PIPE_WM_LINETIME. Pure CPU comparison of values the caller read;
// it writes nothing and a full match is evidence about the
// inherited firmware state only, never a program/latch certificate
// (those still require the real program + latch retirement proof).
constexpr unsigned HardwareWMEntries=10;
inline uint32_t hardwareWMRegister(unsigned index,unsigned pipeIndex=0) {
    const uint32_t bank=0x1000*pipeIndex;
    if(index<6)return 0x70240+bank+4*index;
    if(index==6)return 0x70268+bank;
    if(index==7)return 0x70258+bank;
    if(index==8)return 0x7025C+bank;
    return 0x45270+4*pipeIndex;
}
inline uint32_t expectedHardwareWM(const Plan &p,unsigned index,
                                   uint32_t linetime) {
    if(index<6)return p.normal[index].encoded();
    if(index==6)return p.transition.encoded();
    if(index==7)return p.sagv.encoded();
    if(index==8)return p.sagvTransition.encoded();
    return linetime;
}
struct HardwareMatch {
    uint32_t matchMask {},mismatchMask {};
    uint32_t firstIndex {UINT32_MAX},firstRegister {};
    uint32_t firstExpected {},firstObserved {};
    bool complete {};
};
inline HardwareMatch compareHardwareWM(const Plan &p,
        const uint32_t observed[HardwareWMEntries],uint32_t linetime,
        unsigned pipeIndex=0) {
    HardwareMatch r;
    if(pipeIndex>=3)return r;
    for(unsigned i=0;i<HardwareWMEntries;++i) {
        const auto expected=expectedHardwareWM(p,i,linetime);
        if(observed[i]==expected) {
            r.matchMask|=1U<<i;
        } else {
            r.mismatchMask|=1U<<i;
            if(r.firstIndex==UINT32_MAX) {
                r.firstIndex=i;
                r.firstRegister=hardwareWMRegister(i,pipeIndex);
                r.firstExpected=expected;
                r.firstObserved=observed[i];
            }
        }
    }
    r.complete=p.status==Status::Complete && !r.mismatchMask;
    return r;
}
// Enabled-only hardware match (Kimi G17 review): firmware
// programs only the levels it needs (here normal0 + SAGV) and
// leaves the rest at reset defaults, while the donor plan
// enables every level. Full equality therefore measures policy
// distance, not plan correctness. Compare only levels whose
// hardware enable bit is set, plus linetime; normal0 blocks may
// differ by one (formula-variant rounding, lines must match).
// Pure CPU comparison of already-read values.
struct EnabledMatch {
    uint32_t enabledMask {},matchMask {},mismatchMask {};
    bool complete {};
};
inline EnabledMatch compareEnabledHardwareWM(const Plan &p,
        const uint32_t observed[HardwareWMEntries],uint32_t linetime) {
    EnabledMatch r;
    for(unsigned i=0;i<HardwareWMEntries;++i) {
        const bool enabled=i==9 || (observed[i]&Enabled);
        if(!enabled)continue;
        r.enabledMask|=1U<<i;
        const auto expected=expectedHardwareWM(p,i,linetime);
        bool match=observed[i]==expected;
        if(!match && i==0 && (expected&Enabled) &&
           ((observed[i]>>14)&0x1FFF)==((expected>>14)&0x1FFF)) {
            const uint32_t obsBlocks=observed[i]&0xFFF;
            const uint32_t expBlocks=expected&0xFFF;
            match=obsBlocks+1==expBlocks || expBlocks+1==obsBlocks;
        }
        if(match)r.matchMask|=1U<<i;
        else r.mismatchMask|=1U<<i;
    }
    r.complete=p.status==Status::Complete && !r.mismatchMask &&
        r.enabledMask;
    return r;
}
enum class LatchCheck : uint32_t {None,Controls,OtherPlane,DSB,Clock,Registers,Live,Frame,AwaitingScanout,AwaitingFlip};
struct Latch {
    Status status {Status::Unavailable};
    uint32_t frameBefore {},frameAfter {},waitUs {},budgetUs {},lastReg {},expected {},observed {};
    // Reuse the values already read by the proof. No diagnostic MMIO reads,
    // retries, or relaxed acceptance; preserve the first failed check in IORegistry.
    LatchCheck check {LatchCheck::None};
    uint32_t pipeControl {},planeControl {},cursorControl {},checkRegister {},checkValue {};
    uint64_t clockHz {};
    // 61a clock criterion receipt: donor formula result,
    // inheritance applied, overall pass (see
    // evaluateClockFits). Filled before any early return
    // that the criterion gates.
    bool clockDonorFits {},clockInherited {},clockFitsPass {};
};
template<class IO> bool compare(IO &io,Latch &r,uint32_t reg,uint32_t expected) {
    if(!io.readable(reg)) {r.status=Status::Unavailable;return false;}
    r.lastReg=reg;r.expected=expected;r.observed=io.read(reg);
    if(r.observed!=expected) {r.status=Status::Readback;return false;}
    return true;
}
template<class IO> bool verifyWM(IO &io,Latch &r,const Plan &p,bool cursor,bool wm0Only,unsigned pipeIndex=0) {
    if(pipeIndex>=3) {r.status=Status::Input;return false;}
    const uint32_t base=(cursor ? 0x70140 : 0x70240)+0x1000*pipeIndex;
    for(unsigned i=0;i<6;++i)
        if(!compare(io,r,base+4*i,wm0Only && i ? 0 : p.normal[i].encoded()))return false;
    return compare(io,r,base+0x28,wm0Only ? 0 : p.transition.encoded()) &&
        compare(io,r,base+0x18,p.sagv.encoded()) && compare(io,r,base+0x1C,p.sagvTransition.encoded());
}
// Called after the native direct-writer trigger queue has actually flushed.
// Linux intel_vblank.c identifies the ctg+ frame counter increment with the
// VBlank register latch. A new frame AFTER the posting reads, stable WM/DDB,
// and matching live surfaces qualify retirement; a shadow read alone cannot.
// Owner lock and pipe/engine leases remain held. IRQ needs neither this mutex
// nor the workloop, so hardware can advance while delayUs sleeps.
template<class IO> Latch latch(IO &io,const Snapshot &s) {
    Latch r;
    if(s.pipeIndex>=3 || !s.transcoders.valid()) {r.status=Status::Input;return r;}
    const uint32_t bank=s.pipeIndex*0x1000;
    const auto timing=s.transcoders.timing(s.pipeIndex);
    const auto clock=evaluateClockFits(s,s.nativeClockHz);
    r.clockDonorFits=clock.donorFits;
    r.clockInherited=clock.inherited;
    r.clockFitsPass=clock.pass;
    if(!s.primary || s.primary->status!=Status::Complete || !s.primary->normal[0].enable ||
       !s.primary->sagv.enable || !clock.pass || !s.pipeLineTime || s.pipeLineTime>511 ||
       (s.cursorActive && (!s.cursor || s.cursor->status!=Status::Complete || !s.cursor->sagv.enable)))return r;
    const uint32_t required[] {0x45404,0x70008+bank,0x70180+bank,0x70080+bank,0x70190+bank,timing,timing+0xC,0x70040+bank};
    for(auto reg:required)
        if(!io.readable(reg))return r;
    const auto wells=io.read(0x45404);
    if(!Display13FBIRQ::powered(wells,s.pipeIndex)) {r.status=Status::Power;return r;}
    const auto ht=io.read(timing),vt=io.read(timing+0xC);
    const auto htotal=((ht>>16)&0x3FFF)+1,vtotal=((vt>>16)&0x3FFF)+1;
    const auto registerTotal=s.registerHtotal ? s.registerHtotal : s.primary->htotal;
    if(ht==UINT32_MAX || vt==UINT32_MAX || htotal!=registerTotal ||
       (s.registerHtotal && ((s.primary->width&1) || (ht&0x3FFF)+1!=s.primary->width/2)) ||
       !s.primary->height || s.primary->height>8192 || vtotal<s.primary->height || !s.primary->pixelHz) {r.status=Status::Input;return r;}
    // Frame period from the plan (canonical logical-pipe) htotal: with
    // the per-link register total the budget would be ~19ms against a
    // ~17ms command-mode frame, inviting CommitTimeout false faults.
    // 4060 with the register vtotal (1666) overestimates the period
    // slightly, which only widens the budget (safe direction).
    const auto period=ceilDiv(uint64_t(s.primary->htotal)*vtotal*1000000,s.pipePixelHz);
    if(period<1000 || period>100000) {r.status=Status::Input;return r;}
    r.budgetUs=static_cast<uint32_t>(3*period+1000);
    r.frameBefore=io.read(0x70040+bank);
    if(r.frameBefore==UINT32_MAX) {r.status=Status::Readback;return r;}
    const auto start=io.nowUs();
    for(;;) {
        const auto power=io.read(0x45404);
        if(!Display13FBIRQ::powered(power,s.pipeIndex)) {r.status=Status::Power;return r;}
        const auto pipe=Display13Transcoder::control(io,s.pipeIndex,s.transcoders),plane=io.read(0x70180+bank),cursor=io.read(0x70080+bank);
        r.check=LatchCheck::Controls;r.pipeControl=pipe;r.planeControl=plane;r.cursorControl=cursor;
        // Native enablePlane/scaler can flush WM before enabling scanout.
        // Reconnect may retain a nonzero SURF from the previous path, so a
        // surface address alone cannot distinguish this from initial setup.
        // A disabled primary has no live latch to prove, even if the cursor
        // is already active. Keep WM/DDB pending and the shared clock
        // unqualified until a later enabled plane passes the full proof.
        const bool preparing=plane!=UINT32_MAX && !(plane&Enabled);
        if(pipe==UINT32_MAX || plane==UINT32_MAX || cursor==UINT32_MAX || (pipe&0xC0000000)!=0xC0000000 ||
           (!preparing && (!(plane&Enabled) || !supportedRGBControl(plane) || (((plane>>10)&7)==4)!=s.primary->yTiled)) ||
           bool(cursor&0x27)!=s.cursorActive || (s.cursorActive && !cursorMatches(cursor,s.cursor->width))) {r.status=Status::Conflict;return r;}
        // No autonomous DSB writer is admitted by this direct-MMIO proof.
        for(unsigned p=1;p<5;++p) {
            const auto reg=0x70180+bank+0x100*p;
            if(!io.readable(reg))return r;
            const auto ctrl=io.read(reg);
            r.check=LatchCheck::OtherPlane;r.checkRegister=reg;r.checkValue=ctrl;
            if(ctrl==UINT32_MAX || (ctrl&Enabled)) {r.status=Status::Conflict;return r;}
        }
        for(unsigned d=0;d<3;++d) {
            const auto reg=Display13FBIRQ::DSBControl(s.pipeIndex,d);
            if(!io.readable(reg))return r;
            const auto ctrl=io.read(reg);
            r.check=LatchCheck::DSB;r.checkRegister=reg;r.checkValue=ctrl;
            if(ctrl==UINT32_MAX || (ctrl&(Enabled|1))) {r.status=Status::Conflict;return r;}
        }
        r.check=LatchCheck::Clock;r.clockHz=io.nativeClockHz();
        if(r.clockHz!=s.nativeClockHz) {r.status=Status::Conflict;return r;}
        if(preparing) {r.check=LatchCheck::AwaitingScanout;return r;}
        r.check=LatchCheck::Registers;
        if(!compare(io,r,timing,ht) || !compare(io,r,timing+0xC,vt) || !compare(io,r,0x45270+4*s.pipeIndex,s.pipeLineTime) ||
           !compare(io,r,0x70190+bank,((s.primary->height-1)<<16)|(s.primary->width-1)) ||
           !compare(io,r,0x7027C+bank,s.primaryDDB) || !compare(io,r,0x7017C+bank,s.cursorDDB) ||
           !compare(io,r,0x45004,s.ipc) || !compare(io,r,0x7019C+bank,s.primarySurface) ||
           !verifyWM(io,r,*s.primary,false,s.wm0Only,s.pipeIndex))return r;
        if(s.cursorActive && (!compare(io,r,0x70084+bank,s.cursorSurface) || !verifyWM(io,r,*s.cursor,true,s.wm0Only,s.pipeIndex)))return r;
        r.frameAfter=io.read(0x70040+bank);
        r.waitUs=static_cast<uint32_t>(io.nowUs()-start);
        if(r.frameAfter==UINT32_MAX) {r.status=Status::Readback;return r;}
        if(r.frameAfter!=r.frameBefore) {
            r.check=LatchCheck::Frame;
            if(uint32_t(r.frameAfter-r.frameBefore)>=0x80000000U) {r.status=Status::Conflict;return r;}
            // The frame counter can advance at VBlank before the live-surface
            // readback catches up (observed for a native direct cursor swap).
            // Keep every programmed/control/clock check on each poll; qualify
            // retirement only after both actual live surfaces match. A stable
            // mismatch at the existing deadline leaves retirement pending.
            // A later native flush may prove it; do not fault the owner or
            // infer success from the programmed surface. WM/DDB resources
            // and clock qualification remain held until a complete proof.
            r.check=LatchCheck::Live;
            const bool live=compare(io,r,0x701AC+bank,s.primarySurface) &&
                (!s.cursorActive || compare(io,r,0x700AC+bank,s.cursorSurface));
            if(live) {r.status=Status::Complete;return r;}
            if(r.waitUs>=r.budgetUs) {
                if(r.status==Status::Readback && r.observed!=UINT32_MAX) {
                    r.status=Status::Unavailable;r.check=LatchCheck::AwaitingFlip;
                }
                return r;
            }
        }
        if(r.waitUs>=r.budgetUs) {r.status=Status::CommitTimeout;return r;}
        io.delayUs(1000);
    }
}
// G20/stage60 first true write (pre-veto, L2 veto unchanged, no
// Accepted crossing): identity writeback rounds against the
// firmware-programmed WM state. Round 1 rewrites the enabled
// levels (WM0 0x70240, SAGV 0x70258) with their read-back
// originals; round 2 writes a distinguishable marker into the
// disabled level 0x70254 (enable bit stays 0) so the
// write/trigger/latch/readback chain is observable, which an
// identity write alone cannot prove; round 3 restores the
// original disabled value. Each round queues exactly one
// {0x7019C,surface,0x13} trigger packet and arms once; the arm
// window intercepts every other donor WriteRegister32 on the
// arming thread. Pure decision logic only: the adapter owns
// locks, MMIO and the donor calls. Plane register names follow
// the i915 skl+ universal layout (unchanged on ICL+):
// STRIDE 0x70188, POS 0x7018C, SIZE 0x70190, KEYVAL 0x70194,
// KEYMSK 0x70198, SURF 0x7019C, KEYMAX 0x701A0, OFFSET
// 0x701A4, SURFLIVE 0x701AC, AUX_DIST 0x701C0, AUX_OFFSET
// 0x701C4, CUS_CTL 0x701C8, COLOR_CTL 0x701CC. The snapshot
// still samples the whole 0x70180..0x701AC segment plus
// 0x701C0/0x701C4/0x701C8/0x701CC so no verdict depends on a
// name.
namespace Writeback {
constexpr unsigned SnapshotCount=54;
constexpr uint32_t SnapshotRegisters[SnapshotCount]={
    0x70180,0x70184,0x70188,0x7018C,0x70190,0x70194,0x70198,
    0x7019C,0x701A0,0x701A4,0x701A8,0x701AC,0x701C0,0x701C4,
    0x701C8,0x701CC, // primary plane segment + aux/color
    0x70080,0x70084,0x70088,0x700AC, // cursor group
    0x70240,0x70244,0x70248,0x7024C,0x70250,0x70254,0x70258,
    0x7025C,0x70268,0x7027C, // primary WM + DDB
    0x70140,0x70144,0x70148,0x7014C,0x70150,0x70154,0x70158,
    0x7015C,0x70168,0x7017C, // cursor WM + DDB
    0x45008,0x44FE8,0x44300,0x44304, // DBUF slices
    0x4438C,0x45404,0x45004,0x45270, // MBUS, wells, IPC, linetime
    0x70008,0x70028, // pipe conf, arbitration
    0x70B08,0x70C08,0x70D08, // DSB0..2 control
    0x44408 // PipeIIR raw (underrun bits judged separately)
};
constexpr unsigned snapshotIndex(uint32_t reg) {
    for(unsigned i=0;i<SnapshotCount;++i)
        if(SnapshotRegisters[i]==reg)return i;
    return SnapshotCount;
}
constexpr unsigned WM0Index=snapshotIndex(0x70240);
constexpr unsigned MarkerIndex=snapshotIndex(0x70254);
constexpr unsigned SAGVIndex=snapshotIndex(0x70258);
constexpr unsigned SurfaceIndex=snapshotIndex(0x7019C);
constexpr unsigned IPCIndex=snapshotIndex(0x45004);
constexpr unsigned IIRIndex=snapshotIndex(0x44408);
static_assert(WM0Index<SnapshotCount && MarkerIndex<SnapshotCount &&
    SAGVIndex<SnapshotCount && SurfaceIndex<SnapshotCount &&
    IPCIndex<SnapshotCount && IIRIndex<SnapshotCount,
    "G20 snapshot register missing");
// DSB control and PipeIIR are exempt from full-word equality:
// DSB is judged on its enable/trigger idle bits, PipeIIR on
// its underrun bits (vblank/DSB status bits legitimately move
// between snapshots). Their raw values stay in the receipt.
constexpr uint64_t diffExemptMask() {
    return (1ULL<<snapshotIndex(0x70B08)) |
        (1ULL<<snapshotIndex(0x70C08)) |
        (1ULL<<snapshotIndex(0x70D08)) | (1ULL<<IIRIndex);
}
struct Snapshot {
    uint32_t v[SnapshotCount] {};
    uint32_t frame {};
};
inline uint64_t diffMask(const Snapshot &a,const Snapshot &b,
                         uint64_t exempt=diffExemptMask()) {
    uint64_t mask=0;
    for(unsigned i=0;i<SnapshotCount;++i)
        if(a.v[i]!=b.v[i])mask|=1ULL<<i;
    return mask&~exempt;
}
inline bool dsbIdle(const Snapshot &s) {
    const unsigned idx[3]={snapshotIndex(0x70B08),
        snapshotIndex(0x70C08),snapshotIndex(0x70D08)};
    for(unsigned i:idx)
        if(s.v[i]==UINT32_MAX || (s.v[i]&((1U<<31)|1U)))return false;
    return true;
}
constexpr uint32_t UnderrunMask=0x80600000U; // PipeIIR bits 21/22/31
inline uint32_t underrunBits(const Snapshot &s) {
    return s.v[IIRIndex]&UnderrunMask;
}
// Marker for the disabled level: enable bit forced 0, lines
// field preserved, blocks field replaced by a feature value
// that cannot equal the original (reset default 0x4007 ->
// 0x45A5). Writing a disabled level is the i915 pattern for
// unused WM levels; the level stays disabled throughout.
inline uint32_t markerValue(uint32_t original) {
    const uint32_t base=original&~Enabled&~0xFFFU;
    const uint32_t marker=base|0x5A5U;
    return marker!=original ? marker : (base|0xA5AU);
}
// Write ledger segments: donor WriteRegister32 traffic landing
// in the display register ranges. The baseline is recorded,
// never required to be zero (adopt/IRQ-enable may already have
// written); only the arm-window delta is judged. The
// FastWriteRegister32 path is NOT covered (see adapter): the
// snapshot diff is the fallback evidence for it.
inline int ledgerSegment(uint32_t reg) {
    if(reg>=0x40000 && reg<0x50000)return 0;
    if(reg>=0x70000 && reg<0x80000)return 1;
    return -1;
}
enum class WindowAction : uint32_t {Pass,Allow,Block,BlockPcode};
// Stage60d (Zhipu review of stage60c blocked=18): inside arm,
// donor issues PCODE mailbox-shaped writes
// {0x138128,data}/{0x13812c,0}/{0x138124,0x80000008} in
// groups. Command 8 is NOT proven to be a query (it may be a
// display-frequency-change notification), so these writes
// stay intercepted and dropped exactly as in stage60c --
// nothing extra reaches hardware. Only the accounting
// changes: a write whose shape matches exactly is classified
// BlockPcode, counted separately and excluded from the
// Window fail criterion; any deviation (wrong register,
// data1!=0, mailbox!=0x80000008, out-of-order group) is a
// plain Block and still fails the round. This classification
// exists only for the G20 verification rounds; after
// Accepted, arm runs normally and the command's meaning must
// be established before deciding how to treat it there.
constexpr uint32_t PcodeDataReg=0x138128;
constexpr uint32_t PcodeData1Reg=0x13812C;
constexpr uint32_t PcodeMailboxReg=0x138124;
constexpr uint32_t PcodeMailboxValue=0x80000008U;
inline bool pcodeShape(uint32_t reg,uint32_t value) {
    return reg==PcodeDataReg ||
        (reg==PcodeData1Reg && !value) ||
        (reg==PcodeMailboxReg && value==PcodeMailboxValue);
}
// Group order state machine: stage 0 expects DATA, 1 expects
// DATA1, 2 expects MAILBOX, then back to 0. Returns the next
// stage, or -1 when reg breaks the group shape.
inline int pcodeNextStage(uint32_t stage,uint32_t reg) {
    if(stage==0 && reg==PcodeDataReg)return 1;
    if(stage==1 && reg==PcodeData1Reg)return 2;
    if(stage==2 && reg==PcodeMailboxReg)return 0;
    return -1;
}
// Inside the arm window, on the arming thread only, the single
// allowed write is the queued surface trigger itself, once.
// Everything else is dropped before it reaches hardware and
// recorded; other threads pass through untouched (their writes
// still land in the ledger and the snapshot diff).
// Stage60c (Zhipu hardening 3): interception is judged by
// register/value on every thread, not only the arming thread:
// if armUpdate delegates the flush write to another donor
// thread, that thread's unexpected writes must still be
// dropped. Only permit consumption stays thread-bound.
inline WindowAction windowAction(bool active,
        uint32_t reg,uint32_t value,uint32_t allowedReg,
        uint32_t allowedValue,bool allowedSeen) {
    if(!active)return WindowAction::Pass;
    if(reg==allowedReg && value==allowedValue && !allowedSeen)
        return WindowAction::Allow;
    if(pcodeShape(reg,value))return WindowAction::BlockPcode;
    return WindowAction::Block;
}
// 61b/G21: the program/restore windows generalize the single
// allowed write to an exact allowed-write list (IPC + WM 9 +
// trigger, or WM 9 + IPC + trigger; 62/G22 adds the two DDB
// writes for 13 entries, hence the cap of 14). Each entry
// is claimed at most once by exact {reg,value} match; a second
// identical write needs its own list entry. The G20 single
// trigger is the count==1 special case, behavior unchanged.
// PCODE-shaped writes stay intercepted/classified as in 60d.
constexpr unsigned WindowListMax=14;
struct AllowedWrite {uint32_t reg {},value {};};
// Index of the first unclaimed exact match, or -1. claimedMask
// bit i marks entry i already claimed (adapter claims by CAS
// per entry; this pure form is the testable contract).
inline int windowClaimIndex(const AllowedWrite *list,
        unsigned count,uint32_t claimedMask,
        uint32_t reg,uint32_t value) {
    if(!list || count>WindowListMax)return -1;
    for(unsigned i=0;i<count;++i)
        if(!(claimedMask&(1U<<i)) && list[i].reg==reg &&
           list[i].value==value)return static_cast<int>(i);
    return -1;
}
inline WindowAction windowActionList(bool active,
        uint32_t reg,uint32_t value,const AllowedWrite *list,
        unsigned count,uint32_t claimedMask) {
    if(!active)return WindowAction::Pass;
    if(windowClaimIndex(list,count,claimedMask,reg,value)>=0)
        return WindowAction::Allow;
    if(pcodeShape(reg,value))return WindowAction::BlockPcode;
    return WindowAction::Block;
}
// 61b secondary snapshot: the dormant chains the restore diff
// must also prove untouched (Kimi full-set criterion). Pipe0
// planes 2..5 (ctl, DDB, WM 9 in program order) plus pipes
// B/C primary/cursor/WM/linetime/plane ctls. Frame counters
// are excluded (they legitimately advance); unpowered B/C
// banks are recorded as 0 by the caller and never read.
constexpr unsigned SecondaryCount=84;
inline uint32_t secondaryRegister(unsigned index) {
    const uint32_t wmOffs[9]={0,4,8,0xC,0x10,0x14,0x28,0x18,0x1C};
    if(index<44) { // pipe0 planes 2..5, 11 each
        const uint32_t ctl=0x70180+0x100*(1+index/11);
        const unsigned slot=index%11;
        if(slot==0)return ctl;
        if(slot==1)return ctl+0xFC;
        return ctl+0xC0+wmOffs[slot-2];
    }
    const unsigned rest=index-44; // pipes B/C, 20 each
    const unsigned pipe=1+rest/20,slot=rest%20;
    const uint32_t bank=0x1000*pipe;
    if(slot==0)return 0x70008+bank;
    if(slot==1)return 0x70180+bank;
    if(slot==2)return 0x70080+bank;
    if(slot==3)return 0x7027C+bank;
    if(slot==4)return 0x7017C+bank;
    if(slot<14)return hardwareWMRegister(slot-5,pipe);
    if(slot==14)return 0x45270+4*pipe;
    return 0x70180+bank+0x100*(slot-14);
}
struct SecondarySnapshot {
    uint32_t v[SecondaryCount] {};
};
// Two-word diff mask (84 entries); no exemptions: every
// secondary register must return to its T0 value.
inline void secondaryDiffMask(const SecondarySnapshot &a,
        const SecondarySnapshot &b,uint64_t mask[2]) {
    mask[0]=mask[1]=0;
    for(unsigned i=0;i<SecondaryCount;++i)
        if(a.v[i]!=b.v[i])mask[i/64]|=1ULL<<(i%64);
}
// 61b restore-arm permit tolerance: the restore arm must run
// even when this experiment's own latch failure latched
// watermarkFaulted (otherwise the trigger queue is stranded
// exactly when restore is most needed). Every other fault
// still refuses. Pure form of the wrap's sound subset.
inline bool armPermitFaultSound(bool memoryFaulted,
        bool clockFaulted,bool bridgeFaulted,bool dbufFaulted,
        bool watermarkFaulted,bool tolerateWatermark) {
    return !memoryFaulted && !clockFaulted && !bridgeFaulted &&
        !dbufFaulted &&
        (!watermarkFaulted || tolerateWatermark);
}
// 62/G22 DBUF permit target identity: the program phase may
// consume exactly two DBUFWrite permits, one for the primary
// relayout [40,2048) with wait=false and one for the cursor
// reservation on the same plane (plane identity is checked by
// the adapter against the issued permit). Any other start/end/
// wait, or a second primary, is not this experiment and stays
// behind the L2 cap.
inline bool dbufPermitPrimaryTarget(uint32_t start,uint32_t end,
        bool wait) {
    return start==40 && end==2047 && !wait;
}
constexpr uint32_t G22PrimaryDDBRaw=(2047U<<16)|40U;
constexpr uint32_t G22CursorDDBRaw=39U<<16;
constexpr uint32_t G22InheritedPrimaryDDBRaw=2047U<<16;
// 62/G22 restore write order: clear the cursor DDB first, then
// restore the primary DDB, then WM 9, IPC and the trigger, all
// in one burst with no arm/frame wait in between, so no
// intermediate overlapping layout is ever latched. (The owner
// path cannot restore: preparePrimary's overlap check rejects
// [0,2048) while the cursor holds [0,40).) Encoded as register
// ids in write order; WM entries are the 9 program registers.
constexpr unsigned G22RestoreWriteCount=13;
inline uint32_t g22RestoreRegister(unsigned index) {
    const uint32_t wm[9]={0x70240,0x70244,0x70248,0x7024C,
        0x70250,0x70254,0x70268,0x70258,0x7025C};
    if(index==0)return 0x7017C;
    if(index==1)return 0x7027C;
    if(index>=2 && index<11)return wm[index-2];
    if(index==11)return 0x45004;
    if(index==12)return 0x7019C;
    return 0;
}
// T0 hard conditions, evaluated before any write. Every bit is
// required; a missing bit stops the experiment with zero
// writes and the veto proceeds unchanged.
enum T0Check : uint32_t {
    T0Identity=1U<<0,T0Powered=1U<<1,T0Engine=1U<<2,
    T0Hooks=1U<<3,T0Map=1U<<4,T0Writer=1U<<5,T0QueueEmpty=1U<<6,
    T0DBUFIdle=1U<<7,T0DSBIdle=1U<<8,T0NoFaults=1U<<9,
    T0NoPending=1U<<10,T0Surface=1U<<11,T0EnabledLevels=1U<<12,
    T0MarkerDisabled=1U<<13,T0ArmFunctions=1U<<14,
    T0PlaneEnabled=1U<<15
};
constexpr uint32_t T0RequiredMask=(1U<<16)-1;
// Transient T0 bits: donor may be mid-operation; the caller
// may re-evaluate a bounded number of times in the same boot.
// Every other missing bit is structural and stops at once.
constexpr uint32_t T0TransientMask=
    T0QueueEmpty|T0DBUFIdle|T0DSBIdle|T0NoPending;
inline bool t0OnlyTransientMissing(uint32_t mask) {
    const uint32_t missing=T0RequiredMask&~mask;
    return missing && !(missing&~T0TransientMask);
}
struct T0Inputs {
    bool identity {},powered {},engine {},hooks {},mapValid {};
    bool writerBound {},armFunctions {};
    uint32_t queueCount {};
    bool dbufUpdating {},dbufFaulted {};
    uint32_t dbufPendingRaw {};
    bool dsbIdle {},faults {},wmPending {},wmBusy {},fbByte {};
    bool surfaceValid {},wm0Enabled {},sagvEnabled {};
    bool planeEnabled {};
    bool markerDisabled {};
};
inline uint32_t t0Mask(const T0Inputs &in) {
    uint32_t mask=0;
    if(in.identity)mask|=T0Identity;
    if(in.powered)mask|=T0Powered;
    if(in.engine)mask|=T0Engine;
    if(in.hooks)mask|=T0Hooks;
    if(in.mapValid)mask|=T0Map;
    if(in.writerBound)mask|=T0Writer;
    if(!in.queueCount && !in.fbByte)mask|=T0QueueEmpty;
    if(!in.dbufUpdating && !in.dbufFaulted && !in.dbufPendingRaw)
        mask|=T0DBUFIdle;
    if(in.dsbIdle)mask|=T0DSBIdle;
    if(!in.faults)mask|=T0NoFaults;
    if(!in.wmPending && !in.wmBusy)mask|=T0NoPending;
    if(in.surfaceValid)mask|=T0Surface;
    if(in.wm0Enabled && in.sagvEnabled)mask|=T0EnabledLevels;
    if(in.markerDisabled)mask|=T0MarkerDisabled;
    if(in.armFunctions)mask|=T0ArmFunctions;
    if(in.planeEnabled)mask|=T0PlaneEnabled;
    return mask;
}
enum RoundFail : uint32_t {
    RoundQueue=1U<<0,RoundFrame=1U<<1,RoundWindow=1U<<2,
    RoundLedger=1U<<3,RoundDiff=1U<<4,RoundPending=1U<<5,
    RoundFault=1U<<6,RoundUnderrun=1U<<7,RoundDSB=1U<<8,
    RoundReadback=1U<<9,RoundTimeout=1U<<10,RoundPermit=1U<<11
};
struct RoundInputs {
    bool queued {},queueDrained {},timeout {};
    uint32_t frameAdvance {};
    uint32_t windowAllowed {},windowBlocked {};
    // PCODE-shaped intercepted writes (stage60d): recorded
    // for cross-round comparison, never a fail by themselves.
    uint32_t windowPcodeBlocked {};
    // A PCODE group left open at window close (stage!=0) is
    // truncated: its remaining writes would land outside the
    // window, so it still fails Window.
    bool windowPcodeTruncated {};
    uint64_t ledgerDelta {};
    uint64_t diff {};
    bool pendingClear {},faultsClear {},underrunClear {};
    bool dsbIdle {},readbackOk {};
    uint32_t permitConsumed {};
};
// One round passes only when every criterion holds: trigger
// queued and drained back to 0, frame advanced >=2 after the
// drain, arm window saw exactly the allowed write and blocked
// nothing outside the PCODE-shaped group (stage60d: those are
// still dropped, just accounted separately), ledger window
// delta ==1, snapshot identical to T0
// (marker round exempts the marker register via the caller's
// diff mask), no pending/fault/underrun, DSB idle, and the
// written WM values read back as expected.
inline uint32_t roundFailMask(const RoundInputs &in) {
    uint32_t fail=0;
    if(!in.queued || !in.queueDrained)fail|=RoundQueue;
    if(in.frameAdvance<2)fail|=RoundFrame;
    if(in.windowAllowed!=1 || in.windowBlocked ||
       in.windowPcodeTruncated)fail|=RoundWindow;
    if(in.ledgerDelta!=1)fail|=RoundLedger;
    if(in.diff)fail|=RoundDiff;
    if(!in.pendingClear)fail|=RoundPending;
    if(!in.faultsClear)fail|=RoundFault;
    if(!in.underrunClear)fail|=RoundUnderrun;
    if(!in.dsbIdle)fail|=RoundDSB;
    if(!in.readbackOk)fail|=RoundReadback;
    if(in.timeout)fail|=RoundTimeout;
    if(in.permitConsumed!=1)fail|=RoundPermit;
    return fail;
}
inline uint32_t frameAdvance(uint32_t before,uint32_t after) {
    const uint32_t delta=after-before;
    return delta<0x80000000U ? delta : 0;
}
enum class Next : uint32_t {Continue,Stop,Restore,Done};
// Rounds run strictly in order; a failure stops the sequence
// with no retry, except that a written marker always gets
// exactly one restore attempt (round 2) even when the marker
// round itself failed. A disabled-level marker left behind is
// inert, but restoring it keeps the firmware state pristine.
inline Next nextAfter(unsigned round,bool pass,bool markerWritten) {
    if(round>=2)return pass ? Next::Done : Next::Stop;
    if(pass)return Next::Continue;
    if(round==1 && markerWritten)return Next::Restore;
    return Next::Stop;
}
// Bounded wait for queue drain + frame advance (total budget
// across both phases, polled by the adapter).
constexpr uint32_t WaitBudgetUs=100000;
}
}
#endif
