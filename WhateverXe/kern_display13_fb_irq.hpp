// Display 13 DE interrupt banks and the exact native TGL event encoding.
// Caller serializes with the controller's IRQ simple lock (also in hard IRQ).
#ifndef KERN_DISPLAY13_FB_IRQ_HPP
#define KERN_DISPLAY13_FB_IRQ_HPP
#include <stdint.h>
#include "kern_display13_power_bridge.hpp"
#include "kern_display13_transcoder.hpp"
namespace Display13FBIRQ {
// The IRQ simple lock protects this list. Each node lives on its real native
// handler's stack until end(). A later master restore cannot grant DE access
// to a handler which entered during quiescence. No allocation or fabricated
// handler/queue retirement is involved; nested same-thread entries use the
// most recent scope and restore their outer scope when they return.
struct HandlerScope {
    HandlerScope *next {};
    uintptr_t thread {};
    bool display {};
};
struct HandlerScopes {
    HandlerScope *head {};
    uint32_t total {},display {};
    bool begin(HandlerScope &s,uintptr_t thread,bool allowed) {
        if(!thread || s.thread || s.next || total==UINT32_MAX)return false;
        s.next=head;s.thread=thread;s.display=allowed;head=&s;++total;
        if(allowed)++display;
        return true;
    }
    bool permits(uintptr_t thread) const {
        for(auto p=head;p;p=p->next)if(p->thread==thread)return p->display;
        return false;
    }
    bool end(HandlerScope &s) {
        auto link=&head;while(*link && *link!=&s)link=&(*link)->next;
        if(!*link || !total || (s.display && !display))return false;
        *link=s.next;--total;if(s.display)--display;s={};return true;
    }
};
constexpr uint32_t Driver=0x45404, Master=0x44200, GfxMaster=0x190010;
constexpr uint32_t Enable=1U<<31, PipeOwned=0x8060E00D, PCHOwned=3U<<16;
// G12: underrun (bits 21/22/31) + DSB pipe bits (13..15) are the
// sticky-error sources; bit0 vblank and bit3 flip stay live.
constexpr uint32_t StormBits=0x8060E000, StormThreshold=64;
// G13 counted flip/vblank/DSB-completion rate and masked those
// sources above 1000 events in one second. G14 removes that mask:
// masking a completion source turns a storm into a permanent loss
// of completion notification and destroys the vblank heartbeat
// evidence. The count remains; crossing the threshold only sets
// rateStormObserved in the receipt. No IMR/IER/DSB enable bit for a
// completion source is ever cleared by rate, and collect never acks
// a masked completion bit (see collect).
constexpr uint32_t RateBits=0x9, RateThreshold=1000;
constexpr uint64_t RateWindowUs=1000000;
constexpr uint32_t PCHTypeC=0x3F000000, PCHCombo=7U<<16;
constexpr uint32_t TCControl=0xC4034;
constexpr uint32_t DDIControl=0xC4030, DDIStatus=0x33, DDIEnable=0x88;
constexpr uint32_t PipeIIR(unsigned pipe) {return 0x44408+16*pipe;}
constexpr uint32_t DSBInterrupt(unsigned pipe,unsigned dsb) {return 0x70B28+0x1000*pipe+0x100*dsb;}
// Linux intel_dsb_regs.h: HEAD +0, TAIL +4, CTRL +8, INTERRUPT +0x28.
// Only CTRL contains ENABLE/BUSY; a nonzero HEAD is not execution state.
constexpr uint32_t DSBControl(unsigned pipe,unsigned dsb) {return DSBInterrupt(pipe,dsb)-0x20;}
enum class Status : uint32_t {Unavailable,Complete,Power,ForeignIRQ,Topology,Readback,Faulted};
struct State {
    Display13Transcoder::Bindings transcoders;
    bool begun {},enabled {},faulted {};
    Status firstFailure {Status::Unavailable};
    uint32_t failureRegister {},failureBits {};
    uint32_t excludedPCH {},ports {3},typeC {};
    uint32_t active {},configured {},priorIER[3] {},priorIMR[3] {},priorPCHIER {},priorPCHIMR {};
    // G12 storm mask: pipes whose underrun+DSB-error sources were
    // masked after the cumulative threshold (see collect). Sticky
    // across enable/restore so a re-enable cannot resurrect a storm;
    // vblank/flip delivery is never part of the mask.
    uint32_t stormMasked {};
    // G14: rate-storm observation only (never a mask). rateMasked is
    // retained for receipt-layout compatibility and stays zero.
    uint32_t rateMasked {};
    uint32_t rateStormObserved {};
    uint64_t rateWindowStartUs {},rateCount[3] {},dsbCompletions[3] {};
    // G14 evidence: OR of owned pipe status samples, first/last
    // delivered-vblank timestamps (us, 0 = none / no clock), and
    // collect failures (foreign/power/topology/readback exits).
    uint32_t rawOr[3] {};
    uint64_t firstVblankUs[3] {},lastVblankUs[3] {};
    uint64_t collectFailures {};
    // Stage95 collect softening: foreign sources masked in place
    // (bits+count) and banks skipped (softSkips) instead of the
    // permanent faulted/Master=0 latch that starved vblank/flip
    // completion and hung WindowServer (cross-stage intermittent
    // black screen). Completion bits are never masked here.
    uint32_t foreignMasked {};
    uint64_t foreignMaskedCount {},softSkips {};
    uint32_t priorTCEnable {},priorDDIEnable {},priorDSB[3][3] {},lastMaster {},raw[3] {},lastPCH {},lastDDI {},lastTC {},foreign {};
    uint64_t interrupts {},vblanks[3] {},flips[3] {},underruns[3] {},dsbErrors[3] {};
    // Stage115 flip software-completion (101 depth accounting,
    // (98) cadence-tuned full-course: every org-success flip
    // increments pendingDepth (97's single slot swallowed 21
    // flips while pending, starving WindowServer surface
    // retirement). Hardware flip bit decrements; collect() drains
    // one synthesized native completion once the oldest pending
    // is >2 vblanks old, at any depth and any flipSeq (100's
    // outside-boot-window depth>=2 gate starved single pending
    // flips: video coherent for 1-2min, then incoherent once
    // flipSeq crossed 1800). After each synthesis the stamp is
    // refreshed to vblanks-1, so the next drain is 2 vblanks
    // later (~30/s at 59Hz, up from 100's effective ~20/s;
    // deliberately not 1/vblank ~59/s, 98's steady-state rate
    // that coincided with key/mouse death). wouldSoft counts
    // pending pens reaching the cadence threshold tick
    // (vblanks==stamp+2) still uncompleted, i.e. held one more
    // vblank by the cadence. flipSeqMirror is still written by
    // the flip path but no longer gates synthesis.
    // SURF/SURFLIVE only bucket.
    uint64_t pendingDepth {},pendingVblank {},pendingArmed {},
        hwCompletions {},softCompletions {},softSurfLive {},
        softSurfStale {},maxDepth {},wouldSoft {},
        flipSeqMirror {};
    // Stage115 presentation evidence (106 sampling retained).
    // presentSubmits/overwriteLive/dsl/surf sampled per flip
    // (lifecycle); pendingOnSubmit at arm; holdLatch counts
    // vblanks synthesis was held for SURF!=SURFLIVE;
    // earlyForced counts bounded escapes (age>stamp+8) that
    // synthesized before latch. All plain counters, flush-only
    // publication, no hot-path setProperty.
    uint64_t presentSubmits {},overwriteLive {},
        pendingOnSubmit {},holdLatch {},earlyForced {},
        maxFlipExecUs {};
    uint32_t dslMin {},dslMax {},surfA {},surfB {},
        surfliveLast {},armedFrmcount {};
    // Stage115 bklt async mirrors, flush-only in
    // WEX123BkltReceipt [21]=bkltState [22]=bkltOutcome
    // [23]=bkltLevel [26]=bkltExtra [27]=bkltCredits.
    uint64_t bkltState {},bkltOutcome {},bkltLevel {},
        bkltExtra {},bkltCredits {};
    // Stage115 menu contract: get bklt calls/donor-ok/
    // synthesized, last donor result|value<<32.
    uint64_t getBkltCalls {},getBkltDonorOk {},
        getBkltSynth {},getBkltLast {};
    // Stage118 qualification census: last-8 get/set
    // attribute ring, packed attr|resultLow8<<32|
    // conn<<40|valueLow16<<44 (conn 15 = setAttribute
    // non-connection). Atomics only, flush-only publish
    // in WEX123BkltReceipt [32..49].
    uint64_t attrGetSeq {},attrGetRing[8] {},
        attrSetSeq {},attrSetRing[8] {};
    uint32_t syncFrmctlPreA {},syncFrmctlPreC {},
        syncFrmctlPostA {},syncFrmctlPostC {};
    // Stage123 completion phase A/B/A discriminator (base
    // 122): soft synthesis already runs in the pipe0 vblank
    // IRQ every 2 vblanks (~30/s); only its phase shifts.
    // Wall-clock segments from the first pending flip:
    // seg0 baseline 0-180s (drain vblanks>stamp+2), seg1
    // phase-shifted 180-420s (drain vblanks>stamp+3, stamp
    // refreshed to vblanks-2 so cadence stays 2 vblanks,
    // completion lands 1 vblank later), seg2 baseline
    // 420-600s, seg3 post baseline. No TE wait, no blocking,
    // no FRMCTL/PPS/DSCA writes; no clock (nowUs==0) or a
    // backwards clock falls back to baseline and counts.
    // Per-segment drain/parity/interval/depth stats are
    // flush-only in WEX123BkltReceipt [57..72].
    uint64_t phaseAnchorUs {},phaseSeg {},phaseFallback {},
        phaseLastDrainUs {};
    uint64_t segDrains[4] {},segEven[4] {},
        segIntervalSumUs[4] {};
    uint32_t segIntervalMinUs[4] {},segIntervalMaxUs[4] {},
        segMaxDepth[4] {},segWouldSoft[4] {};
    uint32_t phaseLastDrainSeg {4};
    uint32_t lastSurf {},lastSurflive {},lastPlaneCtl {};
};
inline void recordAttrCensus(State &s,bool isSet,int connection,
    uint32_t attribute,uint32_t result,uint64_t value) {
    const uint64_t packed=uint64_t(attribute)|
        (uint64_t(result&0xFF)<<32)|
        (uint64_t(uint32_t(connection)&0xF)<<40)|
        ((value&0xFFFF)<<44);
    if(isSet) {
        const auto seq=__atomic_add_fetch(&s.attrSetSeq,1,
            __ATOMIC_RELAXED);
        __atomic_store_n(&s.attrSetRing[(seq-1)%8],packed,
            __ATOMIC_RELAXED);
    } else {
        const auto seq=__atomic_add_fetch(&s.attrGetSeq,1,
            __ATOMIC_RELAXED);
        __atomic_store_n(&s.attrGetRing[(seq-1)%8],packed,
            __ATOMIC_RELAXED);
    }
}
inline uint32_t pipeEnabledBits(const State &s,unsigned pipe) {
    uint32_t bits=PipeOwned&~4U;
    if(pipe<3 && (s.stormMasked&(1U<<pipe)))bits&=~StormBits;
    // G14: vblank/flip completion bits are never rate-masked.
    return bits;
}
inline uint32_t dsbEnabledBits(const State &s,unsigned pipe) {
    // Program-completion enable (bit16) always stays (G14); error
    // enables (bits17..19) drop with the G12 storm mask.
    uint32_t bits=0xF0000U;
    if(pipe<3 && (s.stormMasked&(1U<<pipe)))bits&=~0xE0000U;
    return bits;
}
struct Events {uint32_t pipe {},aux {},hotplug {};Status status {Status::Unavailable};};
struct ActivePipes {Status status {Status::Unavailable};uint32_t active {},allowed {};};
inline bool powered(uint32_t wells,unsigned pipe) {
    if(wells==UINT32_MAX || pipe>=3 || (wells&3)!=3)return false;
    return (wells&(1U<<(10+2*pipe))) && (!pipe || (wells&(1U<<2)));
}
template<class IO> ActivePipes readActivePipes(IO &io,uint32_t allowed,const Display13Transcoder::Bindings &transcoders={}) {
    ActivePipes r;r.allowed=allowed;
    if(!allowed || (allowed&~7U) || !transcoders.valid()) {r.status=Status::Topology;return r;}
    const auto wells=io.read(Driver);if(wells==UINT32_MAX) {r.status=Status::Readback;return r;}
    if(transcoders.dsi0Pipe<3 && !powered(wells,transcoders.dsi0Pipe)) {r.status=Status::Power;return r;}
    for(unsigned p=0;p<3;++p)if(powered(wells,p)) {
        const auto conf=Display13Transcoder::control(io,p,transcoders);
        if(conf==UINT32_MAX) {r.status=Status::Readback;return r;}
        if(transcoders.dsi(p) && (conf&0xC0000000U) && (conf&0xC0000000U)!=0xC0000000U) {r.status=Status::Topology;return r;}
        if(conf&Enable)r.active|=1U<<p;
    }
    r.status=r.active && !(r.active&~allowed) ? Status::Complete : Status::Topology;return r;
}
inline uint32_t nativePipe(uint32_t raw,unsigned pipe) {
    if(pipe>=3)return 0;
    uint32_t result=0;
    if(raw&1)result|=1U<<pipe;
    if(raw&8)result|=1U<<(3+pipe);
    if(raw&0x80600000)result|=1U<<(6+pipe); // ADL hard/soft and FIFO underrun.
    if(raw&4)result|=1U<<(9+pipe);
    for(unsigned dsb=0;dsb<3;++dsb)if(raw&(1U<<(13+dsb)))result|=1U<<(14+3*dsb+pipe);
    return result;
}
inline uint32_t pchOwned(const State &s) {return ((s.ports&7)<<16)|(((s.ports&~s.typeC)>>3)<<24);}
inline uint32_t northOwned(const State &s) {return (s.typeC>>3)<<16;}
constexpr uint32_t NorthControl=0x44038;
inline uint32_t northControl(const State &s,uint32_t value) {
    uint32_t r=0;for(unsigned tc=0;tc<4;++tc)if(s.typeC&(8U<<tc))r|=value<<(4*tc);return r;
}
// Exact c004fc1a processDEInterrupt: DP-alt events occupy the second output
// word, bits2*TC (long) / 2*TC+1 (short), not PCH legacy hotplug bits6+.
inline uint32_t nativeDPAlt(uint32_t pending,uint32_t control) {
    uint32_t r=0;for(unsigned tc=0;tc<4;++tc)if(pending&(1U<<(16+tc))) {
        if(control&(2U<<(4*tc)))r|=1U<<(2*tc);
        if(control&(1U<<(4*tc)))r|=2U<<(2*tc);
    }return r;
}
// Linux GEN11_DE_HPD: TC1..6 at bits16..21, TBT1..6 at bits0..5.
// Apply the same connector exclusion to both PCH and north HPD banks.
// Reference: samranahmad09/WhateverXe-RaptorLakeP, 2195924, this header.
constexpr uint32_t HPDBank=0x44478;
constexpr uint32_t hpdExcluded(uint32_t excludedPCH) {
    const uint32_t ports=(excludedPCH>>24)&0x3FU;return ports|(ports<<16);
}
inline uint32_t ddiMask(const State &s,uint32_t value) {
    uint32_t m=0;for(unsigned p=0;p<3;++p)if(s.ports&(1U<<p))m|=value<<(4*p);return m;
}
inline uint32_t tcMask(const State &s,uint32_t value) {
    uint32_t m=0;for(unsigned tc=0;tc<4;++tc)if((s.ports&~s.typeC)&(8U<<tc))m|=value<<(4*tc);return m;
}
inline uint32_t nativeHotplug(uint32_t sde,uint32_t ddi,uint32_t tcStatus=0) {
    uint32_t result=0;
    for(unsigned port=0;port<3;++port)if(sde&(1U<<(16+port))) {
        if(ddi&(2U<<(4*port)))result|=1U<<(2*port); // long pulse
        else if(ddi&(1U<<(4*port)))result|=1U<<(2*port+1); // short pulse
    }
    for(unsigned tc=0;tc<4;++tc)if(sde&(1U<<(24+tc))) {
        if(tcStatus&(2U<<(4*tc)))result|=1U<<(6+2*tc);
        if(tcStatus&(1U<<(4*tc)))result|=1U<<(7+2*tc);
    }
    return result;
}
template<class IO> bool available(IO &io) {
    return io.readable(GfxMaster) && io.readable(Driver) && io.readable(0xC400C) &&
        io.readable(DDIControl) && io.readable(0x72D28);
}
template<class IO> Status fail(IO &io,State &s,Status status,uint32_t reg=0,uint32_t bits=0) {
    if(!s.faulted) {s.firstFailure=status;s.failureRegister=reg;s.failureBits=bits;}
    s.faulted=true;s.enabled=false;
    if(io.readable(Master))io.write(Master,0); // Stop a repeated unsupported DE IRQ.
    return status;
}
// Only powered banks are touched. Unrelated enabled IRQ sources constitute a
// different owner; do not clear them or pretend to have installed their handler.
constexpr uint32_t NativeGT=(3U)|(1U<<29); // Exact donor non-display callback dispatch.
// A caller may expand this mask only after validating/publishing each native
// pipe's resources. Keep the live boot backend's default at pipe A. Changing
// the set requires the existing masked/quiesced transition, not an idempotent
// enable that silently admits a newly active bank.
template<class IO> Status enable(IO &io,State &s,uint32_t excludedPCH=0,uint32_t sharedGT=0,uint32_t expectedPipes=1,uint32_t ports=3,uint32_t typeC=0) {
    if(s.faulted)return Status::Faulted;
    const bool dsi=s.transcoders.dsi0Pipe!=UINT32_MAX;
    if(!s.transcoders.valid() || (!ports && !dsi) || (dsi && (ports&1)) || (ports&~0x7FU) || (typeC&~(ports&0x78)) || (s.begun && (ports!=s.ports || typeC!=s.typeC)))return fail(io,s,Status::Topology);
    if(dsi)excludedPCH|=1U<<16; // HPD-A is the panel reset GPIO, not hotplug.
    s.ports=ports;s.typeC=typeC;excludedPCH|=(typeC>>3)<<24;
    if((excludedPCH&pchOwned(s)) || (excludedPCH&~(PCHTypeC|PCHCombo)) || (sharedGT && sharedGT!=NativeGT) || !expectedPipes || (expectedPipes&~7U))return fail(io,s,Status::Topology);
    if(!available(io) || (typeC && !io.readable(NorthControl)) || ((ports&0x78) && !io.readable(TCControl)))return Status::Unavailable;
    // Native repeated enable is idempotent. Do not drop a pending flip/DSB
    // completion or undo hwSetInterruptForTransaction's VBL mask.
    if(s.enabled && excludedPCH!=s.excludedPCH)return fail(io,s,Status::Topology);
    if(s.enabled && s.active && s.active!=expectedPipes)return fail(io,s,Status::Topology);
    if(s.enabled && s.active)return (io.read(Master)&Enable) && (io.read(GfxMaster)&Enable) ?
        Status::Complete : fail(io,s,Status::Readback);
    auto wells=io.read(Driver);
    if(dsi && !powered(wells,s.transcoders.dsi0Pipe))return fail(io,s,Status::Power);
    for(unsigned p=0;p<3;++p)if((expectedPipes&(1U<<p)) && !powered(wells,p))return fail(io,s,Status::Power);
    uint32_t active=0,configured=0;
    for(unsigned p=0;p<3;++p)if(powered(wells,p)) {
        const auto conf=Display13Transcoder::control(io,p,s.transcoders);
        if(conf==UINT32_MAX)return fail(io,s,Status::Readback);
        if(s.transcoders.dsi(p) && (conf&0xC0000000U) && (conf&0xC0000000U)!=0xC0000000U)return fail(io,s,Status::Topology);
        if(conf&Enable)active|=1U<<p;
        const auto ier=io.read(PipeIIR(p)+4),imr=io.read(PipeIIR(p)-4);
        if((ier&~imr)&~PipeOwned)return fail(io,s,Status::ForeignIRQ,PipeIIR(p)+4,(ier&~imr)&~PipeOwned);
        if(!(s.configured&(1U<<p))) {s.priorIER[p]=ier;s.priorIMR[p]=imr;}
        configured|=1U<<p;
    }
    if(active!=expectedPipes)return fail(io,s,Status::Topology);
    // Fixed links use PCH HPD; USB-C DP-alt uses north TC HPD. TBT is not
    // implemented. Preserve status for excluded transports while masking them.
    const uint32_t excludedHPD=hpdExcluded(excludedPCH|((ports&0x78)<<21))&~northOwned(s);
    constexpr uint32_t otherBanks[] {0x44448,0x44468,HPDBank,0x44488};
    for(auto iir : otherBanks) {
        auto pending=io.read(iir+4)&~io.read(iir-4);
        if(iir==HPDBank)pending&=~(excludedHPD|northOwned(s));
        if(pending)return fail(io,s,Status::ForeignIRQ,iir+4,pending);
    }
    const auto pchIER=io.read(0xC400C),pchIMR=io.read(0xC4004);
    if((pchIER&~pchIMR)&~(pchOwned(s)|excludedPCH))
        return fail(io,s,Status::ForeignIRQ,0xC400C,(pchIER&~pchIMR)&~(pchOwned(s)|excludedPCH));
    if(!s.begun) {
        s.priorPCHIER=pchIER;s.priorPCHIMR=pchIMR;
        s.priorDDIEnable=io.read(DDIControl)&ddiMask(s,8);
        if(ports&0x78)s.priorTCEnable=io.read(TCControl)&tcMask(s,8);
    }
    const auto foreignMaster=io.read(GfxMaster)&((3U)|(3U<<29))&~sharedGT;
    if(foreignMaster)return fail(io,s,Status::ForeignIRQ,GfxMaster,foreignMaster);
    io.write(Master,0);
    if(excludedPCH) {
        // Exclusive native FB takeover: a connector excluded by the native
        // policy must not retain its GOP-era hotplug enable. Preserve every
        // unrelated mask/enable and do not acknowledge excluded IIR status.
        io.write(0xC4004,pchIMR|excludedPCH);
        io.write(0xC400C,pchIER&~excludedPCH);
        if((io.read(0xC400C)&excludedPCH) || (~io.read(0xC4004)&excludedPCH))
            return fail(io,s,Status::Readback);
    }
    if(excludedHPD) {
        // Keep pending north status and every unrelated source intact.
        io.write(HPDBank-4,io.read(HPDBank-4)|excludedHPD);
        io.write(HPDBank+4,io.read(HPDBank+4)&~excludedHPD);
        if((io.read(HPDBank+4)&excludedHPD) || (~io.read(HPDBank-4)&excludedHPD))
            return fail(io,s,Status::Readback);
    }
    if(typeC) {
        const auto ctl=io.read(NorthControl);
        if(ctl==UINT32_MAX)return fail(io,s,Status::Readback);
        io.write(NorthControl,(ctl&~0x333333U)|northControl(s,8)|(ctl&northControl(s,3)));
        io.write(HPDBank-4,io.read(HPDBank-4)&~northOwned(s));
        io.write(HPDBank+4,io.read(HPDBank+4)|northOwned(s));
        const auto stale=io.read(HPDBank)&northOwned(s);if(stale)io.write(HPDBank,stale);
        if((io.read(NorthControl)&northControl(s,8))!=northControl(s,8) ||
           (io.read(HPDBank+4)&northOwned(s))!=northOwned(s) || (io.read(HPDBank-4)&northOwned(s)))
            return fail(io,s,Status::Readback);
    }
    s.excludedPCH=excludedPCH;
    for(unsigned p=0;p<3;++p)if(configured&(1U<<p)) {
        const auto enabled=(active&(1U<<p)) ? pipeEnabledBits(s,p) : 0U;
        io.write(PipeIIR(p)-4,(io.read(PipeIIR(p)-4)|PipeOwned)&~enabled);
        io.write(PipeIIR(p)+4,(io.read(PipeIIR(p)+4)&~PipeOwned)|enabled);
        // Clear observed stale owned status twice, as in the native reset.
        for(unsigned repeat=0;repeat<2;++repeat) {
            const auto stale=io.read(PipeIIR(p))&PipeOwned;if(stale)io.write(PipeIIR(p),stale);
        }
        if(active&(1U<<p))for(unsigned dsb=0;dsb<3;++dsb) {
            const auto reg=DSBInterrupt(p,dsb),value=io.read(reg);
            if(value==UINT32_MAX)return fail(io,s,Status::Readback);
            if(!s.begun)s.priorDSB[p][dsb]=value&0xF0000;
            // Enable Gen12/13 program/error statuses, never MTL ATS bit20.
            io.write(reg,(value&~0xF000FU)|dsbEnabledBits(s,p));
        }
    }
    const auto ddi=io.read(DDIControl);
    if(ddi==UINT32_MAX)return fail(io,s,Status::Readback);
    // DSI's HPD-A is an output GPIO: disable its HPD detector, preserve
    // OUTPUT_DATA bit2 and leave its W1C status untouched under this IRQ lock.
    io.write(DDIControl,(ddi&~(0x3333U|(dsi?8U:0U)))|ddiMask(s,8)|(ddi&ddiMask(s,3)));
    if(dsi && (io.read(DDIControl)&12)!=(ddi&4))return fail(io,s,Status::Readback);
    if(ports&0x78) {
        const auto tc=io.read(TCControl);s.lastTC=tc;if(tc==UINT32_MAX)return fail(io,s,Status::Readback);
        io.write(TCControl,(tc&~0x333333U)|tcMask(s,8)|(tc&tcMask(s,3)));
        if((io.read(TCControl)&tcMask(s,8))!=tcMask(s,8))return fail(io,s,Status::Readback);
    }
    io.write(0xC4004,io.read(0xC4004)&~pchOwned(s));
    io.write(0xC400C,io.read(0xC400C)|pchOwned(s));
    const auto stale=io.read(0xC4008)&pchOwned(s);if(stale)io.write(0xC4008,stale);
    // Verify bank masks before admitting the actual PCI interrupt source.
    for(unsigned p=0;p<3;++p)if(configured&(1U<<p)) {
        const auto expected=(active&(1U<<p)) ? pipeEnabledBits(s,p) : 0U;
        if((io.read(PipeIIR(p)+4)&PipeOwned)!=expected ||
           (io.read(PipeIIR(p)-4)&PipeOwned)!=(PipeOwned&~expected))return fail(io,s,Status::Readback);
        if(active&(1U<<p))for(unsigned d=0;d<3;++d)
            if((io.read(DSBInterrupt(p,d))&0xF0000)!=dsbEnabledBits(s,p))return fail(io,s,Status::Readback);
    }
    if((io.read(DDIControl)&ddiMask(s,8))!=ddiMask(s,8) ||
       (io.read(0xC400C)&pchOwned(s))!=pchOwned(s) || (io.read(0xC4004)&pchOwned(s)))return fail(io,s,Status::Readback);
    s.begun=true;s.configured|=configured;s.active=active;
    io.write(GfxMaster,Enable);io.write(Master,Enable);
    if(!(io.read(Master)&Enable) || !(io.read(GfxMaster)&Enable))return fail(io,s,Status::Readback);
    s.enabled=true;return Status::Complete;
}
// Caller has proved total display power loss and restored its power/clock
// dependencies. Cached armed banks no longer describe hardware. Reinstall
// both pipe interrupts and connector detection, not just the live DSI bank.
template<class IO> Status restoreAfterPowerLoss(IO &io,State &s,uint32_t allowed) {
    if(!s.begun || s.faulted)return Status::Unavailable;
    const auto actual=readActivePipes(io,allowed,s.transcoders);
    if(actual.status!=Status::Complete)return actual.status;
    io.write(Master,0);
    if(io.read(Master)&Enable)return fail(io,s,Status::Readback);
    s.enabled=false;s.active=0;
    return enable(io,s,s.excludedPCH,NativeGT,actual.active,s.ports,s.typeC);
}
// A previously installed IRQ owner may be resumed before its pipe. Keep this
// temporary absence distinct from enable()'s permanent topology/IRQ failures.
// Reference: jkbuha/WhateverXe cf51935, resume rearm; native enablePipe arms VBL
// after PIPECONF. The caller holds the IRQ lock and retries at that boundary.
template<class IO> bool deferRearm(IO &io,const State &s,uint32_t admitted) {
    if(!s.begun || s.faulted || !admitted || (admitted&~7U) || !s.transcoders.valid())return false;
    const auto wells=io.read(Driver);
    if(wells==UINT32_MAX || (wells&3)!=3)return false;
    // Admission is a set of possible consumers, not a promise that every
    // peer power well is currently on. Never read an unpowered bank.
    for(unsigned p=0;p<3;++p)if(powered(wells,p)) {
        const auto conf=Display13Transcoder::control(io,p,s.transcoders);
        if(conf==UINT32_MAX || (conf&0xC0000000U))return false;
    }
    const auto actual=readActivePipes(io,admitted,s.transcoders);
    return actual.status==Status::Topology && !actual.active;
}
template<class IO> Status disable(IO &io,State &s) {
    if(!s.begun || !io.readable(Master))return Status::Unavailable;
    io.write(Master,0);s.enabled=false;
    return (io.read(Master)&Enable) ? fail(io,s,Status::Readback) : Status::Complete;
}
// Caller holds the native IRQ lock. Add only newly active qualified banks;
// peer masks/status, PCH, GT and both masters are untouched. No IRQ reset or
// stale-status ACK is part of this native activation boundary.
template<class IO> Status extendActivePipes(IO &io,State &s,uint32_t allowed) {
    if(!s.begun || !s.enabled || s.faulted)return Status::Unavailable;
    const auto actual=readActivePipes(io,allowed,s.transcoders);
    if(actual.status!=Status::Complete)return actual.status;
    // s.active tracks armed IRQ banks, not currently running transcoders.
    // Native display-off may stop a peer while retaining its powered bank.
    // Preserve that bank and pending completions until explicit retirement;
    // it must not prevent another pipe from being rearmed during wake.
    const auto master=io.read(Master),gfx=io.read(GfxMaster);
    if(master==UINT32_MAX || gfx==UINT32_MAX || !(master&Enable) || !(gfx&Enable))return Status::Readback;
    const auto added=actual.active&~s.active;
    uint32_t ier[3] {},imr[3] {},dsb[3][3] {};
    for(unsigned p=0;p<3;++p)if(added&(1U<<p)) {
        ier[p]=io.read(PipeIIR(p)+4);imr[p]=io.read(PipeIIR(p)-4);
        if(ier[p]==UINT32_MAX || ((ier[p]&~imr[p])&~PipeOwned))return Status::ForeignIRQ;
        for(unsigned d=0;d<3;++d) {
            dsb[p][d]=io.read(DSBInterrupt(p,d));if(dsb[p][d]==UINT32_MAX)return Status::Readback;
        }
    }
    for(unsigned p=0;p<3;++p)if(added&(1U<<p)) {
        const uint32_t enabled=pipeEnabledBits(s,p);
        if(!(s.configured&(1U<<p))) {s.priorIER[p]=ier[p];s.priorIMR[p]=imr[p];}
        io.write(PipeIIR(p)-4,(imr[p]|PipeOwned)&~enabled);
        io.write(PipeIIR(p)+4,(ier[p]&~PipeOwned)|enabled);
        for(unsigned d=0;d<3;++d) {
            if(!(s.configured&(1U<<p)))s.priorDSB[p][d]=dsb[p][d]&0xF0000;
            io.write(DSBInterrupt(p,d),(dsb[p][d]&~0xF000FU)|dsbEnabledBits(s,p)); // lower pending bits are W1C: write zero.
        }
        if((io.read(PipeIIR(p)+4)&PipeOwned)!=enabled ||
           (io.read(PipeIIR(p)-4)&PipeOwned)!=(PipeOwned&~enabled))return fail(io,s,Status::Readback);
        for(unsigned d=0;d<3;++d)if((io.read(DSBInterrupt(p,d))&0xF0000)!=dsbEnabledBits(s,p))return fail(io,s,Status::Readback);
        s.configured|=1U<<p;s.active|=1U<<p;
    }
    return Status::Complete;
}
// A last *owned* display request can disappear only after the pipe and
// autonomous DSB execution stopped. Domain bits are the power core's fixed
// PW1/PW2/A/B/C/DDI_B ABI. The caller blocks affected bank access during release.
inline uint32_t affectedPipes(uint32_t domains,uint32_t ddiA=7,uint32_t ddiB=1,uint32_t ddiC=7,
                              uint32_t tc1=7,uint32_t tc2=7,uint32_t tc3=7,uint32_t tc4=7) {
    const uint32_t map[] {ddiA,ddiB,ddiC,tc1,tc2,tc3,tc4};
    for(auto mask:map)if(mask&~7U)return 7;
    uint32_t pipes=(domains>>2)&7;
    if(domains&1)pipes|=7;
    if(domains&2)pipes|=6;
    for(unsigned port=0;port<7;++port) {
        const auto scope=Display13Power::ddiDomain(port)|(port>=3?Display13Power::auxDomain(port):0);
        if(domains&scope)pipes|=map[port];
    }
    return pipes;
}
inline uint32_t portPowerDomains() {
    uint32_t domains=0;
    for(unsigned p=0;p<7;++p)domains|=Display13Power::ddiDomain(p)|(p>=3?Display13Power::auxDomain(p):0);
    return domains;
}
// Stop verification needs PW1 state and request, with no fourth pipe.
// A firmware handoff can check this before disabling any consumer.
inline bool consumerWellsReady(uint32_t wells) {
    return wells!=UINT32_MAX && (wells&3)==3 && !(wells&(3U<<16));
}
// PLL bypass transitions retain pending interrupt status. Unlike physical
// well release, they only need stopped consumers while the master is masked.
template<class IO> bool consumersStopped(IO &io,uint32_t pipes,const Display13Transcoder::Bindings &transcoders={}) {
    if(!transcoders.valid())return false;
    const auto wells=io.read(Driver);
    if(!consumerWellsReady(wells))return false;
    if(transcoders.dsi0Pipe<3 && (pipes&(1U<<transcoders.dsi0Pipe)) && !powered(wells,transcoders.dsi0Pipe))return false;
    for(unsigned p=0;p<3;++p)if((pipes&(1U<<p)) && powered(wells,p)) {
        const auto conf=Display13Transcoder::control(io,p,transcoders),cursor=io.read(0x70080+0x1000*p);
        const auto trans=io.read(transcoders.function(p));
        if(conf==UINT32_MAX || cursor==UINT32_MAX || trans==UINT32_MAX ||
           (conf&0xC0000000) || (cursor&63) || (trans&Enable))return false;
        if(transcoders.dsi(p)) {
            const auto normal=io.read(0x60400+0x1000*p);
            if(normal==UINT32_MAX || (normal&Enable))return false;
        }
        for(unsigned n=0;n<5;++n) {
            const auto plane=io.read(0x70180+0x1000*p+0x100*n);
            if(plane==UINT32_MAX || (plane&Enable))return false;
        }
        for(unsigned d=0;d<3;++d) {
            const auto ctrl=io.read(DSBControl(p,d));
            if(ctrl==UINT32_MAX || (ctrl&(Enable|1)))return false;
        }
    }
    return true;
}
// Exact native E08 event bits emitted by nativePipe(). This is independent
// of DDI HPD events in E10, which remain pending for the connected port.
constexpr uint32_t pipeEvents(unsigned pipe) {
    return pipe<3 ? ((1U<<pipe)|(1U<<(3+pipe))|(1U<<(6+pipe))|(1U<<(9+pipe))|
        (1U<<(14+pipe))|(1U<<(17+pipe))|(1U<<(20+pipe))) : 0;
}
// Caller holds the IRQ lock after masking DE master and draining real HW/SW
// handlers. queued is the actual native E08 word, never a fabricated zero.
// Hardware STOP_ACK/idle DSB qualify retirement; this function stops only the
// target bank's notifications. PCH HDMI, GT and every other pipe are preserved.
template<class IO> Status parkStoppedPipe(IO &io,State &s,unsigned pipe,unsigned handlers,unsigned softwareHandlers,uint32_t queued) {
    if(s.faulted)return Status::Faulted;
    if(!s.begun || pipe>=3 || !(s.configured&(1U<<pipe)))return Status::Unavailable;
    const auto master=io.read(Master);
    if(master==UINT32_MAX)return Status::Readback;
    if((master&Enable) || handlers || softwareHandlers || (queued&pipeEvents(pipe)))return Status::Unavailable;
    if(!powered(io.read(Driver),pipe))return Status::Power;
    if(!consumersStopped(io,1U<<pipe,s.transcoders))return Status::Topology;
    const auto iir=PipeIIR(pipe),ier=io.read(iir+4),imr=io.read(iir-4);
    // IMR=all ones is the valid fully masked state, including a re-park.
    if(ier==UINT32_MAX)return Status::Readback;
    if((ier&~imr)&~PipeOwned)return Status::ForeignIRQ;
    uint32_t dsb[3];
    for(unsigned d=0;d<3;++d) {
        dsb[d]=io.read(DSBInterrupt(pipe,d));
        if(dsb[d]==UINT32_MAX)return Status::Readback;
    }
    io.write(iir-4,imr|PipeOwned);io.write(iir+4,ier&~PipeOwned);
    for(unsigned d=0;d<3;++d)io.write(DSBInterrupt(pipe,d),dsb[d]&~0xF000FU);
    const auto stale=io.read(iir)&PipeOwned;if(stale)io.write(iir,stale);
    if((io.read(iir+4)&PipeOwned) || (~io.read(iir-4)&PipeOwned))return fail(io,s,Status::Readback);
    for(unsigned d=0;d<3;++d)if(io.read(DSBInterrupt(pipe,d))&0xF0000)return fail(io,s,Status::Readback);
    if(!consumersStopped(io,1U<<pipe,s.transcoders))return fail(io,s,Status::Topology);
    s.active&=~(1U<<pipe);return Status::Complete;
}
// Caller has masked the master, drained native handlers and stopped all
// consumers. PW1 remains powered for the PCH HDMI hotplug bank. Keep pending
// HPD status: it may already contain the reconnect edge.
template<class IO> Status hotplugOnly(IO &io,State &s,bool preservePipeStatus=false) {
    if(!s.begun || s.faulted)return Status::Unavailable;
    const auto master=io.read(Master);if(master==UINT32_MAX)return Status::Readback;
    const bool already=master&Enable;
    if(already && (!preservePipeStatus || !s.enabled || s.active))return Status::Unavailable;
    const auto wells=io.read(Driver);
    if(wells==UINT32_MAX || (wells&3)!=3)return Status::Power;
    if(!consumersStopped(io,7,s.transcoders))return Status::Topology;
    if((io.read(DDIControl)&ddiMask(s,8))!=ddiMask(s,8) ||
       (io.read(0xC400C)&pchOwned(s))!=pchOwned(s) || (io.read(0xC4004)&pchOwned(s)))return Status::Readback;
    uint32_t ier[3] {},imr[3] {};
    // Inspect every powered bank before any mutation; an unknown peer must
    // not leave earlier banks masked or acknowledged as a side effect.
    for(unsigned p=0;p<3;++p)if(powered(wells,p)) {
        ier[p]=io.read(PipeIIR(p)+4);imr[p]=io.read(PipeIIR(p)-4);
        if(ier[p]==UINT32_MAX)return Status::Readback;
        if((ier[p]&~imr[p])&~PipeOwned)return Status::ForeignIRQ;
        if(already && ((ier[p]&PipeOwned) || (~imr[p]&PipeOwned)))return Status::Unavailable;
    }
    if(already)return Status::Complete; // Verified HPD-only; no pending ACK or writes.
    for(unsigned p=0;p<3;++p)if(powered(wells,p)) {
        io.write(PipeIIR(p)-4,imr[p]|PipeOwned);io.write(PipeIIR(p)+4,ier[p]&~PipeOwned);
        if(!preservePipeStatus) {const auto stale=io.read(PipeIIR(p))&PipeOwned;if(stale)io.write(PipeIIR(p),stale);}
        if((io.read(PipeIIR(p)+4)&PipeOwned) || (~io.read(PipeIIR(p)-4)&PipeOwned))return Status::Readback;
    }
    s.active=0;io.write(Master,Enable);
    if(!(io.read(Master)&Enable))return fail(io,s,Status::Readback);
    s.enabled=true;return Status::Complete;
}
// The runtime supplies one mask to WM checks, this hardware proof and its
// access block. Never silently derive a different DDI mapping inside the proof.
template<class IO> bool quiescentPipes(IO &io,const State &s,uint32_t domains,unsigned handlers,uint32_t pipes) {
    const auto required=affectedPipes(domains,0,0,0,0,0,0,0);
    if((pipes&~7U) || (pipes&required)!=required || ((domains&portPowerDomains()) && !pipes))return false;
    if(!domains)return true;
    const auto master=io.read(Master);
    if(master==UINT32_MAX)return false;
    // An inactive B/C well can be released while A keeps displaying. The
    // donor's temporary PG3 scope must not force the active HDMI pipe off.
    const bool active=(domains&1) || (domains&portPowerDomains()) || (pipes&s.active);
    if(active && (handlers || s.enabled || (master&Enable)))return false;
    if(master&(pipes<<16))return false;
    const auto wells=io.read(Driver);if(wells==UINT32_MAX)return false;
    for(unsigned port=0;port<7;++port)if(domains&(Display13Power::ddiDomain(port)|(port>=3?Display13Power::auxDomain(port):0))) {
        const auto ddi=io.read(0x64000+port*0x100);
        if(ddi==UINT32_MAX || (ddi&Enable))return false;
    }
    if(!consumersStopped(io,pipes,s.transcoders))return false;
    for(unsigned p=0;p<3;++p)if((pipes&(1U<<p)) && powered(wells,p)) {
        // No bank notification is unmasked for a domain about to disappear.
        if(!active && (io.read(PipeIIR(p)+4)&~io.read(PipeIIR(p)-4)))return false;
    }
    return true;
}
template<class IO> bool quiescent(IO &io,const State &s,uint32_t domains,unsigned handlers) {
    return quiescentPipes(io,s,domains,handlers,affectedPipes(domains));
}
// Caller owns the native workloop gate and IRQ lock. It supplies the real
// DE-permitted handler count, not total GT-only handlers, and real native
// queues. Entry scopes keep new GT-only handlers from gaining DE permission
// after this scope restores the master. No GT register/source is changed.
struct PowerReleaseScope {
    bool held {},enabled {};
    uint32_t master {},affected {},parked {};
};
template<class IO> Status beginPowerRelease(IO &io,State &s,PowerReleaseScope &g,uint32_t domains,uint32_t pipes,
                                           unsigned displayHandlers,unsigned softwareHandlers,
                                           uint32_t queued,uint32_t auxiliary,uint32_t hotplug) {
    if(g.held || !s.begun || s.faulted || !domains || !pipes || (pipes&~7U) ||
       (pipes&affectedPipes(domains,0,0,0,0,0,0,0))!=affectedPipes(domains,0,0,0,0,0,0,0))return Status::Unavailable;
    uint32_t events=0;for(unsigned p=0;p<3;++p)if(pipes&(1U<<p))events|=pipeEvents(p);
    uint32_t hpd=(domains&1)?0x3FFFFU:0;
    for(unsigned port=0;port<7;++port)if(domains&(Display13Power::ddiDomain(port)|(port>=3?Display13Power::auxDomain(port):0)))hpd|=3U<<(2*port);
    if(displayHandlers || softwareHandlers || (queued&events) || auxiliary || (hotplug&hpd))return Status::Unavailable;
    const auto master=io.read(Master),wells=io.read(Driver);
    if(master==UINT32_MAX || wells==UINT32_MAX || bool(master&Enable)!=s.enabled)return Status::Readback;
    if(!consumersStopped(io,pipes,s.transcoders))return Status::Topology;
    // Preflight every bank before parking any. A never-configured bank must
    // already have all notifications masked; it is not ours to clear.
    for(unsigned p=0;p<3;++p)if(pipes&(1U<<p)) {
        if(!powered(wells,p)) {if(s.active&(1U<<p))return Status::Power;continue;}
        const auto ier=io.read(PipeIIR(p)+4),imr=io.read(PipeIIR(p)-4);
        if(ier==UINT32_MAX)return Status::Readback; // Fully masked IMR is valid.
        if((ier&~imr)&~PipeOwned)return Status::ForeignIRQ;
        if(!(s.configured&(1U<<p)) && (ier&~imr))return Status::ForeignIRQ;
        for(unsigned d=0;d<3;++d) {
            const auto dsb=io.read(DSBInterrupt(p,d));
            if(dsb==UINT32_MAX)return Status::Readback;
            if(dsb&15U)return Status::Unavailable; // Native completion/error has not been consumed.
            if(!(s.configured&(1U<<p)) && (dsb&0xF0000))return Status::ForeignIRQ;
        }
    }
    g.held=true;g.enabled=s.enabled;g.master=master;g.affected=pipes;
    io.write(Master,0);s.enabled=false;
    if(io.read(Master)&Enable)return fail(io,s,Status::Readback);
    for(unsigned p=0;p<3;++p)if((pipes&s.configured&(1U<<p)) && powered(wells,p)) {
        const auto status=parkStoppedPipe(io,s,p,displayHandlers,softwareHandlers,queued);
        if(status!=Status::Complete)return status;
        g.parked|=1U<<p;
    }
    return quiescentPipes(io,s,domains,displayHandlers,pipes) ? Status::Complete : Status::Unavailable;
}
template<class IO> Status endPowerRelease(IO &io,State &s,PowerReleaseScope &g) {
    if(!g.held)return Status::Unavailable;
    g.held=false;
    if(s.faulted)return Status::Faulted; // Do not re-enable after a failed write.
    const auto wells=io.read(Driver);
    if(wells==UINT32_MAX)return fail(io,s,Status::Power);
    if((wells&3)!=3) {s.enabled=false;return Status::Complete;} // PW1 off: no DE MMIO until real power-up.
    io.write(Master,g.master&Enable);
    const auto master=io.read(Master);
    if(master==UINT32_MAX || bool(master&Enable)!=bool(g.master&Enable))return fail(io,s,Status::Readback);
    s.enabled=g.enabled;return Status::Complete;
}
template<class IO> Status vblank(IO &io,State &s,unsigned pipe,bool enabled) {
    if(s.faulted)return Status::Faulted;
    if(!s.begun || pipe>=3 || !(s.active&(1U<<pipe)))return Status::Topology;
    if(!powered(io.read(Driver),pipe))return fail(io,s,Status::Power);
    // G14: no rate mask exists to resurrect or preserve; the donor
    // request is applied verbatim.
    const bool effective=enabled;
    const auto iir=PipeIIR(pipe),ier=io.read(iir+4),imr=io.read(iir-4);
    io.write(iir-4,effective ? imr&~1U : imr|1U);
    io.write(iir+4,effective ? ier|1U : ier&~1U);
    const auto pending=io.read(iir)&1;if(pending)io.write(iir,pending);
    if(bool(io.read(iir+4)&1)!=effective || bool(io.read(iir-4)&1)==effective)return fail(io,s,Status::Readback);
    return Status::Complete;
}
// Invoked under native IRQ lock by ProcessInterrupt. No sleeping, allocation,
// registry serialization, PCI config access, or unpowered pipe reads here.
template<class IO> Events collect(IO &io,State &s,uint64_t nowUs=0) {
    Events e;
    if(!s.begun || !s.enabled || s.faulted)return e;
    const auto master=io.read(Master),wells=io.read(Driver);s.lastMaster=master;
    if(master==UINT32_MAX) { // Stage95: try reopen once, never latch faulted.
        ++s.collectFailures;++s.softSkips;io.write(Master,Enable);
        e.status=Status::Complete;return e;}
    io.write(Master,0);++s.interrupts;
    for(unsigned p=0;p<3;++p)if(master&(1U<<(16+p))) {
        if(!powered(wells,p) || !(s.active&(1U<<p))) {
            ++s.collectFailures;++s.softSkips;continue;} // Stage95: skip bank.
        const auto status=io.read(PipeIIR(p));s.raw[p]=status;
        if(status==UINT32_MAX) {++s.collectFailures;++s.softSkips;continue;}
        const auto pending=status&io.read(PipeIIR(p)+4)&~io.read(PipeIIR(p)-4);
        if(pending&~PipeOwned) { // Stage95: mask foreign source only.
            const uint32_t foreignBits=pending&~PipeOwned;
            ++s.collectFailures;s.foreign|=foreignBits;
            s.foreignMasked|=foreignBits;++s.foreignMaskedCount;
            io.write(PipeIIR(p)-4,io.read(PipeIIR(p)-4)|foreignBits);
            io.write(PipeIIR(p)+4,io.read(PipeIIR(p)+4)&~foreignBits);}
        const auto raw=pending&PipeOwned,owned=status&PipeOwned;
        s.rawOr[p]|=owned;
        // G14 ack semantics: ack only delivered (pending) bits plus
        // storm-masked error bits. A masked completion bit (vblank
        // held by ConfigureVBL, flip/DSB completion not yet enabled)
        // is never W1C-swallowed; it stays latched for its consumer.
        const uint32_t ack=raw|((s.stormMasked&(1U<<p)) ?
            (owned&StormBits) : 0U);
        if(ack)io.write(PipeIIR(p),ack);
        e.pipe|=nativePipe(raw,p);
        if(raw&1) {
            ++s.vblanks[p];
            if(nowUs) {
                if(!s.firstVblankUs[p])s.firstVblankUs[p]=nowUs;
                s.lastVblankUs[p]=nowUs;
            }
        }
        if(raw&8)++s.flips[p];if(raw&0x80600000)++s.underruns[p];
        if(p==0) { // Stage101 depth-drain, cadence ~30/s.
            const uint64_t depth=__atomic_load_n(&s.pendingDepth,
                __ATOMIC_RELAXED);
            // Stage123 segment clock (see State): anchor on
            // first pending flip with a clock; seg1 shifts
            // synthesis phase by one vblank, rate unchanged.
            unsigned seg=0;
            if(depth && nowUs && !s.phaseAnchorUs)
                s.phaseAnchorUs=nowUs;
            if(!nowUs || !s.phaseAnchorUs ||
               nowUs<s.phaseAnchorUs) {
                if(depth)++s.phaseFallback;
            } else {
                const uint64_t elapsedUs=
                    nowUs-s.phaseAnchorUs;
                seg=elapsedUs<180000000ULL?0:
                    elapsedUs<420000000ULL?1:
                    elapsedUs<600000000ULL?2:3;
            }
            s.phaseSeg=seg;
            const uint64_t extra=seg==1?3:2;
            if(depth && (raw&8)) {
                ++s.hwCompletions;
                __atomic_sub_fetch(&s.pendingDepth,1,
                    __ATOMIC_RELAXED);
            } else if(depth && (raw&1) &&
                s.vblanks[0]==__atomic_load_n(&s.pendingVblank,
                    __ATOMIC_RELAXED)+extra) {
                // Cadence threshold tick: pending held one more
                // vblank before synthesis eligibility
                // (>stamp+extra; extra=3 only in stage123 seg1).
                ++s.wouldSoft;++s.segWouldSoft[seg];
            } else if(depth && (raw&1) &&
                s.vblanks[0]>__atomic_load_n(&s.pendingVblank,
                    __ATOMIC_RELAXED)+extra) {
                const uint32_t surf=io.read(0x7019C),
                    live=io.read(0x701AC);
                // Stage113: 106 latch gate removed (holdLatch
                // stayed 0 over two boots; SURF always already
                // latched at synthesis). Back to 101 immediate
                // synthesis; surf/live kept for classification.
                {
                s.lastSurf=surf;s.lastSurflive=live;
                s.lastPlaneCtl=io.read(0x70180);
                e.pipe|=1U<<3; // native flip completion, pipe0
                ++s.softCompletions;++s.flips[0];
                // Stage123 per-segment phase evidence.
                ++s.segDrains[seg];
                if(!(s.vblanks[0]&1))++s.segEven[seg];
                if(depth>s.segMaxDepth[seg])
                    s.segMaxDepth[seg]=uint32_t(depth);
                if(nowUs && s.phaseLastDrainUs &&
                   s.phaseLastDrainSeg==seg &&
                   nowUs>s.phaseLastDrainUs) {
                    const uint32_t dt=uint32_t(
                        nowUs-s.phaseLastDrainUs);
                    s.segIntervalSumUs[seg]+=dt;
                    if(!s.segIntervalMinUs[seg] ||
                       dt<s.segIntervalMinUs[seg])
                        s.segIntervalMinUs[seg]=dt;
                    if(dt>s.segIntervalMaxUs[seg])
                        s.segIntervalMaxUs[seg]=dt;
                }
                if(nowUs) {
                    s.phaseLastDrainUs=nowUs;
                    s.phaseLastDrainSeg=seg;
                }
                if(surf!=UINT32_MAX && surf==live)++s.softSurfLive;
                else ++s.softSurfStale;
                __atomic_sub_fetch(&s.pendingDepth,1,
                    __ATOMIC_RELAXED);
                // Refresh oldest stamp to vblanks-(extra-1):
                // next drain 2 vblanks later (~30/s) in every
                // segment; seg1 stamp=vblanks-2 keeps the
                // one-vblank phase shift at the same rate.
                __atomic_store_n(&s.pendingVblank,
                    s.vblanks[0]>=extra-1?
                        s.vblanks[0]-(extra-1):0,
                    __ATOMIC_RELAXED);
                }
            }
        }
        uint64_t rateEvents=(raw&1?1:0)+(raw&8?1:0);
        for(unsigned dsb=0;dsb<3;++dsb)if(raw&(1U<<(13+dsb))) {
            const auto reg=DSBInterrupt(p,dsb),value=io.read(reg),errors=value&0xE;
            if(value==UINT32_MAX) {++s.collectFailures;++s.softSkips;continue;}
            if(value&1) {++s.dsbCompletions[p];++rateEvents;}
            if(errors) {++s.dsbErrors[p];e.pipe|=1U<<(6+p);io.write(reg,(value&~0xF)|errors);}
            // Program status bit0 stays for the native completion handler,
            // which clears the real path's DSB busy flag and then W1C status.
        }
        // G14 rate observation: count flip/vblank/DSB-completion
        // events in a one-second window (nowUs==0 disables counting,
        // e.g. fixtures without a clock). Crossing the threshold
        // only records rateStormObserved; completion sources stay
        // enabled and keep being delivered and counted, so a storm
        // remains visible instead of becoming a silent hang.
        if(nowUs && rateEvents) {
            if(!s.rateWindowStartUs || nowUs<s.rateWindowStartUs ||
               nowUs-s.rateWindowStartUs>=RateWindowUs) {
                s.rateWindowStartUs=nowUs;
                s.rateCount[0]=s.rateCount[1]=s.rateCount[2]=0;
            }
            s.rateCount[p]+=rateEvents;
            if(s.rateCount[p]>RateThreshold)
                s.rateStormObserved|=1U<<p;
        }
        // G12 storm mask: sticky underrun/DSB-error sources can
        // re-raise on every Master re-enable below. Once a pipe's
        // cumulative error count reaches the threshold, mask only
        // those sources (IMR set, IER clear, DSB error enables
        // clear); vblank/flip and DSB program completion stay live.
        // Below the threshold this block never runs and collect is
        // byte-identical to the pre-G12 path. Master is still 0 and
        // the caller holds the IRQ lock here.
        if(!(s.stormMasked&(1U<<p)) &&
           s.underruns[p]+s.dsbErrors[p]>=StormThreshold) {
            s.stormMasked|=1U<<p;
            io.write(PipeIIR(p)-4,io.read(PipeIIR(p)-4)|StormBits);
            io.write(PipeIIR(p)+4,io.read(PipeIIR(p)+4)&~StormBits);
            for(unsigned dsb=0;dsb<3;++dsb) {
                const auto reg=DSBInterrupt(p,dsb);
                io.write(reg,(io.read(reg)&~0xF000FU)|dsbEnabledBits(s,p));
            }
        }
    }
    if(master&(1U<<23)) {
        const auto sde=io.read(0xC4008);s.lastPCH=sde;
        uint32_t pending=sde&io.read(0xC400C)&~io.read(0xC4004);
        if(sde==UINT32_MAX) {++s.collectFailures;++s.softSkips;pending=0;}
        else if(pending&~pchOwned(s)) { // Stage95: mask foreign PCH source.
            const uint32_t foreignBits=pending&~pchOwned(s);
            ++s.collectFailures;s.foreign|=foreignBits;
            s.foreignMasked|=foreignBits;++s.foreignMaskedCount;
            io.write(0xC4004,io.read(0xC4004)|foreignBits);
            io.write(0xC400C,io.read(0xC400C)&~foreignBits);
            pending&=pchOwned(s);}
        const auto ddi=io.read(DDIControl);s.lastDDI=ddi;
        if(ddi==UINT32_MAX) {++s.collectFailures;++s.softSkips;
            const auto owned=sde&pchOwned(s);if(owned && sde!=UINT32_MAX)io.write(0xC4008,owned);}
        else {
        uint32_t tc=0;bool tcBad=false;
        if(s.ports&0x78) {
            tc=io.read(TCControl);s.lastTC=tc;
            if(tc==UINT32_MAX){++s.collectFailures;++s.softSkips;tcBad=true;tc=0;}
            else {
            uint32_t status=0;for(unsigned p=0;p<4;++p)if(pending&(1U<<(24+p)))status|=tc&(3U<<(4*p));
            if(status)io.write(TCControl,(tc&~0x333333U)|status);
            }
        }
        e.hotplug=nativeHotplug(pending,ddi,tc);
        uint32_t status=0;for(unsigned p=0;p<3;++p)if(pending&(1U<<(16+p)))status|=ddi&(3U<<(4*p));
        if(status)io.write(DDIControl,(ddi&~0x3333U)|status);
        const auto owned=sde&pchOwned(s);if(owned)io.write(0xC4008,owned);
        (void)tcBad;}
    }
    if(master&(1U<<21)) {
        const auto status=io.read(HPDBank);
        uint32_t pending=status&io.read(HPDBank+4)&~io.read(HPDBank-4);
        if(status==UINT32_MAX) {++s.collectFailures;++s.softSkips;pending=0;}
        else if(pending&~northOwned(s)) { // Stage95: mask foreign north source.
            const uint32_t foreignBits=pending&~northOwned(s);
            ++s.collectFailures;s.foreign|=foreignBits;
            s.foreignMasked|=foreignBits;++s.foreignMaskedCount;
            io.write(HPDBank-4,io.read(HPDBank-4)|foreignBits);
            io.write(HPDBank+4,io.read(HPDBank+4)&~foreignBits);
            pending&=northOwned(s);}
        const auto ctl=io.read(NorthControl);
        if(ctl==UINT32_MAX){++s.collectFailures;++s.softSkips;
            const auto owned=status&northOwned(s);
            if(owned && status!=UINT32_MAX)io.write(HPDBank,owned);}
        else {
        e.aux=nativeDPAlt(pending,ctl);
        uint32_t ack=0;for(unsigned tc=0;tc<4;++tc)if(pending&(1U<<(16+tc)))ack|=ctl&(3U<<(4*tc));
        if(ack)io.write(NorthControl,(ctl&~0x333333U)|ack);
        const auto owned=status&northOwned(s);if(owned)io.write(HPDBank,owned);
        }
    }
    const uint32_t supported=(7U<<16)|(1U<<23)|(s.typeC?(1U<<21):0U)|Enable;
    if(master&~supported) { // Stage95: ignore unsupported master bits.
        ++s.collectFailures;++s.softSkips;s.foreign|=master&~supported;
        s.foreignMasked|=master&~supported;++s.foreignMaskedCount;}
    io.write(Master,Enable);e.status=Status::Complete;return e;
}
}
#endif
