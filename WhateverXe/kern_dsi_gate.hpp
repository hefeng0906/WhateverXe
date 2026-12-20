// G13 graded gate for the dual-link (transport==1) DSI adoption chain.
//
// accepted=true is the irreversible point: after it there is no 15MB
// fallback, and the G11/G12 login hangs left no evidence which donor
// stage waited. The gate therefore admits the chain one level at a
// time, selected by boolean boot flags -wex-dsi-gate0..gate6 (the
// semantics are "allow advancing to level N"; several flags take the
// minimum; no flag defaults to level 2). The gate is effective only
// for transport==1: single-link behavior is verbatim unchanged and
// records nothing.
//
// Levels are cumulative. An intercepted action records the receipt,
// returns benignly to its caller and sets the blocked flag; it never
// latches a fault. The single exception is the accepted veto below
// level 4, which deliberately poisons the donor cleanup hooks so the
// GOP surface and the 15MB desktop survive (see kern_xe.cpp).
//
//   L0  IRQ enable / adopt and everything below are intercepted
//       (replicates the G10 safe fallback).
//   L1  + IRQ enable, adopt, bindFixedMode.
//   L2  + latency mailbox, WM setup/plan, DBUF layout, clock
//       init/calculate recording. WM program, armUpdate flush, DBUF
//       writes, clock set and scanout org stay intercepted.
//   L3  + WM program, DBUF writes, armUpdate latch, CDCLK set,
//       scanout org. accepted is still vetoed, so backing/mode/flip
//       are unreachable.
//   L4  accepted may pass (SharedRegister/accelerator/engine follow);
//       setDisplayMode/flip/cursor/gamma are no-op successes that keep
//       the GOP surface (online=1, no backing probe, no org call).
//   L5  + backing probe/switch/publishMode/presentation;
//       flip/cursor/gamma org calls stay no-op.
//   L6  everything admitted: exactly the pre-G13 (G12) behavior.
//
// Receipt (WEXDSIGateReceipt, 16x uint64, root property, member
// storage so no stack frame grows):
//   [0]=1 version
//   [1]=configured level | dual<<8 | blockedFlag<<16
//   [2]=highest level entered  [3]=highest level completed
//   [4]=last blocked action    [5]=block count
//   [6]=last failure (action<<32 | code)
//   [7]=entered action bitmap  [8]=completed action bitmap
//   [9]=blocked action bitmap
//   [10]=pre-veto accepted condition bitmap (bit order mirrors the
//        WEXDSIAcceptedReceipt expression order)
//   [11]=pre-veto accepted | vetoed<<8 | final accepted<<16
//   [12]=gate flag bitmap (bit N = -wex-dsi-gateN present)
//   [13]=no-op success count (L4/L5 mode/flip/cursor/gamma)
//   [14]=last action entered
//   [15]=pre-veto accepted firstFail code
// Publication is first-change only per action (plus parse and the
// accepted snapshot): flip/cursor paths must never publish per call.
#ifndef KERN_DSI_GATE_HPP
#define KERN_DSI_GATE_HPP
#include <stdint.h>
namespace XELP { namespace DSI { namespace Gate {
enum Action : uint32_t {
    IrqEnable=1, Adopt=2, FixedMode=3,
    Latency=4, WMSetup=5, DBUFLayout=6, ClockRecord=7, Mailbox=17,
    WMProgram=8, ArmUpdate=9, DBUFWrite=10, ClockSet=11, Scanout=12,
    Accepted=13, ModeNoop=14,
    Backing=15,
    FlipOrg=16
};
constexpr uint32_t requiredLevel(Action action) {
    switch(action) {
        case IrqEnable: case Adopt: case FixedMode: return 1;
        case Latency: case WMSetup: case DBUFLayout:
        case ClockRecord: case Mailbox: return 2;
        case WMProgram: case ArmUpdate: case DBUFWrite:
        case ClockSet: case Scanout: return 3;
        case Accepted: case ModeNoop: return 4;
        case Backing: return 5;
        case FlipOrg: return 6;
    }
    return 6;
}
// present[N] = -wex-dsi-gateN was on the boot line. The minimum
// present level wins; no flag defaults to level 2.
constexpr uint32_t parseLevel(const bool present[7]) {
    for(uint32_t level=0;level<7;++level)if(present[level])return level;
    return 2;
}
constexpr uint64_t flagBitmap(const bool present[7]) {
    uint64_t bits=0;
    for(uint32_t level=0;level<7;++level)if(present[level])bits|=1ULL<<level;
    return bits;
}
constexpr bool allows(uint32_t configured,bool dual,Action action) {
    return !dual || configured>=requiredLevel(action);
}
inline void configure(uint64_t receipt[16],uint32_t configured,
                      const bool present[7]) {
    for(unsigned i=0;i<16;++i)receipt[i]=0;
    receipt[0]=1;receipt[1]=configured;receipt[12]=flagBitmap(present);
}
// Record an attempted action. Returns true when admitted. publish is
// set only when the receipt changed in a way worth a registry write
// (first entry/block per action, or a new highest level).
inline bool enter(uint64_t receipt[16],uint32_t configured,bool dual,
                  Action action,bool &blockedFlag,bool &publish) {
    publish=false;
    if(!dual)return true;
    receipt[1]=configured|(1ULL<<8)|(blockedFlag?1ULL<<16:0);
    const uint64_t bit=1ULL<<action;
    const uint32_t level=requiredLevel(action);
    if(configured<level) {
        blockedFlag=true;
        receipt[1]|=1ULL<<16;
        receipt[4]=action;++receipt[5];
        if(!(receipt[9]&bit)) {receipt[9]|=bit;publish=true;}
        return false;
    }
    receipt[14]=action;
    if(level>receipt[2]) {receipt[2]=level;publish=true;}
    if(!(receipt[7]&bit)) {receipt[7]|=bit;publish=true;}
    return true;
}
inline void complete(uint64_t receipt[16],bool dual,Action action,
                     bool &publish) {
    publish=false;
    if(!dual)return;
    const uint64_t bit=1ULL<<action;
    const uint32_t level=requiredLevel(action);
    if(level>receipt[3]) {receipt[3]=level;publish=true;}
    if(!(receipt[8]&bit)) {receipt[8]|=bit;publish=true;}
}
inline void fail(uint64_t receipt[16],bool dual,Action action,
                 uint64_t code,bool &publish) {
    publish=false;
    if(!dual)return;
    const uint64_t packed=(uint64_t(action)<<32)|(code&0xFFFFFFFFULL);
    if(receipt[6]!=packed) {receipt[6]=packed;publish=true;}
}
// Snapshot the accepted evaluation before any veto is applied, so a
// vetoed boot still proves whether the chain would have been
// accepted. conditionBitmap uses the accepted expression order.
inline void snapshotAccepted(uint64_t receipt[16],uint64_t conditionBitmap,
                             bool preAccepted,bool vetoed,
                             bool finalAccepted,uint64_t firstFail) {
    receipt[10]=conditionBitmap;
    receipt[11]=uint64_t(preAccepted)|(uint64_t(vetoed)<<8)|
        (uint64_t(finalAccepted)<<16);
    receipt[15]=firstFail;
}
inline void noop(uint64_t receipt[16],bool dual,bool &publish) {
    publish=false;
    if(!dual)return;
    if(!receipt[13])publish=true;
    ++receipt[13];
}
} } }
#endif
