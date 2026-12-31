// G13 graded gate for the dual-link (transport==1) DSI adoption chain,
// with the G14 safety corrections. See G14 design notes in the project
// record; the contract implemented here is:
//
//  * Effective level is hard-capped at L2 in G14: a configured level
//    above 2 executes exactly as L2 and the receipt records capped.
//    L3+ code paths stay in the tree but are unreachable until a later
//    split/unlock round, so a mis-assembled package or a stray boot
//    argument cannot enter a true-write level.
//  * Actions are classified Target (DSI pipe0/ddi0/port identity) or
//    Shared (controller-global: IRQ enable, latency mailbox, clock
//    record/calculate/set, donor mailbox, accepted veto). A Target
//    action for a non-target (peer) caller is admitted and records
//    nothing; the caller supplies the strict identity verdict. Shared
//    interceptions are explicit in the extended receipt
//    (sharedBlocked count/bitmap/last action).
//  * Receipt updates never publish. enter/complete/fail/noop only
//    mutate member receipt state and mark it dirty; publication is a
//    separate flush at known lock-free points (see kern_xe.cpp). The
//    admission decision never depends on lock or publish success.
//
// accepted=true is the irreversible point: after it there is no 15MB
// fallback. Levels are cumulative, selected by boolean boot flags
// -wex-dsi-gate0..gate9 ("allow advancing to level N"; several flags
// take the minimum; no flag defaults to level 2). The gate is
// effective only for transport==1: single-link behavior is verbatim
// unchanged and records nothing.
//
//   L0  IRQ enable / adopt and everything below are intercepted
//       (replicates the G10 safe fallback).
//   L1  + IRQ enable, adopt, bindFixedMode.
//   L2  + latency mailbox, WM setup/plan, DBUF layout, clock
//       init/calculate recording, scanout allocation. WM program,
//       armUpdate flush, DBUF writes, clock set and scanout setup
//       (backing switch) stay intercepted. G15 split allocation from
//       setup: G14 proved blocking allocation aborts donor start
//       before setupWorkLoop, so IRQ enable/adopt/heartbeat were
//       unreachable. Allocation is not side-effect free (native org,
//       binding publish, memory FB retain, admittedPipes); G10
//       walked it with a 15MB fallback, G15r re-proves that under
//       veto with the WEXDSIG15Trace stage/ownership receipt.
//   L3+ defined for the later unlock rounds; capped to L2 in G14.
//
// Receipt (WEXDSIGateReceipt, 16x uint64, member storage):
//   [0]=1 version
//   [1]=configured | dual<<8 | blockedFlag<<16 | effective<<24 |
//       capped<<32
//   [2]=highest level entered  [3]=highest level completed
//   [4]=last blocked action    [5]=block count
//   [6]=last failure (action<<32 | code)
//   [7]=entered action bitmap  [8]=completed action bitmap
//   [9]=blocked action bitmap
//   [10]=pre-veto accepted condition bitmap
//   [11]=pre-veto accepted | vetoed<<8 | final accepted<<16
//   [12]=gate flag bitmap (bit N = -wex-dsi-gateN present)
//   [13]=no-op success count (all kinds; typed counts in ext)
//   [14]=last action entered
//   [15]=pre-veto accepted firstFail code
//
// Extended receipt (WEXDSIGateReceipt2, 80x uint64, member storage;
// [8..49] are the evidence overlay and [50..71] the atomic counters,
// both assembled into staging only at flush time):
//   [0]=1 version
//   [1]=configured | effective<<8 | capped<<16 | dual<<24 |
//       blockedFlag<<32
//   [2]=sharedBlocked count   [3]=last shared-blocked action
//   [4]=sharedBlocked bitmap  [5]=shared entered bitmap
//   [6]=veto admittedPipes    [7]=veto peer-online pipe mask
//   [8]=heartbeat verdict (Heartbeat enum)  [9]=heartbeat dVblanks
//   [10]=dFlips [11]=dInterrupts [12]=dDsbCompletions
//   [13]=dFramecount [14]=windowUs
//   [15]=t0 0x6B034 [16]=t1 0x6B034 [17]=t0 0x48408 [18]=t1 0x48408
//   [19]=t0 PipeIIR0 | IER0<<32 [20]=t0 IMR0 | Master<<32
//   [21]=0x45270 [22]=0x4438C [23]=0x7027C [24]=0x7017C
//   [25]=evidence valid bits (bit0 heartbeat, bit1 regs, bit2 WM
//        shadow, bit3 veto IRQ snapshot; the enable IRQ snapshot
//        lives in WEXDSIIRQLive v2 words [51..58])
//   [26..37]=WM adopted canonical (G19: 4060): htotal, linetime,
//        status|allocation<<32, normal0 encoded, normal0 minimum,
//        transition encoded, transition minimum, sagv encoded,
//        sagv minimum, maxMinimum, allocation-maxMinimum (signed),
//        enabled-level mask
//   [38..49]=same for the shadow plan (G19: 2880, record only)
//   [50..57]=typed noop counts: cursorImage, cursorState, flip,
//        gamma, csc, planeGamma, gammaTable, mode
//   [58]=flipTxn entry [59]=flipTxn exit [60]=mode entry
//   [61]=mode exit [62]=flip org calls [63]=mode org calls
//   [64]=last flip result [65]=last mode result
//   [66]=last flip entry us [67]=last mode entry us
//   [68]=flip entry FB0 [69]=flip entry peer
//   [70]=mode entry FB0 [71]=mode entry peer
//   [72..79]=veto IRQ snapshot: IER0, IMR0, Master, GfxMaster,
//        DSB0/1/2 interrupt regs, admittedPipes|active<<32
#ifndef KERN_DSI_GATE_HPP
#define KERN_DSI_GATE_HPP
#include <stdint.h>
namespace XELP { namespace DSI { namespace Gate {
enum Action : uint32_t {
    IrqEnable=1, Adopt=2, FixedMode=3,
    Latency=4, WMSetup=5, DBUFLayout=6, ClockRecord=7, Mailbox=17,
    WMProgram=8, ArmUpdate=9, DBUFWrite=10, ClockSet=11, ScanoutSetup=12,
    Accepted=13, ModeNoop=14,
    Backing=15,
    FlipOrg=16, ScanoutAllocate=18
};
enum class Scope : uint32_t {Target,Shared};
// Shared actions act on controller-global state and cannot be
// attributed to one pipe; intercepting them is a deliberate global
// decision and is recorded as such. Everything else must prove the
// strict DSI target identity at the call site.
constexpr Scope scope(Action action) {
    switch(action) {
        case IrqEnable: case Latency: case ClockRecord:
        case Mailbox: case ClockSet: case Accepted:
            return Scope::Shared;
        default: return Scope::Target;
    }
}
constexpr uint32_t requiredLevel(Action action) {
    switch(action) {
        case IrqEnable: case Adopt: case FixedMode: return 1;
        case Latency: case WMSetup: case DBUFLayout:
        case ClockRecord: case Mailbox: case ScanoutAllocate: return 2;
        case WMProgram: case ArmUpdate: case DBUFWrite:
        case ClockSet: case ScanoutSetup: return 3;
        case Accepted: case ModeNoop: return 4;
        case Backing: return 5;
        case FlipOrg: return 6;
    }
    return 6;
}
// G14 hard cap: nothing above L2 executes, whatever was configured.
// Stage64a permit: configured exactly L4 (-wex-dsi-gate4) releases
// Accepted and its ModeNoop companion only. Stage65 permit:
// configured exactly L5 (-wex-dsi-gate5) releases Accepted plus the
// Backing+Mode true path (Backing and the DBUFWrite/WMProgram/
// ArmUpdate steps publishMode's setupDBUFPipe performs inside it);
// ModeNoop is NOT released at L5, so setDisplayMode runs for real.
// Stage66 permit: configured exactly L6 (-wex-dsi-gate6) releases
// the full L5 set plus FlipOrg only, so flipTransaction runs the
// org body; cursor/gamma/csc transactions stay no-op successes
// (their wrappers return before the FlipOrg check) and are a
// later rung. Stage67 permit: configured exactly L7
// (-wex-dsi-gate7) releases the full L6 set plus the VBL state
// sync in wrapDisplay13FBConfigureVBL (direct getLock=true calls
// also set/clear the native controller VBL state word bit0 at
// +0xE14+4*pipe, the word logFBState checks before flip; donor
// disassembly 2026-12-26: hwConfigureVBLInterrupt itself only
// writes the IER/IMR cache+registers, the state word is written
// only by hwSetInterruptForTransaction bit0 / AlwaysOn bit2 /
// hwSetInterruptState bit3, none of which had run before the
// first 66 flip). Stage68 permit: configured exactly L8
// (-wex-dsi-gate8) releases the full L7 set and adds record-only
// invoke/register/setInterruptState hooks (WEX68InvokeReceipt);
// no behavior change vs L7. Donor audit 2026-12-26:
// invokePrimaryFlip/VBL resolve getFBFromPipe(pipe) via the
// fPipeToFBMap global, then invokeInterruptHandler(service)
// calls each of 2 entries only when fn!=0 and enabled!=0;
// registerForInterruptType maps 'vbl '->controller+0xD8 and
// 0x70666974->controller+0x1E0 (stride 0x210 per FB index,
// enabled=1 at register); setInterruptState/hwSetInterruptState
// only accepts the VBL service handle. Stage69 permit: configured
// exactly L9 (-wex-dsi-gate9) releases the full L8 set and expands
// record-only evidence (register ring with type/fbIdx/result/ms/
// handler/target/caller, all-8-service snapshot, setInterruptState
// handle offsets, setDisplayMode branch ring); no behavior change
// vs L8. Audit 2026-12-26: 'pfit' registrant is in neither donor
// (family side), regOther=9 composition unknown, so 69 records
// before any registration-side fix. LevelCap stays 2, so
// ClockSet/ScanoutSetup
// remain intercepted exactly as at L2 at every permit;
// CDCLK/select() are untouched. gate3 configures no release.
constexpr uint32_t LevelCap=2;
constexpr bool acceptedReleased(uint32_t configured) {
    return configured==4 || configured==5 || configured==6 ||
        configured==7 || configured==8 || configured==9;
}
constexpr bool backingReleased(uint32_t configured) {
    return configured==5 || configured==6 || configured==7 ||
        configured==8 || configured==9;
}
constexpr bool flipReleased(uint32_t configured) {
    return configured==6 || configured==7 || configured==8 ||
        configured==9;
}
// Stage87: cursor org released at configured L9 only (panel lit
// at 86; cursor wrappers were noop since gate9, pointer absent).
// Earlier levels keep cursor held exactly as before.
constexpr bool cursorReleased(uint32_t configured) {
    return configured==9;
}
constexpr bool vblSyncReleased(uint32_t configured) {
    return configured==7 || configured==8 || configured==9;
}
constexpr bool permitAction(uint32_t configured,Action action) {
    if(configured==4)return action==Accepted || action==ModeNoop;
    if(configured==5)return action==Accepted || action==Backing ||
        action==DBUFWrite || action==WMProgram || action==ArmUpdate;
    if(configured==6 || configured==7 || configured==8 || configured==9)
        return action==Accepted || action==Backing ||
        action==DBUFWrite || action==WMProgram || action==ArmUpdate ||
        action==FlipOrg;
    return false;
}
constexpr uint32_t effectiveLevel(uint32_t configured) {
    return configured>LevelCap ? LevelCap : configured;
}
constexpr bool capped(uint32_t configured) {return configured>LevelCap;}
// present[N] = -wex-dsi-gateN was on the boot line. The minimum
// present level wins; no flag defaults to level 2.
constexpr uint32_t parseLevel(const bool present[10]) {
    for(uint32_t level=0;level<10;++level)if(present[level])return level;
    return 2;
}
constexpr uint64_t flagBitmap(const bool present[10]) {
    uint64_t bits=0;
    for(uint32_t level=0;level<10;++level)if(present[level])bits|=1ULL<<level;
    return bits;
}
// Admission for one caller. A Target action from a non-target caller
// (peer output, damaged/foreign identity) is always admitted: the
// gate must never intercept or record peer work.
constexpr bool allows(uint32_t configured,bool dual,Action action,
                      bool target=true) {
    if(!dual)return true;
    if(scope(action)==Scope::Target && !target)return true;
    if(permitAction(configured,action))
        return true;
    return effectiveLevel(configured)>=requiredLevel(action);
}
constexpr unsigned ReceiptWords=16,ExtWords=80;
inline void configure(uint64_t receipt[16],uint64_t ext[80],
                      uint32_t configured,const bool present[10]) {
    for(unsigned i=0;i<16;++i)receipt[i]=0;
    for(unsigned i=0;i<80;++i)ext[i]=0;
    receipt[0]=1;
    receipt[1]=configured|(uint64_t(effectiveLevel(configured))<<24)|
        (capped(configured)?1ULL<<32:0);
    receipt[12]=flagBitmap(present);
    ext[0]=1;
    ext[1]=configured|(uint64_t(effectiveLevel(configured))<<8)|
        (capped(configured)?1ULL<<16:0);
}
// Record an attempted action. Returns true when admitted. This only
// mutates member state; the caller marks the receipt dirty and a
// later flush at a known lock-free point publishes it. Peer Target
// actions and single-link calls record nothing at all.
inline bool enter(uint64_t receipt[16],uint64_t ext[80],
                  uint32_t configured,bool dual,Action action,
                  bool &blockedFlag,bool target=true) {
    if(!dual)return true;
    if(scope(action)==Scope::Target && !target)return true;
    const uint32_t effective=effectiveLevel(configured);
    receipt[1]=configured|(1ULL<<8)|(blockedFlag?1ULL<<16:0)|
        (uint64_t(effective)<<24)|(capped(configured)?1ULL<<32:0);
    ext[1]=configured|(uint64_t(effective)<<8)|
        (capped(configured)?1ULL<<16:0)|(1ULL<<24)|
        (blockedFlag?1ULL<<32:0);
    const uint64_t bit=1ULL<<action;
    const uint32_t level=requiredLevel(action);
    if(scope(action)==Scope::Shared)ext[5]|=bit;
    if(effective<level &&
       !permitAction(configured,action)) {
        blockedFlag=true;
        receipt[1]|=1ULL<<16;ext[1]|=1ULL<<32;
        receipt[4]=action;++receipt[5];receipt[9]|=bit;
        if(scope(action)==Scope::Shared) {
            ++ext[2];ext[3]=action;ext[4]|=bit;
        }
        return false;
    }
    receipt[14]=action;
    if(level>receipt[2])receipt[2]=level;
    receipt[7]|=bit;
    return true;
}
inline void complete(uint64_t receipt[16],bool dual,Action action,
                     bool target=true) {
    if(!dual)return;
    if(scope(action)==Scope::Target && !target)return;
    const uint32_t level=requiredLevel(action);
    if(level>receipt[3])receipt[3]=level;
    receipt[8]|=1ULL<<action;
}
inline void fail(uint64_t receipt[16],bool dual,Action action,
                 uint64_t code,bool target=true) {
    if(!dual)return;
    if(scope(action)==Scope::Target && !target)return;
    receipt[6]=(uint64_t(action)<<32)|(code&0xFFFFFFFFULL);
}
// Snapshot the accepted evaluation before any veto is applied, so a
// vetoed boot still proves whether the chain would have been
// accepted. admittedPipes/peerOnline record exactly what the veto
// poisons at controller scope.
inline void snapshotAccepted(uint64_t receipt[16],uint64_t ext[80],
                             uint64_t conditionBitmap,bool preAccepted,
                             bool vetoed,bool finalAccepted,
                             uint64_t firstFail,uint64_t admittedPipes=0,
                             uint64_t peerOnline=0) {
    receipt[10]=conditionBitmap;
    receipt[11]=uint64_t(preAccepted)|(uint64_t(vetoed)<<8)|
        (uint64_t(finalAccepted)<<16);
    receipt[15]=firstFail;
    ext[6]=admittedPipes;ext[7]=peerOnline;
}
// Saturating increment for hot-path counters: a wrapped counter would
// look like a fresh boot, a saturated one stays obviously large.
constexpr uint64_t CounterCap=1ULL<<62;
inline uint64_t saturatingInc(uint64_t value) {
    return value>=CounterCap ? CounterCap : value+1;
}
inline void noop(uint64_t receipt[16],bool dual) {
    if(!dual)return;
    receipt[13]=saturatingInc(receipt[13]);
}
// Typed noop kinds, in ext[50..57] order.
enum NoopKind : uint32_t {
    NoopCursorImage=0,NoopCursorState=1,NoopFlip=2,NoopGamma=3,
    NoopCsc=4,NoopPlaneGamma=5,NoopGammaTable=6,NoopMode=7
};
// Dirty/flush publication state machine. Updates only mark dirty;
// flush runs solely at known lock-free points. A contended flush
// (staging or receipt lock held elsewhere) abandons the attempt and
// keeps dirty set, so no update is ever lost or published twice from
// stale staging. Admission never consults this state.
struct Publisher {
    bool dirty {};
    void markDirty() {dirty=true;}
    // Returns true when the caller may copy staging and publish;
    // the caller then calls published() after setProperty, or
    // abandoned() if it could not complete. lockAvailable is the
    // caller's trylock result for both staging and receipt locks.
    bool beginFlush(bool lockAvailable) const {
        return dirty && lockAvailable;
    }
    void published() {dirty=false;}
    void abandoned() { /* dirty intentionally retained */ }
};
// Vblank heartbeat verdict for the enable->adopt window. G19
// extends the window to 1100ms (>1s, ~65 frames at 58.8Hz) so the
// frame rate is measured, not just presence: >=3 delivered
// vblanks proves pipe
// vblank reached the counting path (it does not by itself prove
// the panel TE source), 0 stops the level, 1-2 is ambiguous. Zero
// vblanks must be read with rawOr/collectFailures/ProcessIRQ/DE/
// ConfigureVBL deltas and t0/t1 masks in WEXDSIG15Trace; the frame
// counter is auxiliary evidence only.
constexpr uint32_t HeartbeatWindowMs=1100;
enum class Heartbeat : uint32_t {
    NotRun=0,Pass=1,Ambiguous=2,StopNoVblankFrameAdvances=3,
    StopNoVblankNoFrame=4,Skipped=5
};
constexpr Heartbeat heartbeatVerdict(uint64_t deltaVblanks,
                                     uint64_t deltaFramecount) {
    if(deltaVblanks>=3)return Heartbeat::Pass;
    if(deltaVblanks)return Heartbeat::Ambiguous;
    return deltaFramecount ? Heartbeat::StopNoVblankFrameAdvances
                           : Heartbeat::StopNoVblankNoFrame;
}
constexpr bool heartbeatStops(Heartbeat verdict) {
    return verdict==Heartbeat::StopNoVblankFrameAdvances ||
           verdict==Heartbeat::StopNoVblankNoFrame;
}

// G15r stage trace (WEXDSIG15Trace, 80x uint64, member storage).
// Allocate unlock attribution: lastStage converges a hard hang to
// one segment of allocate->IRQ->heartbeat->adopt->veto. mark only
// mutates member words; publication rides flushDSIGateReceipt at
// known lock-free points. Layout:
//   [0]=1 version
//   [1]=lastStage | lastSequence<<32
//   [2]=ownership bitmap  [3]=stage-seen bitmap
//   [4]=total marks (sequence source)
//   [5..36]=ring, 16 entries x2: stage|result<<32,
//           sequence|ownershipAfter<<32
//   [37]=dRawOr0 [38]=dCollectFailures [39]=dProcessIRQ
//   [40]=dProcessDE [41]=dConfigureVBLRequests
//   [42]=dConfigureVBLSuppressed
//   [43]=t1 IIR|IER<<32 [44]=t1 IMR|Master<<32
//   [45]=t0 IIR|IER<<32 [46]=t0 IMR|Master<<32
//   [47..58]=CDCLK after allocate, [59..70]=CDCLK after heartbeat:
//     +0 status|sampleStage<<32 +1 DSSM|PLL<<32 +2 Control|Squash<<32
//     +3 refIndex|refKHz<<32 +4 ratio|divider<<32 +5 cdclkKHz
//     +6 nativeHz +7 decimal|controlDecimal<<32
//     +8 pllEnable|pllLock<<8|squashUnsupported<<16|decimalMatch<<24
//     +9 maxKHz +10..11 reserved
//   [71]=native allocate result [72]=memory inspect status
//   [73]=IRQ enable result [74]=adopt result (0/1, ~0 unset)
//   [75]=veto conditions [76]=admittedPipes|peerOnline<<32
//   [77]=preAccepted|vetoed<<8|finalAccepted<<16
//   [78]=heartbeat verdict copy
//   [79]=valid bits: bit0 heartbeat ext, bit1 CDCLK alloc,
//        bit2 CDCLK heartbeat, bit3 veto
enum Stage : uint32_t {
    StageNone=0,StageA0=1,StageA1=2,StageA2=3,StageA3=4,
    StageW0=5,StageW1=6,StageI0=7,StageI1=8,StageH0=9,StageH1=10,
    StageD0=11,StageD1=12,StageV0=13,StageV1=14,StageS=15
};
enum Ownership : uint32_t {
    OwnNativeAllocReturned=1U<<0,OwnMemoryInspected=1U<<1,
    OwnPowerPathPublished=1U<<2,OwnMemoryFBRetained=1U<<3,
    OwnIRQAdmitted=1U<<4,OwnIRQEnabled=1U<<5,OwnBootAdopted=1U<<6
};
constexpr unsigned TraceWords=80,TraceRingEntries=16;
inline void traceInit(uint64_t trace[80]) {
    for(unsigned i=0;i<80;++i)trace[i]=0;
    trace[0]=1;trace[74]=~0ULL;
}
// Record one stage. Sequence is monotonic; ring wraps
// deterministically, lastStage/lastSequence and ownership/seen
// bitmaps always stay readable. Ownership only ever gains bits.
inline uint32_t traceMark(uint64_t trace[80],Stage stage,
                          uint32_t result,uint32_t ownershipAdd=0) {
    trace[0]=1;
    const uint32_t seq=uint32_t(trace[4])+1;
    trace[4]=seq;
    trace[2]|=ownershipAdd;
    trace[3]|=1ULL<<stage;
    trace[1]=uint64_t(stage)|(uint64_t(seq)<<32);
    const unsigned slot=(seq-1)%TraceRingEntries;
    trace[5+2*slot]=uint64_t(stage)|(uint64_t(result)<<32);
    trace[6+2*slot]=uint64_t(seq)|(trace[2]<<32);
    return seq;
}
inline void traceOwn(uint64_t trace[80],uint32_t ownershipAdd) {
    trace[0]=1;trace[2]|=ownershipAdd;
}

// G16 pre-veto WM observation (WEXDSIG16WMReceipt, 64x uint64).
// Donor order runs WM setup after accepted, so at L2 the veto made
// both WM plans unsampled (G15r all-zero groups were missing data,
// not plan failure). Before the veto poisons state, one read-only
// evaluation records the real plane/DDB/latency inputs, both plans
// (G19 canonical 4060/82, shadow 2880/58) and primary-only
// clockFits at
// the freshly read CDCLK. It never writes a register, a plane WM
// field or pipe WM state, never calls donor org, and its result
// cannot change the veto. Layout (decoder: decode_diag_g16.py):
//   [0]=1 version
//   [1]=outcome | reason<<8 | allocSource<<16 | bit2Before<<24 |
//       bit2After<<32 | effective<<40 | configured<<48
//   [2]=prerequisite bitmap  [3]=binding status/pipe/ddi/plane/slot
//   [4]=identity bitmap      [5]=wells|powered/engine/dbuf/joined
//   [6]=width|height<<32     [7]=planeCtl|hwPlaneCtl<<32
//   [8]=rawHtotal|ipcRaw<<32 [9]=ipc/rgb/yTiled/dualWM
//   [10]=pendingRaw|pendingStart<<32
//   [11]=pendingEnd|cursorStart<<16|cursorEnd<<32|consumers<<48
//   [12]=tracked primary/cursor ranges (16-bit fields)
//   [13]=trackedPendingRaw|hwPrimaryRaw<<32
//   [14]=hwCursorRaw|allocStart<<32  [15]=allocation|allocEnd<<32
//   [16]=pixelHz  [17]=canonical htotal|linetime<<32
//   [18]=shadow htotal|linetime<<32
//   [19]=canonical status|shadow status<<32
//   [20]=canonical allocation|shadow allocation<<32
//   [21]=fits bitmap (bare, canonical, shadow, clockComplete,
//        canonicalComplete, shadowComplete, fitsValid)
//   [22]=latency status|sagvUs<<32  [23]=latency us[0..5] bytes
//   [24]=latency raw0|raw1<<32
//   [25]=dbuf requested|powered<<32
//   [26]=dbuf consumers|owned<<32|selected<<48|updating<<56
//   [27]=0x4438C|0x45270<<32
//   [28]=clock status/refIndex/ratio/divider|refKHz<<32
//   [29]=cdclkKHz|maxKHz<<32  [30]=nativeHz  [31]=nativeMaxHz
//   [32]=DSSM|PLL<<32  [33]=Control|Squash<<32
//   [34..37]=canonical normal0/transition/sagv enc|minimum<<32,
//            maxMinimum|margin<<32 (signed)
//   [38..41]=same for shadow  [42]=enabled masks
//   [43]=plane size raw  [44]=fb index|logical surface<<32
//   [45]=dbuf initialRequests|hwLinetime<<32
//   [46]=fault bitmap  [47]=hooks/bridge/engine state bits
//   [48]=clock decimal|controlDecimal<<32  [49..63]=reserved
enum G16Outcome : uint32_t {
    G16Unavailable=0,G16Evaluated=1,G16EvaluatedClockUnavailable=2
};
enum G16Reason : uint32_t {
    G16None=0,G16NotDualL2=1,G16Controller=2,G16Framebuffer=3,
    G16BoundPipe=4,G16SinglePath=5,G16Binding=6,G16PlanePort=7,
    G16PipeBusy=8,G16Hooks=9,G16Engine=10,G16DBUF=11,G16Fault=12,
    G16Latency=13,G16Map=14,G16Power=15,G16RGBControl=16,
    G16Allocation=17,G16DualWMIdentity=18,G16LockObject=19,
    G16ClockUnavailable=20
};
enum G16AllocSource : uint32_t {
    G16AllocNone=0,G16AllocPending=1,G16AllocTracked=2,
    G16AllocHardware=3
};
// Allocation input selection. Each source is 0=empty/unfilled,
// 1=valid, 2=present but malformed. Donor WM setup consumes the
// plane pending DDB, so a valid pending range wins. Fallback to
// the tracked primary, then the hardware register, only when the
// higher source is empty (pre-veto the donor DBUF write path may
// never have filled pending); a malformed present source is a
// missing-sample reason, never silently replaced. The receipt
// records all three sources plus the chosen one.
constexpr uint32_t g16AllocSource(uint32_t pending,uint32_t tracked,
                                  uint32_t hardware) {
    if(pending==1)return G16AllocPending;
    if(pending==2)return G16AllocNone;
    if(tracked==1)return G16AllocTracked;
    if(tracked==2)return G16AllocNone;
    if(hardware==1)return G16AllocHardware;
    return G16AllocNone;
}
constexpr unsigned G16Words=64;

// G17 read-only hardware WM/latch verification
// (WEXDSIG17WMHardwareReceipt, 80x uint64). Same one-shot
// pre-veto capture as G16 (same identity proof and lock order);
// additionally reads the real primary/cursor WM registers and
// compares them against both encoded plans, evaluates fits at
// the current CDCLK and at the next table tier, and inventories
// the active-clock certificates still missing (program, latch,
// watermarkClockHz, pending work, live surface). It writes no
// register, fills no program/latch state, and cannot change the
// veto. A full hardware match is inherited-state evidence only.
// Layout (decoder: decode_diag_g17.py):
//   [0]=1 version
//   [1]=verdict | g16Reason<<8 | effective<<16 |
//       configured<<24 | sampled<<32 | powered<<40
//   [2]=prerequisite bitmap  [3]=identity bitmap
//   [4]=binding status/pipe/ddi/plane/slot
//   [5]=wells|powered/engine/dbuf/joined (as G16 [5])
//   [6]=width|height<<32     [7]=planeCtl|hwPlaneCtl<<32
//   [8]=rawHtotal|ipcRaw<<32 [9]=pixelHz
//   [10]=currentNativeHz     [11]=targetNativeHz
//   [12]=currentCdclkKHz|targetCdclkKHz<<32
//   [13]=refKHz | ratio<<32 | divider<<40 | targetRatio<<48 |
//        targetDivider<<56
//   [14]=fits bitmap (cur bare/can/shadow, target bare/can/
//        shadow, fitsValid, targetValid)
//   [15]=canonical htotal|linetime<<32
//   [16]=shadow htotal|linetime<<32
//   [17]=canonical status|shadow status<<32
//   [18]=canonical matchMask|shadow matchMask<<32
//   [19]=canonical mismatchMask|shadow mismatchMask<<32
//   [20]=canonical firstMismatch index|register<<32
//   [21]=canonical first expected|observed<<32
//   [22]=shadow firstMismatch index|register<<32
//   [23]=shadow first expected|observed<<32
//   [24..28]=hardware primary WM regs paired (normal0..5,
//        transition, sagv, sagvTransition, linetime)
//   [29..33]=hardware cursor WM regs paired (same order,
//        linetime slot repeats pipe linetime)
//   [34]=hwLinetime|0x4438C<<32
//   [35]=hwPrimaryDDB raw|hwCursorDDB raw<<32
//   [36]=plane size reg| cursor control<<32
//   [37]=programmed surface|live surface<<32
//   [38]=framecount|pipe control reg<<32
//   [39]=DSB0 control|DSB1 control<<32
//   [40]=DSB2 control|other plane1 control<<32
//   [41]=wmProgram[0] status|writes<<8|readbacks<<16|
//        lastReg<<32
//   [42]=wmProgram[0] expected|observed<<32
//   [43]=wmProgram[1] status|writes<<8|readbacks<<16|
//        lastReg<<32
//   [44]=wmProgram[1] expected|observed<<32
//   [45]=wmLatch status|check<<32  [46]=wmLatch clockHz
//   [47]=watermarkClockHz
//   [48]=wmPending|programming<<8|committing<<16|
//        destroying<<24|wm0Only0<<32|wm0Only1<<40
//   [49]=dbuf updating|faulted<<8|begun<<16|joined<<24|
//        consumers<<32|owned<<48
//   [50]=active-clock gap bitmap (G17Gap bits)
//   [51]=fault bitmap (as G16 [46])
//   [52]=latency status|sagvUs<<32
//   [53]=allocation start|end<<32
//   [54..58]=canonical expected WM paired (as [24..28])
//   [59..63]=shadow expected WM paired
//   [64..79]=reserved
enum G17Verdict : uint32_t {
    G17NotReady=0,G17Power=1,G17Identity=2,
    G17HardwareMismatch=3,G17MissingProgram=4,
    G17MissingLatch=5,G17ClockDoesNotFit=6,
    G17ReadyForLaterReview=7,G17ClockUnavailable=8
};
enum G17Gap : uint32_t {
    G17GapProgram=1U<<0,G17GapLatch=1U<<1,
    G17GapWatermarkClock=1U<<2,G17GapWMPending=1U<<3,
    G17GapWMBusy=1U<<4,G17GapDBUF=1U<<5,
    G17GapLiveSurface=1U<<6,G17GapTargetClock=1U<<7,
    G17GapTargetFits=1U<<8,G17GapHardwareMatch=1U<<9
};
// Verdict precedence for a sampled capture: hardware match
// first (neither plan matching ends the inheritance question),
// then target-clock availability/fits, then the program and
// latch certificates. ReadyForLaterReview only means the
// read-only evidence is complete enough to design a later
// single-variable experiment; it never authorizes a clock write.
constexpr uint32_t g17Verdict(bool sampled,bool hardwareMatch,
        bool targetValid,bool targetFits,bool programComplete,
        bool latchComplete,bool watermarkClockCurrent) {
    if(!sampled)return G17NotReady;
    if(!hardwareMatch)return G17HardwareMismatch;
    if(!targetValid)return G17ClockUnavailable;
    if(!targetFits)return G17ClockDoesNotFit;
    if(!programComplete)return G17MissingProgram;
    if(!latchComplete || !watermarkClockCurrent)
        return G17MissingLatch;
    return G17ReadyForLaterReview;
}
constexpr unsigned G17Words=80;

// G19 read-only latch dry run (WEXDSIG18LatchDryRunReceipt v2,
// 96x uint64; property name kept so diag collection is unchanged).
// G18a/stage58 proved on hardware: 4060/82 enabled-only match
// complete, latch fail order ProgramComplete -> ClockFits ->
// Linetime -> WMRegisters -> FrameAdvance, wm0Only=0. G19 is the
// zero-write merge: canonical switches to 4060/82 (2880/58
// shadow), FrameAdvance waits for the frame counter to change
// (bounded, reads only), ClockFits uses the inherited-clock rule
// (CDCLK readback == firmware snapshot and underruns==0, donor
// formula result recorded separately), the receipt adds the
// ipcUsed=ipcRaw WM0 plan value, and the heartbeat window is
// 1100ms. Expected latch fail: ProgramComplete only. Zero
// register writes, no arm/flush, no CDCLK raise, no select()
// change, no program/latch state filled, L2 veto unchanged.
// Check order mirrors adlnVerifyWMLatch then latch():
//   0 IdentityPath      binding Complete, pipe0/ddi0
//   1 ScalerObject      scaler size, fb+0x4A48, path+0x35F0
//   2 PipeControl       transcoder conf enable pair
//   3 ProgramComplete   wmProgram[0] Complete (cursor inactive)
//   4 DDBRawValid       tracked primary/cursor raw encodable
//   5 ClockFits         donor fits OR inherited clock (G19)
//   6 PlanComplete      canonical Complete, normal0+sagv enabled
//   7 PoweredWells      pipe0 bank powered
//   8 TimingGeometry    ht/vt vs per-link register total 1440
//   9 Controls          pipe/plane/cursor control words
//  10 OtherPlanesOff    plane2..5 enable bits clear
//  11 DSBIdle           DSB0..2 enable/trigger bits clear
//  12 ClockStable       fresh CDCLK read equals snapshot
//  13 TimingStable      ht/vt reread equal
//  14 Linetime          0x45270 vs canonical linetime
//  15 PlaneSize         0x70190 vs width/height
//  16 PrimaryDDB        hardware raw vs tracked expectation
//  17 CursorDDB         hardware raw vs tracked expectation
//  18 IPCRegister       0x45004 vs snapshot raw
//  19 PrimarySurface    SURF vs wmSurface[0]
//  20 WMRegisters       enabled-only match complete (G19;
//                        full verifyWM mismatch in [26..29])
//  21 FrameAdvance      framecount change within bounded wait
//  22 LiveSurface       live surface vs wmSurface[0]
// Layout (decoder: decode_diag_g18.py):
//   [0]=2 version (G19; v1 was G18a canonical 2880/58)
//   [1]=verdict | g16Reason<<8 | effective<<16 |
//       configured<<24 | sampled<<32 | powered<<40
//   [2]=prerequisite bitmap  [3]=identity bitmap
//   [4]=binding status/pipe/ddi/plane/slot
//   [5]=wells|poweredMask<<32 (bit per pipe bank powered)
//   [6]=check pass bitmap    [7]=check fail bitmap
//   [8]=firstFail index|register<<32
//   [9]=firstFail expected|observed<<32
//   [10]=shadow subset: fits|linetime<<1|wm<<2|
//        wmFirstIndex<<8|wmMismatchMask<<16
//   [11]=controller wm0Only byte|pipe wm0Only[0]<<8|
//        pipe wm0Only[1]<<16|stored plan status<<24|
//        stored plan htotal<<32
//   [12]=scaler class size|fb+0x4A48 byte<<32|
//        path+0x35F0<<40 (low 24 bits)
//   [13]=timing register|ht<<32   [14]=vt|pipe conf<<32
//   [15]=frameBefore|frameAfter<<32
//   [16]=nativeHz snapshot   [17]=pixelHz
//   [18]=primaryDDB expected|hardware<<32
//   [19]=cursorDDB expected|hardware<<32
//   [20]=surface expected|hardware SURF<<32
//   [21]=live surface|ipcRaw<<32
//   [22]=planeCtl|cursorCtl<<32
//   [23]=planeSizeReg|hwLinetime<<32|canonicalLinetime<<48
//   [24]=DSB0|DSB1<<32  [25]=DSB2|otherPlaneEnableMask<<32
//   [26]=canonical WM firstMismatch index|register<<32
//   [27]=canonical WM first expected|observed<<32
//   [28]=shadow WM firstMismatch index|register<<32
//   [29]=shadow WM first expected|observed<<32
//   [30]=0x45008|0x44FE8<<32  [31]=0x44300|0x44304<<32
//   [32]=0x45004|0x4438C<<32  [33]=fault bitmap
//   [34..57]=pipe0 plane2..5, 6 words each: ctl|ddbRaw<<32,
//        then WM regs paired (normal0..5, transition, sagv,
//        sagvTransition; 9 values in 5 words, last high half 0)
//   [58..73]=pipes B/C, 8 words each: powered|conf<<32,
//        planeCtl|cursorCtl<<32, primaryDDB|cursorDDB<<32,
//        wmNormal0|wmSagv<<32, linetime|framecount<<32,
//        otherPlaneEnableMask|plane2Ctl<<32, plane3Ctl|
//        plane4Ctl<<32, plane5Ctl|0<<32
//   [74]=canonical enabled-only match|mismatch<<32
//   [75]=shadow enabled-only match|mismatch<<32
//   [76]=hw enabledMask|canonical enabledComplete<<32|
//        shadow enabledComplete<<40
//   [77]=blocksPerLine|latency0<<16|ipcRaw<<32|
//        controllerIPC<<40|ipcUsed<<48
//   [78]=hw normal0 blocks|canonical blocks<<16|
//        shadow blocks<<32
//   [79]=shadow subset fits|linetime<<1|enabledMatch<<2|
//        fullWMMatch<<3
//   [80]=G19 flags: donorCanonicalFits|inheritedClock<<1|
//        clockFitsPass<<2|firmwareSnapshotValid<<3|
//        underrunZero<<4|frameWaited<<5|frameWaitTimeout<<6|
//        ipcRawPlanComplete<<7|ipcRawWM0MatchesHw<<8
//   [81]=firmware snapshot nativeHz (trace slot0, after allocate)
//   [82]=pipe0 underruns at capture (UINT64_MAX if unavailable)
//   [83]=frame wait us|wait budget us<<32
//   [84]=ipcRaw-plan normal0 encoded|lines<<32
//   [85]=ipcRaw-plan status|normal0 minimum<<32
//   [86]=ipcRaw-plan sagv encoded|transition encoded<<32
//   [87]=canonical htotal|shadow htotal<<32
//   [88..95]=reserved
enum G18Verdict : uint32_t {
    G18NotReady=0,G18Power=1,G18Identity=2,G18DryRunSampled=3
};
constexpr unsigned G18CheckCount=23;
constexpr uint32_t g18FirstFail(uint32_t passMask) {
    for(unsigned i=0;i<G18CheckCount;++i)
        if(!(passMask&(1U<<i)))return i;
    return UINT32_MAX;
}
constexpr unsigned G18Words=96;
// G19 FrameAdvance bounded wait: ~3 frames at 58.8Hz.
constexpr uint32_t FrameAdvanceWaitBudgetUs=50000;

// G20/stage60 first true write (WEXDSIG20WritebackReceipt,
// 352x uint64; 320 through stage60c, +32 in stage60d). Pre-veto identity writeback rounds (see
// Display13WM::Writeback): round 1 rewrites enabled WM0/SAGV
// with their originals, round 2 marks the disabled 0x70254
// level, round 3 restores it; each round queues one
// {0x7019C,surface,0x13} packet and arms once inside a
// WriteRegister32 interception window that drops and records
// every non-allowed write on any thread (stage60c). L2 veto,
// Accepted and CDCLK are untouched; no program/latch state is
// filled. Layout (decoder: decode_diag_g20.py):
//   [0]=1 version
//   [1]=verdict | reason<<8 | effective<<16 | configured<<24 |
//       roundsAttempted<<32 | roundsPassed<<40 |
//       markerWritten<<48 | markerVisible<<56
//   [2]=T0 pass mask (Display13WM::Writeback::T0Check bits)
//   [3]=T0 first missing check index (UINT32_MAX if none) |
//       identity/prereq bitmap<<32
//   [4]=ledger baseline segment A (0x40000..0x4FFFF writes)
//   [5]=ledger baseline segment B (0x70000..0x7FFFF writes)
//   [6]=ledger final A   [7]=ledger final B
//   [8]=queueCountT0 | fb+0x4A48<<32 | controller+0x1B4C<<40 |
//       controller+0x1B0B<<48 | fastPathCovered<<56 (0: the
//       FastWriteRegister32 path is not intercepted; snapshot
//       diff is its fallback evidence)
//   [9]=surface | WM0 original<<32
//   [10]=SAGV original | marker-level original<<32
//   [11]=marker value | wells T0<<32
//   [12]=pipe0 underruns T0 (UINT64_MAX if unavailable)
//   [13]=pipe0 underruns final
//   [14]=fault bitmap before | after<<32 (bridge/clock/memory/
//        watermark/dbuf, as G16 [46])
//   [15]=binding status/pipe/ddi/plane/slot (as G16 [3])
//   [16..111]=trigger queue 64 slots at T0, each slot
//        {reg,value,dirty} packed two uint32 per word
//        (96 words; slot i at [16+3*i/2] low/high halves)
//   [112..138]=T0 snapshot: 54 registers packed pairs in
//        Display13WM::Writeback::SnapshotRegisters order
//   [139]=T0 framecount | queueCount<<32
//   rounds at [140+56*round .. +55], round 0/1/2 =
//   identity/marker/restore:
//     [+0]=round | pass<<8 | failMask<<16 (RoundFail bits) |
//          attempted<<48 | restoredAttempt<<56
//     [+1]=queueBefore | queueAfterArm<<32
//     [+2]=frameBefore | frameT1 (queue drained)<<32
//     [+3]=frameT2 | frameAdvance<<32
//     [+4]=waitUs | timeout<<32
//     [+5]=ledgerDeltaA | ledgerDeltaB<<32 (arm window)
//     [+6]=windowAllowed | windowBlocked<<32
//     [+7]=diffMask T1 vs T0   [+8]=diffMask T2 vs T0
//     [+9]=WM write readback0 | readback1<<32 (pre-arm;
//          round0: WM0/SAGV, round1/2: marker level / 0)
//     [+10]=marker level at T2 | surface at T2<<32
//     [+11]=PipeIIR raw T1 | raw T2<<32
//     [+12..27]=arm window records, 8 x {reg|value<<32,
//          callerOffset|blocked<<32}; callerOffset is donor-
//          image-relative when inside the donor, else raw low32
//     [+28..54]=T2 snapshot packed pairs (as T0)
//     [+55]=T2 framecount | queueCount<<32
//   [308]=T0 sub-diagnostic bits (writer/surface/plane)
//   [309]=T0 attempt masks, 16 bits each (stage60b retry)
//   [310]=T0 attempts
//   [311..313]=stage60c arm permit per round: issued |
//       consumed<<8 | nativeBypassed<<16 |
//       rejectMask<<32 (1=no-fault/identity, 2=queue recheck)
//   [314]=permits issued total (cap 3); [315..319]=reserved
//   [320+8*round]=stage60d PCODE intercepted count |
//       data-value count<<32; [+1..+4]=first 8 DATA input
//       values packed pairs (cross-round comparison);
//       [+5..+7]=reserved. PCODE writes are dropped, never
//       delivered; see Display13WM::Writeback::pcodeShape.
enum G20Verdict : uint32_t {
    G20NotRun=0,G20IdentityFailed=1,G20T0Failed=2,
    G20Round1Failed=3,G20Round2FailedRestored=4,
    G20Round2FailedRestoreFailed=5,G20Round3Failed=6,
    G20Complete=7,G20Round2FailedNoMarker=8
};
enum G20Reason : uint32_t {
    G20None=0,G20NotDualL2=1,G20Controller=2,G20Framebuffer=3,
    G20BoundPipe=4,G20SinglePath=5,G20Binding=6,G20StrictTarget=7,
    G20LockObject=8,G20T0=9,G20Round=10
};
constexpr unsigned G20Words=352;
constexpr unsigned G20QueueWords=96;
constexpr unsigned G20SnapshotWords=27;
constexpr unsigned G20RoundWords=56;
constexpr unsigned G20RoundBase=140;
static_assert(G20RoundBase+3*G20RoundWords<=G20Words,
    "G20 receipt layout overflow");
// G21/stage61b WM program + donor latch + restore
// (WEXDSIG21WMProgramReceipt, 352x uint64). Pre-veto, L2 cap
// unchanged: the canonical plan is programmed as a full
// 9-register set through adlnWMEnable inside one interception
// window (allowed list IPC?+WM9+trigger, PCODE intercepted),
// armed once under the single-use permit so the donor latch
// verifies for real, observed ~1.1s, then restored (inherited
// 9 + IPC + trigger, second permit arm tolerating this
// experiment's own watermarkFaulted) with a full primary +
// secondary snapshot diff. G20 rounds do not run this round;
// its receipt is absent. Layout (decoder decode_diag_g21.py):
//   [0]=1 version
//   [1]=verdict | reason<<8 | effective<<16 | configured<<24 |
//       programAttempted<<32 | restoreAttempted<<40
//   [2]=T0 mask (G21T0Check bits)  [3]=firstMissing |
//       identity bitmap<<32
//   [4..7]=ledger baseline A/B, final A/B
//   [8]=queueT0 | fbByte<<32 | controllerIPC<<40 |
//       wm0Only<<48 | fastPathCovered<<56 (0, as G20)
//   [9]=surface | IPC original<<32
//   [10]=wells | poweredMask<<32
//   [11]=underruns before  [12]=underruns final
//   [13]=fault bitmap before | after program<<32
//   [14]=fault bitmap final
//   [15]=binding status/pipe/ddi/plane/slot (as G16 [3])
//   [16..20]=inherited WM 9 packed pairs (program order)
//   [21..25]=canonical expected WM 9 packed pairs
//   [26]=plan status | width<<32  [27]=height | htotal<<32
//   [28]=pixelHz  [29]=allocation | planeCtl<<32
//   [30]=program status | writes<<8 | readbacks<<16 |
//       queued<<24 | queueAfter<<32
//   [31]=program lastReg | expected<<32
//   [32]=program observed | surface<<32
//   [33]=latch status | check<<8 | clockDonor<<16 |
//       clockInherited<<24 | clockPass<<32
//   [34]=latch frameBefore | frameAfter<<32
//   [35]=latch waitUs | budgetUs<<32
//   [36]=latch lastReg | expected<<32
//   [37]=latch observed | pipeControl<<32
//   [38]=latch planeControl | cursorControl<<32
//   [39]=latch clockHz
//   [40]=observe frameDelta | underrunDelta<<32
//   [41]=observe waitUs | PipeIIR before<<32
//   [42]=observe PipeIIR after | frameAfter<<32
//   [43]=program window allowed | blocked<<32
//   [44]=program PCODE blocked | dataCount<<32
//   [45..48]=program PCODE DATA values (8 packed)
//   [49]=restore window allowed | blocked<<32
//   [50]=restore PCODE blocked | dataCount<<32
//   [51..54]=restore PCODE DATA values
//   [55]=program ledger delta A | B<<32
//   [56]=restore ledger delta A | B<<32
//   [57]=program permits: programIssued | programConsumed<<8 |
//       armIssued<<16 | armConsumed<<24 | rejectMask<<32
//   [58]=restore permits (same packing; program fields 0)
//   [59]=queue before program | after program<<32
//   [60]=queue before restore | after restore<<32
//   [61]=primary diff after program vs T0
//   [62]=primary diff after restore vs T0
//   [63..64]=secondary diff after program (84-bit mask)
//   [65..66]=secondary diff after restore
//   [67]=retire precheck: wanted | consumers<<8 |
//       unretired<<16 | initialRequests<<24 | owned<<32 |
//       requested<<40 | dbufPowered<<48
//   [68]=slice Request bits before | after<<32
//   [69]=plane pending DDB original | tracked raw<<32
//   [70]=wmPending before | afterProgram<<8 | final<<16 |
//       wmProgramming<<24 | wmCommitting<<32
//   [71]=watermarkClockHz after program
//   [72]=watermarkClockHz final
//   [73]=T0 sub-diagnostic bits (as G20 [308] + G21 bits)
//   [74]=T0 attempt masks  [75]=T0 attempts
//   [76]=restore readback mask (WM9+IPC bits)
//   [77]=program window list count | restore count<<32
//   [78]=observe IRQ vblank delta (UINT64_MAX unavailable)
//   [79]=reserved
//   [80..106]=T0 primary snapshot (54 regs packed pairs)
//   [107..133]=after-program primary snapshot
//   [134..160]=after-restore primary snapshot
//   [161..202]=T0 secondary snapshot (84 packed pairs)
//   [203..244]=after-program secondary snapshot
//   [245..286]=after-restore secondary snapshot
//   [287..318]=program window records 16x {reg|value<<32,
//       callerOffset|blocked<<32} (blocked 0 allow,1 block,
//       2 PCODE-intercepted)
//   [319..350]=restore window records (same)
//   [351]=reserved
enum G21Verdict : uint32_t {
    G21NotRun=0,G21IdentityFailed=1,G21T0Failed=2,
    G21ProgramFailedRestored=3,G21ProgramFailedRestoreFailed=4,
    G21ObserveFailedRestored=5,G21ObserveFailedRestoreFailed=6,
    G21RestoreFailed=7,G21Complete=8
};
enum G21Reason : uint32_t {
    G21None=0,G21NotDualL2=1,G21Controller=2,G21Framebuffer=3,
    G21BoundPipe=4,G21SinglePath=5,G21Binding=6,G21StrictTarget=7,
    G21LockObject=8,G21T0=9,G21Program=10,G21Latch=11,
    G21Observe=12,G21Restore=13,G21Window=14
};
// T0 bits 0..15 mirror Display13WM::Writeback::T0Check;
// 16..23 are the 61b additions. All evaluated, none hidden.
enum G21T0Check : uint32_t {
    G21T0PlanInputs=1U<<16,G21T0RetireZeroWrite=1U<<17,
    G21T0Secondary=1U<<18,G21T0PlaneObject=1U<<19,
    G21T0Latency=1U<<20,G21T0Allocation=1U<<21,
    G21T0Canonical=1U<<22,G21T0LatchInputs=1U<<23
};
constexpr uint32_t G21T0RequiredMask=(1U<<24)-1;
constexpr unsigned G21Words=352;
constexpr unsigned G21SnapshotBase=80;
constexpr unsigned G21SecondaryBase=161;
constexpr unsigned G21WindowBase=287;
static_assert(G21WindowBase+64<=G21Words,
    "G21 receipt layout overflow");
// G22/stage62 DBUF layout true write + WM reprogram + latch +
// restore (WEXDSIG22DBUFReceipt, 432x uint64). Pre-veto, L2
// cap unchanged: primary DDB [0,2048)->[40,2048) through the
// donor org (wait=false) and cursor DDB empty->[0,40) through
// the cursor wrap, each under its own single-use DBUFWrite
// permit, then adlnWMEnable reprograms WM at allocation 2008
// and arms under the 61b permits so the donor latch verifies
// the new DDB pair (61a inherited ClockFits). The intermediate
// state (new DDB + old WM allocation 2048) is never armed or
// frame-waited. Cursor WM is not programmed (cursor inactive,
// 40 blocks are a reservation only). Restore writes the
// inherited DDB pair directly (cursor cleared first, then
// primary, no arm/frame wait between: the owner path's overlap
// check cannot restore [0,2048) over the cursor reservation),
// then inherited WM 9 + IPC + trigger + permit arm, with the
// full primary + secondary diff identical to T0. G21 does not
// run this round; its receipt is absent. Layout (decoder
// decode_diag_g22.py): header [0..95] mirrors G21 [0..79]
// (same field meanings; [29] allocation is the new 2008,
// [76] restore readback bits are cursorDDB|primaryDDB<<1|
// WM9<<2|IPC<<11, [77] list counts are 13/13 expected) plus:
//   [79]=DBUF permits issued | consumed<<8 |
//       primaryConsumed<<16 | cursorConsumed<<24 |
//       rejectMask<<32 (8=primary,16=cursor)
//   [80]=inherited DDB primary | cursor<<32
//   [81]=new DDB expected primary | cursor<<32
//   [82]=DDB after primary step primary | cursor<<32
//   [83]=DDB after cursor step primary | cursor<<32
//   [84]=DDB after program primary | cursor<<32
//   [85]=DDB after restore primary | cursor<<32
//   [86]=primary org duration us | cursor wrap duration<<32
//   [87]=DBUF state T0 bytes: begun|faulted<<8|updating<<16|
//       selected<<24|capacity<<32|joined<<40|consumers<<48|
//       unretired<<56
//   [88]=DBUF state after program (same packing)
//   [89]=DBUF state after restore, before CPU restore
//   [90]=plane pending DDB after primary | after cursor<<32
//   [91]=singlePipeLayout status|active<<8|primaryStart<<16|
//       primaryEnd<<32|cursorStart<<48
//   [92]=plannedLayout status|primaryStart<<16|
//       primaryEnd<<32|cursorStart<<48; inherited allocation
//       is in [95]
//   [93]=power wanted bytes: preparePrimary|prepareCursor<<8|
//       retire<<16|initialRequests<<24|owned<<32|
//       requested<<40|powered<<48
//   [94]=hooks bytes: dbufHooks|wmHooks<<8|engine<<16|
//       restorePending<<24|orgPrimaryPresent<<32
//   [95]=inherited allocation | plane ctl<<32
//   [96..122]=T0 primary snapshot (54 regs packed pairs)
//   [123..149]=after-program primary snapshot
//   [150..176]=after-restore primary snapshot
//   [177..218]=T0 secondary snapshot (84 packed pairs)
//   [219..260]=after-program secondary snapshot
//   [261..302]=after-restore secondary snapshot
//   [303..366]=program window records 32x {reg|value<<32,
//       callerOffset|blocked<<32} (blocked 0 allow,1 block,
//       2 PCODE-intercepted; 13 allowed + ~18 PCODE fits)
//   [367..430]=restore window records (same)
//   [431]=reserved
enum G22Verdict : uint32_t {
    G22NotRun=0,G22IdentityFailed=1,G22T0Failed=2,
    G22ProgramFailedRestored=3,G22ProgramFailedRestoreFailed=4,
    G22ObserveFailedRestored=5,G22ObserveFailedRestoreFailed=6,
    G22RestoreFailed=7,G22Complete=8
};
enum G22Reason : uint32_t {
    G22None=0,G22NotDualL2=1,G22Controller=2,G22Framebuffer=3,
    G22BoundPipe=4,G22SinglePath=5,G22Binding=6,G22StrictTarget=7,
    G22LockObject=8,G22T0=9,G22Program=10,G22Latch=11,
    G22Observe=12,G22Restore=13,G22Window=14,G22DBUF=15
};
// T0 bits 0..23 mirror G21 (allocation/canonical now refer to
// the new 2008 plan); 24..31 are the 62 DBUF additions. All
// evaluated, none hidden; any missing bit is zero writes.
enum G22T0Check : uint32_t {
    G22T0DBUFState=1U<<24,G22T0InheritedLayout=1U<<25,
    G22T0PlannedLayout=1U<<26,G22T0DBUFHooks=1U<<27,
    G22T0PowerZeroWrite=1U<<28,G22T0CursorAdmission=1U<<29,
    G22T0PrimaryAdmission=1U<<30,G22T0RestorePlan=1U<<31
};
constexpr uint32_t G22T0RequiredMask=0xFFFFFFFFU;
constexpr unsigned G22Words=432;
constexpr unsigned G22SnapshotBase=96;
constexpr unsigned G22SecondaryBase=177;
constexpr unsigned G22WindowBase=303;
static_assert(G22WindowBase+128<=G22Words,
    "G22 receipt layout overflow");
// G23/stage63a backing allocate/validate/pattern/discard
// (WEXDSIG23BackingReceipt). Receipt v1 (stage63a, 432
// words) allocated through donor allocscanmem and T0-failed
// on hardware: the donor owner does not exist pre-veto
// (registration is blocked by the veto mask itself, and
// providerSame=0 independently), so owner-dependent T0 bits
// could never pass. Receipt v2 (stage63a2/G23b, 512 words)
// keeps words [0..431] at the same offsets (snapshot/window
// layout unchanged, decoder decode_diag_g23b.py reads both
// versions) and appends the collection block [432..511].
// The allocation is now fork-owned and owner-independent:
// IOBufferMemoryDescriptor pages installed as GGTT PTEs into
// a segment of the fixed SysMem slot-1 window (auxiliary/
// SysMem mechanism), registered in the fork GGTT allocation
// table before the first PTE write, pattern-filled + read
// back, then discarded to the scratch page and unregistered
// with recyclability verified. No surface switch (63b), no
// display MMIO: alloc/discard windows stay empty-list
// (allowed/blocked=0, ledger 0/0, snapshot diff 0), PCODE
// intercept-classify unchanged. G22 does not run this round.
// Header [0..95] field meanings as v1 except: [18]=segment
// GGTT base [19]=fbIndex|chosenTileMode(3)<<32 [21]=refs(1)|
// kind(1)<<32 [22]=flags(0)|pitch<<32 [23]=segment base
// [24]=bytes|columns<<32 [25]=proof status|verifiedPages<<32
// [26]=proof bytes [27]=segment base [28]=pitch|refs<<32
// [34]=alloc status|discard status<<32 (0=ok)
// [36]=own-backing subdiag [37]=segment/table match bits
// [38]=descriptor length [39]=buffer length
// [57]/[58]/[79]=own-backing permit words (single-use,
// consumed by the experiment itself, not by donor code)
// [67]=segment base after discard (recycled proof in [460])
// [68]=slot-1 pool word [90]=donor owner tile/reserve
// evidence (0 pre-veto, collected not required)
// Collection block [432..511] (read-only; words marked *
// are overlaid at flush time from the global collection
// state so post-veto register attempts are recorded):
//   [432]* vetoSeq | registerSeq<<32 (sequence numbers)
//   [433]* registerAttempts | ready<<32 | providerSame<<40
//          | memoryFaulted<<48 | gttInitialized<<56
//   [434]* controllerProviderClassSize |
//          acceleratorProviderClassSize<<32
//   [435..436]* controller provider class name (16 bytes)
//   [437..438]* accelerator provider class name
//   [439..440]* controller class name
//   [441..442]* accelerator class name
//   [443]* field0xC0Present | ownerPresent<<8 |
//          sharedRegistered<<16 | nativePrefix(DF8)<<32
//   [444] writer active: total|ownDepth<<8|other<<16|
//          cursorImage<<24|cursorState<<32|txn<<40|other<<48
//   [445] writer enter total [446] writer exit total
//   [447] flipTxn entry [448] flipTxn exit (gate counters)
//   [449] writer case (0 idle,1 self-nested,2 foreign/leak)
//          | lastWriterKind<<8 | writerThreadIsCurrent<<16
//   [450] last writer caller return address
//   [451] segment GGTT base [452] bytes | pages<<32
//   [453] window base [454] windowBytes | fixedPoolEnd<<32
//   [455] nativePrefix | plannedReservedPrefix<<32
//   [456] table generation | activeCountAfterAlloc<<32
//   [457] pteWritten | pteVerified<<32
//   [458] pteFirstBadPage | scratchVerified<<32
//   [459] discardPteWritten | discardPteVerified<<32
//   [460] recyclable bits: unregistered|canRegister<<1|
//          tableEmpty<<2|scratchAllVerified<<3
//   [461] scratch PTE [462] first physical [463] last phys
//   [464] expected pattern checksum
//   [465] donor owner present | donor tileMode<<8 |
//          donor reserve<<32 (evidence only)
//   [466] slot1 state | slot1 base<<32
//   [467] sysMemOwner | fixedSysMemEnabled<<8 |
//          slot1ClaimPresent<<16 | consumersStopped<<24
//   [468]* collect flags: providerCaptured|registerCaptured
//          <<1|vetoCaptured<<2
//   [469] sequence number at G23 start
//   [470]* register 11-condition mask (see
//          wrapTGLAcceleratorRegister before[] order)
//   [471]* controllerClassSize | acceleratorClassSize<<32
//   [472..511] stage63b switch block (v3): SURF switch to
//     the own segment + switch back to GOP surface, direct
//     fork MMIO writes counted in the receipt (donor ledger
//     must stay 0; empty-list window catches donor writes):
//   [472]=switchAttempted|switchOk<<8|restoreOk<<16|
//     ownWrites<<24
//   [473]=segment surface | GOP surface<<32
//   [474]=SURF readback after switch | SURFLIVE<<32
//   [475]=SURF readback after restore | SURFLIVE<<32
//   [476]=frameBefore | frameAfterSwitch<<32
//   [477]=frameAfterRestore | switchFrameDelta<<32
//   [478]=restoreFrameDelta | strideReg<<32
//   [479]=switch snapshot diff vs T0 (SURF/SURFLIVE only)
//   [480]=restore snapshot diff vs T0 (must be 0)
//   [481]=switch duration us | restore duration<<32
//   [482]=window allowed | blocked<<32 (both phases)
//   [483]=ledger delta A | B<<32 (both phases, must be 0)
//   [484]=plane ctl | size<<32 (T0)
//   [485]=underruns after switch | after restore<<32
//   [486..511] reserved
enum G23Verdict : uint32_t {
    G23NotRun=0,G23IdentityFailed=1,G23T0Failed=2,
    G23AllocFailedDiscarded=3,G23AllocFailedDiscardFailed=4,
    G23ObserveFailedDiscarded=5,
    G23ObserveFailedDiscardFailed=6,
    G23DiscardFailed=7,G23Complete=8,
    G23SwitchFailedRestored=9,G23SwitchFailedRestoreFailed=10
};
enum G23Reason : uint32_t {
    G23None=0,G23NotDualL2=1,G23Controller=2,
    G23Framebuffer=3,G23BoundPipe=4,G23SinglePath=5,
    G23Binding=6,G23StrictTarget=7,G23LockObject=8,
    G23T0=9,G23Alloc=10,G23Validate=11,G23Pattern=12,
    G23Discard=13,G23Window=14,G23Observe=15,G23Switch=16,
    G23SwitchRestore=17
};
// T0 bits: every admission condition of the fork-owned
// alloc/pattern/discard chain, all evaluated; any missing
// bit is zero allocation. Bit positions are unchanged from
// v1; owner-dependent bits are rewritten, not deleted:
//   BackingHooks   -> GTT map/hooks + scratch descriptor
//   ProfileRequest -> fork geometry request (tile mode 3)
//   TileMode3      -> chosen format geometry exact
//   OwnerBinding   -> segment registered-table admissible
//                     (inside fixed window, no overlap)
//   Reserve        -> segment end <= fixedPoolEnd (donor
//                     allocator starts after the segment)
//   PoolState      -> slot-1 window empty (state 0, no
//                     descriptor, no claim)
//   DiscardAdmission -> scratch page valid + segment
//                     recyclable in principle
//   NativeWritersZero -> no foreign writer (writers ==
//                     own nesting depth; see OwnBacking)
enum G23T0Check : uint32_t {
    G23T0Identity=1U<<0,G23T0Powered=1U<<1,
    G23T0MapValid=1U<<2,G23T0QueueEmpty=1U<<3,
    G23T0NoFaults=1U<<4,G23T0SurfaceLive=1U<<5,
    G23T0BackingHooks=1U<<6,G23T0ProfileRequest=1U<<7,
    G23T0TileMode3=1U<<8,G23T0OwnerBinding=1U<<9,
    G23T0Reserve=1U<<10,G23T0SysMemOwner=1U<<11,
    G23T0AllocatedSlot0=1U<<12,G23T0InspectMemory=1U<<13,
    G23T0PendingEmpty=1U<<14,G23T0NativeWritersZero=1U<<15,
    G23T0ResourcesReady=1U<<16,G23T0StopNotAttempted=1U<<17,
    G23T0ModeTarget=1U<<18,G23T0DBUFState=1U<<19,
    G23T0InheritedLayout=1U<<20,G23T0PlaneObject=1U<<21,
    G23T0WriterBound=1U<<22,G23T0FBBackingNull=1U<<23,
    G23T0PoolState=1U<<24,G23T0DiscardAdmission=1U<<25,
    G23T0RequestGeometry=1U<<26,G23T0CacheHooks=1U<<27,
    G23T0EngineEnabled=1U<<28,G23T0DSBIdle=1U<<29,
    G23T0UnderrunsZero=1U<<30,G23T0WindowReady=1U<<31
};
constexpr uint32_t G23T0RequiredMask=0xFFFFFFFFU;
constexpr unsigned G23Version=3;
constexpr unsigned G23WordsV1=432;
constexpr unsigned G23Words=512;
constexpr unsigned G23SnapshotBase=96;
constexpr unsigned G23SecondaryBase=177;
constexpr unsigned G23WindowBase=303;
constexpr unsigned G23CollectBase=432;
static_assert(G23WindowBase+128<=G23WordsV1,
    "G23 receipt layout overflow");
static_assert(G23CollectBase+80<=G23Words,
    "G23 collection layout overflow");
} } }
#endif
