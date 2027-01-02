// G15 graded-gate contract: parse, L2 hard cap, target/shared
// classification, deferred-publication state machine, heartbeat
// verdicts, receipt/ext recording and single-link invariance. Pure
// logic only; donor/org behavior is covered by the adapter fixtures.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include "kern_dsi_gate.hpp"
using namespace XELP::DSI::Gate;

static void present(bool flags[10],int level) {
    for(int i=0;i<10;++i)flags[i]=i==level;
}

int main() {
    bool flags[10];
    // Parse: no flag defaults to 2, one flag selects it, several
    // flags take the minimum.
    present(flags,-1);assert(parseLevel(flags)==2);
    for(int level=0;level<10;++level) {
        present(flags,level);assert(parseLevel(flags)==uint32_t(level));
    }
    present(flags,5);flags[3]=true;flags[6]=true;
    assert(parseLevel(flags)==3);
    assert(flagBitmap(flags)==((1ULL<<3)|(1ULL<<5)|(1ULL<<6)));

    // Required levels per action (cumulative table, unchanged).
    assert(requiredLevel(IrqEnable)==1 && requiredLevel(Adopt)==1 &&
           requiredLevel(FixedMode)==1);
    assert(requiredLevel(Latency)==2 && requiredLevel(WMSetup)==2 &&
           requiredLevel(DBUFLayout)==2 && requiredLevel(ClockRecord)==2 &&
           requiredLevel(Mailbox)==2 &&
           requiredLevel(ScanoutAllocate)==2);
    assert(requiredLevel(WMProgram)==3 && requiredLevel(ArmUpdate)==3 &&
           requiredLevel(DBUFWrite)==3 && requiredLevel(ClockSet)==3 &&
           requiredLevel(ScanoutSetup)==3);
    assert(requiredLevel(Accepted)==4 && requiredLevel(ModeNoop)==4);
    assert(requiredLevel(Backing)==5);
    assert(requiredLevel(FlipOrg)==6);

    // Target/shared classification matrix.
    for(auto action:{IrqEnable,Latency,ClockRecord,Mailbox,ClockSet,
                     Accepted})
        assert(scope(action)==Scope::Shared);
    for(auto action:{Adopt,FixedMode,WMSetup,DBUFLayout,WMProgram,
                     ArmUpdate,DBUFWrite,ScanoutSetup,ScanoutAllocate,ModeNoop,Backing,
                     FlipOrg})
        assert(scope(action)==Scope::Target);

    // G14 hard cap: configured above L2 executes exactly as L2.
    assert(effectiveLevel(0)==0 && effectiveLevel(1)==1 &&
           effectiveLevel(2)==2);
    for(uint32_t level=3;level<10;++level) {
        assert(effectiveLevel(level)==2 && capped(level));
    }
    assert(!capped(0) && !capped(1) && !capped(2));

    const Action all[]={IrqEnable,Adopt,FixedMode,Latency,WMSetup,
        DBUFLayout,ClockRecord,Mailbox,WMProgram,ArmUpdate,DBUFWrite,
        ClockSet,ScanoutSetup,Accepted,ModeNoop,Backing,FlipOrg,ScanoutAllocate};
    // Dual-link target admission follows the effective level, so
    // gate3 admits exactly the L2 set and nothing above it.
    // Stage64a: configured exactly L4 additionally admits the
    // Accepted+ModeNoop permit pair and nothing else above L2.
    // Stage65: configured exactly L5 admits Accepted plus the
    // Backing+Mode path (Backing/DBUFWrite/WMProgram/ArmUpdate);
    // ModeNoop, ClockSet, ScanoutSetup and FlipOrg stay held.
    // Stage66: configured exactly L6 admits the full L5 set plus
    // FlipOrg only; ModeNoop, ClockSet and ScanoutSetup stay held.
    for(uint32_t level=0;level<10;++level)
        for(auto action:all)
            assert(allows(level,true,action)==
                   (effectiveLevel(level)>=requiredLevel(action) ||
                    permitAction(level,action)));
    for(auto action:all)
        assert(allows(3,true,action)==allows(2,true,action));
    assert(acceptedReleased(4) && acceptedReleased(5) &&
           acceptedReleased(6) && acceptedReleased(7) &&
           acceptedReleased(8) && acceptedReleased(9) && !acceptedReleased(3));
    assert(backingReleased(5) && backingReleased(6) &&
           backingReleased(7) && backingReleased(8) && backingReleased(9) &&
           !backingReleased(4) && !backingReleased(3));
    assert(flipReleased(6) && flipReleased(7) &&
           flipReleased(8) && flipReleased(9) && !flipReleased(5) &&
           !flipReleased(4) && !flipReleased(3));
    assert(cursorReleased(9) && !cursorReleased(8) &&
           !cursorReleased(6) && !cursorReleased(2));
    assert(vblSyncReleased(7) && vblSyncReleased(8) &&
           vblSyncReleased(9) &&
           !vblSyncReleased(6) && !vblSyncReleased(5));
    for(auto action:{WMProgram,ArmUpdate,DBUFWrite,ClockSet,
                     ScanoutSetup,Backing,FlipOrg})
        assert(!allows(4,true,action));
    assert(allows(4,true,Accepted) && allows(4,true,ModeNoop));
    for(auto action:{Accepted,Backing,DBUFWrite,WMProgram,ArmUpdate})
        assert(allows(5,true,action));
    for(auto action:{ModeNoop,ClockSet,ScanoutSetup,FlipOrg})
        assert(!allows(5,true,action));
    for(auto action:{Accepted,Backing,DBUFWrite,WMProgram,ArmUpdate,
                     FlipOrg}) {
        assert(allows(6,true,action));
        assert(allows(7,true,action));
        assert(allows(8,true,action));
        assert(allows(9,true,action));
    }
    for(auto action:{ModeNoop,ClockSet,ScanoutSetup}) {
        assert(!allows(6,true,action));
        assert(!allows(7,true,action));
        assert(!allows(8,true,action));
        assert(!allows(9,true,action));
    }
    // Peer Target actions are always admitted; shared actions are
    // gated regardless of the target verdict.
    for(uint32_t level=0;level<10;++level)
        for(auto action:all) {
            if(scope(action)==Scope::Target)
                assert(allows(level,true,action,false));
            else
                assert(allows(level,true,action,false)==
                       allows(level,true,action,true));
        }
    // Single-link: everything admitted at every level (verbatim).
    for(uint32_t level=0;level<10;++level)
        for(auto action:all) {
            assert(allows(level,false,action));
            assert(allows(level,false,action,false));
        }

    uint64_t receipt[16],ext[80];bool blocked=false;
    // Capped receipt encoding: configured/effective/capped recorded.
    present(flags,6);configure(receipt,ext,6,flags);
    assert(receipt[0]==1 && ext[0]==1);
    assert((receipt[1]&0xFF)==6 && ((receipt[1]>>24)&0xFF)==2 &&
           (receipt[1]&(1ULL<<32)));
    assert((ext[1]&0xFF)==6 && ((ext[1]>>8)&0xFF)==2 &&
           (ext[1]&(1ULL<<16)));
    // Stage66 enter: gate6 admits the L5 set plus FlipOrg;
    // ModeNoop/ClockSet/ScanoutSetup still blocked and recorded.
    // Effective level stays capped at L2 in the receipt.
    blocked=false;
    for(auto action:{Accepted,Backing,DBUFWrite,WMProgram,ArmUpdate,
                     FlipOrg}) {
        assert(enter(receipt,ext,6,true,action,blocked));
        complete(receipt,true,action);
    }
    for(auto action:{ModeNoop,ClockSet,ScanoutSetup})
        assert(!enter(receipt,ext,6,true,action,blocked));
    assert(blocked);
    for(auto action:{IrqEnable,Adopt,FixedMode,Latency,WMSetup,
                     DBUFLayout,ClockRecord,Mailbox,ScanoutAllocate}) {
        assert(enter(receipt,ext,6,true,action,blocked));
        complete(receipt,true,action);
    }
    assert(receipt[2]==6 && receipt[3]==6);

    // Stage65 enter: gate5 admits the Backing+Mode path, ModeNoop/
    // ClockSet/ScanoutSetup/FlipOrg still blocked and recorded.
    present(flags,5);configure(receipt,ext,5,flags);blocked=false;
    for(auto action:{Accepted,Backing,DBUFWrite,WMProgram,ArmUpdate}) {
        assert(enter(receipt,ext,5,true,action,blocked));
        complete(receipt,true,action);
    }
    for(auto action:{ModeNoop,ClockSet,ScanoutSetup,FlipOrg})
        assert(!enter(receipt,ext,5,true,action,blocked));
    assert(blocked);

    // Stage64a enter: gate4 admits Accepted+ModeNoop, L3/L5/L6
    // still blocked and recorded.
    present(flags,4);configure(receipt,ext,4,flags);blocked=false;
    assert(enter(receipt,ext,4,true,Accepted,blocked));
    complete(receipt,true,Accepted);
    assert(enter(receipt,ext,4,true,ModeNoop,blocked));
    for(auto action:{WMProgram,ArmUpdate,DBUFWrite,ClockSet,
                     ScanoutSetup,Backing,FlipOrg})
        assert(!enter(receipt,ext,4,true,action,blocked));
    assert(blocked);

    // L0 replicates the G10 fallback: IRQ/adopt intercepted, receipt
    // records the block, no fault semantics in the pure layer. The
    // shared IrqEnable block is explicit in ext; the target Adopt
    // block is not a shared block.
    present(flags,0);configure(receipt,ext,0,flags);blocked=false;
    assert(receipt[12]==1 && !capped(0));
    assert(!enter(receipt,ext,0,true,IrqEnable,blocked));
    assert(blocked && receipt[4]==IrqEnable && receipt[5]==1 &&
           (receipt[9]&(1ULL<<IrqEnable)));
    assert(receipt[1]&((1ULL<<8)|(1ULL<<16)));
    assert(ext[2]==1 && ext[3]==IrqEnable &&
           (ext[4]&(1ULL<<IrqEnable)) && (ext[5]&(1ULL<<IrqEnable)));
    assert(!enter(receipt,ext,0,true,Adopt,blocked));
    assert(receipt[5]==2 && ext[2]==1 && ext[3]==IrqEnable);
    // Shared admitted actions record the shared-entered bitmap only.
    present(flags,2);configure(receipt,ext,2,flags);blocked=false;
    assert(enter(receipt,ext,2,true,Mailbox,blocked));
    assert((ext[5]&(1ULL<<Mailbox)) && !ext[2] && !ext[4]);
    assert(enter(receipt,ext,2,true,WMSetup,blocked));
    assert(!(ext[5]&(1ULL<<WMSetup)));

    // Peer target actions record nothing and never set blockedFlag,
    // even for actions far above the effective level.
    present(flags,0);configure(receipt,ext,0,flags);blocked=false;
    uint64_t receiptBefore[16],extBefore[80];
    memcpy(receiptBefore,receipt,sizeof(receiptBefore));
    memcpy(extBefore,ext,sizeof(extBefore));
    for(auto action:all) {
        if(scope(action)!=Scope::Target)continue;
        assert(enter(receipt,ext,0,true,action,blocked,false));
        complete(receipt,true,action,false);
        fail(receipt,true,action,9,false);
    }
    assert(!blocked && !memcmp(receiptBefore,receipt,sizeof(receipt)) &&
           !memcmp(extBefore,ext,sizeof(ext)));

    // L2 default: latency/WM setup/DBUF layout/clock record and
    // scanout allocation enter and complete; WM program/arm/DBUF
    // write/clock set/scanout setup and accepted/backing/flip are
    // intercepted. G15: allocation at L2 lets donor start reach
    // setupWorkLoop/IRQ enable/adopt/heartbeat (G14 blocked it).
    present(flags,2);configure(receipt,ext,2,flags);blocked=false;
    for(auto action:{IrqEnable,Adopt,FixedMode,Latency,WMSetup,
                     DBUFLayout,ClockRecord,Mailbox,ScanoutAllocate}) {
        assert(enter(receipt,ext,2,true,action,blocked));
        complete(receipt,true,action);
    }
    assert(receipt[2]==2 && receipt[3]==2 && !blocked);
    for(auto action:{WMProgram,ArmUpdate,DBUFWrite,ClockSet,ScanoutSetup,
                     Accepted,Backing,FlipOrg})
        assert(!enter(receipt,ext,2,true,action,blocked));
    assert(blocked && receipt[5]==8);
    assert(receipt[2]==2 && receipt[3]==2);
    // Of those eight blocks exactly ClockSet+Accepted are shared.
    assert(ext[2]==2 && ext[3]==Accepted);
    assert(ext[4]==((1ULL<<ClockSet)|(1ULL<<Accepted)));

    // Failure recording: packed action/code.
    fail(receipt,true,WMProgram,7);
    assert(receipt[6]==((uint64_t(WMProgram)<<32)|7));
    fail(receipt,true,WMProgram,8);
    assert(receipt[6]==((uint64_t(WMProgram)<<32)|8));

    // Accepted veto snapshot incl. admittedPipes/peerOnline.
    present(flags,2);configure(receipt,ext,2,flags);blocked=false;
    snapshotAccepted(receipt,ext,0xFFF,true,true,false,0,0x1,0x6);
    assert(receipt[10]==0xFFF && receipt[11]==(1|(1ULL<<8)) &&
           receipt[15]==0 && ext[6]==0x1 && ext[7]==0x6);
    snapshotAccepted(receipt,ext,0x7FF,false,true,false,12);
    assert(receipt[10]==0x7FF && receipt[11]==(1ULL<<8) &&
           receipt[15]==12 && !ext[6] && !ext[7]);
    snapshotAccepted(receipt,ext,0xFFF,true,false,true,0);
    assert(receipt[11]==(1|(1ULL<<16)));

    // Deferred publication state machine: updates only mark dirty;
    // a contended flush abandons and keeps dirty; a completed flush
    // clears it; repeated marks coalesce into one publication.
    Publisher publisher;
    assert(!publisher.dirty && !publisher.beginFlush(true));
    publisher.markDirty();
    assert(publisher.dirty && publisher.beginFlush(true));
    assert(!publisher.beginFlush(false)); // contended: no publish
    publisher.abandoned();
    assert(publisher.dirty);              // dirty not lost
    publisher.markDirty();publisher.markDirty(); // coalesce
    assert(publisher.beginFlush(true));
    publisher.published();
    assert(!publisher.dirty && !publisher.beginFlush(true));

    // Heartbeat four-quadrant verdicts.
    assert(heartbeatVerdict(3,0)==Heartbeat::Pass);
    assert(heartbeatVerdict(7,7)==Heartbeat::Pass);
    assert(heartbeatVerdict(1,1)==Heartbeat::Ambiguous);
    assert(heartbeatVerdict(2,0)==Heartbeat::Ambiguous);
    assert(heartbeatVerdict(0,5)==
           Heartbeat::StopNoVblankFrameAdvances);
    assert(heartbeatVerdict(0,0)==Heartbeat::StopNoVblankNoFrame);
    assert(!heartbeatStops(Heartbeat::Pass) &&
           !heartbeatStops(Heartbeat::Ambiguous) &&
           !heartbeatStops(Heartbeat::NotRun) &&
           !heartbeatStops(Heartbeat::Skipped));
    assert(heartbeatStops(Heartbeat::StopNoVblankFrameAdvances) &&
           heartbeatStops(Heartbeat::StopNoVblankNoFrame));

    // Noop counting saturates instead of wrapping.
    present(flags,2);configure(receipt,ext,2,flags);
    noop(receipt,true);assert(receipt[13]==1);
    receipt[13]=CounterCap-1;noop(receipt,true);
    assert(receipt[13]==CounterCap);
    noop(receipt,true);assert(receipt[13]==CounterCap);
    assert(saturatingInc(CounterCap)==CounterCap &&
           saturatingInc(0)==1);

    // Single-link records nothing: enter/complete/fail/noop are
    // admitted no-ops and both receipts stay at configured state.
    present(flags,0);configure(receipt,ext,0,flags);blocked=false;
    memcpy(receiptBefore,receipt,sizeof(receiptBefore));
    memcpy(extBefore,ext,sizeof(extBefore));
    for(auto action:all) {
        assert(enter(receipt,ext,0,false,action,blocked));
        complete(receipt,false,action);
        fail(receipt,false,action,9);
    }
    noop(receipt,false);
    assert(!blocked && !memcmp(receiptBefore,receipt,sizeof(receipt)) &&
           !memcmp(extBefore,ext,sizeof(ext)));

    // G15r trace: monotonic sequence, ring wrap, ownership only
    // gains bits, native-returned != native success.
    uint64_t trace[TraceWords];traceInit(trace);
    assert(trace[0]==1 && trace[74]==~0ULL && !trace[1] && !trace[2]);
    assert(traceMark(trace,StageA0,0)==1);
    assert(traceMark(trace,StageA1,0,OwnNativeAllocReturned)==2);
    // Native returned but failed: ownership bit set, result 0 kept.
    assert(trace[2]==OwnNativeAllocReturned);
    assert((trace[5+2]==StageA1) && !(trace[5+2]>>32));
    assert(traceMark(trace,StageA2,7,OwnMemoryInspected)==3);
    traceOwn(trace,OwnIRQAdmitted);
    assert(trace[2]==(OwnNativeAllocReturned|OwnMemoryInspected|
                      OwnIRQAdmitted));
    assert(trace[3]==((1ULL<<StageA0)|(1ULL<<StageA1)|(1ULL<<StageA2)));
    assert((trace[1]&0xFFFFFFFF)==StageA2 && (trace[1]>>32)==3);
    // Wrap the 16-entry ring: lastStage/sequence stay readable and
    // the oldest slot is deterministically overwritten.
    for(unsigned i=0;i<20;++i)traceMark(trace,StageH0,i);
    assert(trace[4]==23 && (trace[1]>>32)==23 &&
           (trace[1]&0xFFFFFFFF)==StageH0);
    // seq 17 overwrote slot 0 (seq 1, A0); seq 23 is in slot 6.
    assert((trace[5]&0xFFFFFFFF)==StageH0 && (trace[5]>>32)==13);
    assert((trace[5+12]&0xFFFFFFFF)==StageH0 && (trace[5+12]>>32)==19);
    assert((trace[6+12]&0xFFFFFFFF)==23);
    // Ownership never cleared by later marks.
    assert(trace[2]==(OwnNativeAllocReturned|OwnMemoryInspected|
                      OwnIRQAdmitted));

    // G16 allocation source selection: valid pending (donor
    // input) wins; fallback only over an empty source; a
    // malformed present source stops instead of being silently
    // replaced. States: 0 empty, 1 valid, 2 malformed.
    assert(g16AllocSource(1,1,1)==G16AllocPending);
    assert(g16AllocSource(1,2,2)==G16AllocPending);
    assert(g16AllocSource(0,1,1)==G16AllocTracked);
    assert(g16AllocSource(0,0,1)==G16AllocHardware);
    assert(g16AllocSource(2,1,1)==G16AllocNone);
    assert(g16AllocSource(0,2,1)==G16AllocNone);
    assert(g16AllocSource(0,0,2)==G16AllocNone);
    assert(g16AllocSource(0,0,0)==G16AllocNone);
    assert(G16Words==64);
    // G17 verdict precedence: missing sample, then hardware
    // match, target clock, program, latch. ReadyForLaterReview
    // requires every read-only certificate; it is not a clock
    // write authorization.
    assert(G17Words==80);
    assert(g17Verdict(false,true,true,true,true,true,true)==
           G17NotReady);
    assert(g17Verdict(true,false,true,true,true,true,true)==
           G17HardwareMismatch);
    assert(g17Verdict(true,true,false,false,true,true,true)==
           G17ClockUnavailable);
    assert(g17Verdict(true,true,true,false,true,true,true)==
           G17ClockDoesNotFit);
    assert(g17Verdict(true,true,true,true,false,true,true)==
           G17MissingProgram);
    assert(g17Verdict(true,true,true,true,true,false,true)==
           G17MissingLatch);
    assert(g17Verdict(true,true,true,true,true,true,false)==
           G17MissingLatch);
    assert(g17Verdict(true,true,true,true,true,true,true)==
           G17ReadyForLaterReview);
    // G19 windows: heartbeat >1s, FrameAdvance wait bounded.
    assert(HeartbeatWindowMs>=1000);
    assert(FrameAdvanceWaitBudgetUs==50000);
    // G18a/G19 latch dry run: firstFail is the lowest failing check
    // in latch order (program gate precedes clockFits, which
    // precedes linetime/WM registers); all-pass has no fail.
    assert(G18Words==96);
    assert(G18CheckCount==23);
    assert(g18FirstFail(0)==0);
    assert(g18FirstFail((1U<<0)|(1U<<1)|(1U<<2))==3);
    assert(g18FirstFail(((1U<<G18CheckCount)-1)&~(1U<<5))==5);
    assert(g18FirstFail(((1U<<G18CheckCount)-1)&
           ~((1U<<14)|(1U<<20)))==14);
    assert(g18FirstFail((1U<<G18CheckCount)-1)==UINT32_MAX);
    // G20/stage60 writeback receipt layout: header + 64 queue
    // slots + T0 snapshot + three 56-word rounds fits 320.
    assert(G20Words==352);
    assert(G20QueueWords==96);
    assert(G20SnapshotWords==27);
    assert(G20RoundWords==56);
    assert(G20RoundBase==140);
    assert(G20RoundBase+3*G20RoundWords<=G20Words);
    assert(G20Complete==7 && G20T0Failed==2);
    // G21/stage61b receipt layout fits 352 with snapshots and
    // both window record blocks.
    assert(G21Words==352);
    assert(G21SnapshotBase==80 && G21SecondaryBase==161);
    assert(G21WindowBase==287);
    assert(G21WindowBase+64<=G21Words);
    assert(G21Complete==8 && G21T0Failed==2);
    assert(G21T0RequiredMask==(1U<<24)-1);
    // G22/stage62 receipt layout fits 432 with snapshots and
    // both 32-record window blocks; T0 is the full 32 bits.
    assert(G22Words==432);
    assert(G22SnapshotBase==96 && G22SecondaryBase==177);
    assert(G22WindowBase==303);
    assert(G22WindowBase+128<=G22Words);
    assert(G22Complete==8 && G22T0Failed==2 && G22DBUF==15);
    assert(G22T0RequiredMask==0xFFFFFFFFU);
    assert(G22T0DBUFState==(1U<<24));
    assert(G22T0RestorePlan==(1U<<31));
    // G23b/stage63a2 receipt v2: v1 layout at 432 words plus
    // the collection block appended to 512 words.
    assert(G23Version==3 && G23WordsV1==432);
    assert(G23Words==512 && G23CollectBase==432);
    assert(G23SnapshotBase==96 && G23SecondaryBase==177);
    assert(G23WindowBase==303);
    assert(G23WindowBase+128<=G23WordsV1);
    assert(G23CollectBase+80<=G23Words);
    assert(G23Complete==8 && G23T0Failed==2 &&
        G23Pattern==12 && G23Observe==15);
    assert(G23T0RequiredMask==0xFFFFFFFFU);
    assert(G23T0Identity==(1U<<0));
    assert(G23T0WindowReady==(1U<<31));
    return 0;
}
