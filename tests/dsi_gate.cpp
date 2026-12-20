// G13 graded-gate contract: parse, per-level admission, receipt,
// accepted-veto snapshot and single-link invariance. Pure logic
// only; donor/org behavior is covered by the adapter fixtures.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include "kern_dsi_gate.hpp"
using namespace XELP::DSI::Gate;

static void present(bool flags[7],int level) {
    for(int i=0;i<7;++i)flags[i]=i==level;
}

int main() {
    bool flags[7];
    // Parse: no flag defaults to 2, one flag selects it, several
    // flags take the minimum.
    present(flags,-1);assert(parseLevel(flags)==2);
    for(int level=0;level<7;++level) {
        present(flags,level);assert(parseLevel(flags)==uint32_t(level));
    }
    present(flags,5);flags[3]=true;flags[6]=true;
    assert(parseLevel(flags)==3);
    assert(flagBitmap(flags)==((1ULL<<3)|(1ULL<<5)|(1ULL<<6)));

    // Required levels per action (cumulative table).
    assert(requiredLevel(IrqEnable)==1 && requiredLevel(Adopt)==1 &&
           requiredLevel(FixedMode)==1);
    assert(requiredLevel(Latency)==2 && requiredLevel(WMSetup)==2 &&
           requiredLevel(DBUFLayout)==2 && requiredLevel(ClockRecord)==2 &&
           requiredLevel(Mailbox)==2);
    assert(requiredLevel(WMProgram)==3 && requiredLevel(ArmUpdate)==3 &&
           requiredLevel(DBUFWrite)==3 && requiredLevel(ClockSet)==3 &&
           requiredLevel(Scanout)==3);
    assert(requiredLevel(Accepted)==4 && requiredLevel(ModeNoop)==4);
    assert(requiredLevel(Backing)==5);
    assert(requiredLevel(FlipOrg)==6);

    const Action all[]={IrqEnable,Adopt,FixedMode,Latency,WMSetup,
        DBUFLayout,ClockRecord,Mailbox,WMProgram,ArmUpdate,DBUFWrite,
        ClockSet,Scanout,Accepted,ModeNoop,Backing,FlipOrg};
    // Dual-link: admitted exactly when configured >= required.
    for(uint32_t level=0;level<7;++level)
        for(auto action:all)
            assert(allows(level,true,action)==
                   (level>=requiredLevel(action)));
    // Single-link: everything admitted at every level (verbatim).
    for(uint32_t level=0;level<7;++level)
        for(auto action:all)assert(allows(level,false,action));

    // L0 replicates the G10 fallback: IRQ/adopt intercepted, receipt
    // records the block, no fault semantics in the pure layer.
    uint64_t receipt[16];bool blocked=false,publish=false;
    present(flags,0);configure(receipt,0,flags);
    assert(receipt[0]==1 && receipt[1]==0 && receipt[12]==1);
    assert(!enter(receipt,0,true,IrqEnable,blocked,publish));
    assert(blocked && publish && receipt[4]==IrqEnable &&
           receipt[5]==1 && (receipt[9]&(1ULL<<IrqEnable)));
    assert(receipt[1]&((1ULL<<8)|(1ULL<<16)));
    // Repeat block: count grows, no republish for the same action.
    assert(!enter(receipt,0,true,IrqEnable,blocked,publish));
    assert(!publish && receipt[5]==2);
    assert(!enter(receipt,0,true,Adopt,blocked,publish) && publish);

    // L2 default: latency/WM setup/DBUF layout/clock record enter
    // and complete; WM program/arm/DBUF write/clock set/scanout and
    // accepted/backing/flip are intercepted.
    present(flags,2);configure(receipt,2,flags);blocked=false;
    for(auto action:{IrqEnable,Adopt,FixedMode,Latency,WMSetup,
                     DBUFLayout,ClockRecord,Mailbox}) {
        assert(enter(receipt,2,true,action,blocked,publish));
        complete(receipt,true,action,publish);
    }
    assert(receipt[2]==2 && receipt[3]==2 && !blocked);
    for(auto action:{WMProgram,ArmUpdate,DBUFWrite,ClockSet,Scanout,
                     Accepted,Backing,FlipOrg})
        assert(!enter(receipt,2,true,action,blocked,publish));
    assert(blocked && receipt[5]==8);
    // Highest entered/completed never advance past the gate.
    assert(receipt[2]==2 && receipt[3]==2);

    // L3 admits the true-write chain but accepted stays vetoed, so
    // backing/mode/flip remain unreachable.
    present(flags,3);configure(receipt,3,flags);blocked=false;
    for(auto action:{WMProgram,ArmUpdate,DBUFWrite,ClockSet,Scanout}) {
        assert(enter(receipt,3,true,action,blocked,publish));
        complete(receipt,true,action,publish);
    }
    assert(receipt[3]==3);
    assert(!enter(receipt,3,true,Accepted,blocked,publish));
    assert(!enter(receipt,3,true,Backing,blocked,publish));
    assert(!enter(receipt,3,true,FlipOrg,blocked,publish));

    // L4: accepted + mode noop admitted, backing/flip still held.
    present(flags,4);configure(receipt,4,flags);blocked=false;
    assert(enter(receipt,4,true,Accepted,blocked,publish));
    complete(receipt,true,Accepted,publish);
    assert(enter(receipt,4,true,ModeNoop,blocked,publish));
    noop(receipt,true,publish);assert(publish && receipt[13]==1);
    noop(receipt,true,publish);assert(!publish && receipt[13]==2);
    assert(!enter(receipt,4,true,Backing,blocked,publish));
    assert(!enter(receipt,4,true,FlipOrg,blocked,publish));

    // L5 admits backing, flip org still held; L6 admits all (G12).
    present(flags,5);configure(receipt,5,flags);blocked=false;
    assert(enter(receipt,5,true,Backing,blocked,publish));
    assert(!enter(receipt,5,true,FlipOrg,blocked,publish));
    present(flags,6);configure(receipt,6,flags);blocked=false;
    for(auto action:all) {
        assert(enter(receipt,6,true,action,blocked,publish));
        complete(receipt,true,action,publish);
    }
    assert(!blocked && receipt[2]==6 && receipt[3]==6 && !receipt[5]);

    // Failure recording: packed action/code, republish only on change.
    fail(receipt,true,WMProgram,7,publish);
    assert(publish && receipt[6]==((uint64_t(WMProgram)<<32)|7));
    fail(receipt,true,WMProgram,7,publish);assert(!publish);
    fail(receipt,true,WMProgram,8,publish);assert(publish);

    // Accepted veto snapshot: pre-veto conditions preserved even
    // though the final accepted is forced false.
    present(flags,2);configure(receipt,2,flags);blocked=false;
    snapshotAccepted(receipt,0xFFF,true,true,false,0);
    assert(receipt[10]==0xFFF && receipt[11]==(1|(1ULL<<8)) &&
           receipt[15]==0);
    snapshotAccepted(receipt,0x7FF,false,true,false,12);
    assert(receipt[10]==0x7FF && receipt[11]==(1ULL<<8) &&
           receipt[15]==12);
    snapshotAccepted(receipt,0xFFF,true,false,true,0);
    assert(receipt[11]==(1|(1ULL<<16)));

    // Single-link records nothing: enter/complete/fail/noop are
    // admitted no-ops and the receipt stays at its configured state.
    present(flags,0);configure(receipt,0,flags);blocked=false;
    uint64_t before[16];memcpy(before,receipt,sizeof(before));
    for(auto action:all) {
        assert(enter(receipt,0,false,action,blocked,publish));
        assert(!publish);
        complete(receipt,false,action,publish);assert(!publish);
        fail(receipt,false,action,9,publish);assert(!publish);
    }
    noop(receipt,false,publish);assert(!publish);
    assert(!blocked && !memcmp(before,receipt,sizeof(before)));
    return 0;
}
