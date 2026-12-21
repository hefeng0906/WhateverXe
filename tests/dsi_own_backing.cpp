// G23b/stage63a2 fork-owned GGTT backing pure logic.
#include "kern_dsi_own_backing.hpp"
#include <cassert>
#include <cstdio>
using namespace XELP::DSI::OwnBacking;
int main() {
    // 2560x1600 tile-mode-3 geometry matches the stage63a
    // request shape (80x50 tiles, pitch 10240, 4000 pages).
    const auto g=geometry(2560,1600,3);
    assert(g.valid && g.columns==80 && g.rows==50);
    assert(g.pitch==10240 && g.pages==4000);
    assert(g.bytes==16384000);
    assert(!geometry(2560,1600,0).valid);
    assert(!geometry(0,1600,3).valid);
    assert(!geometry(8193,1600,3).valid);

    // Segment must sit inside the fixed window and below the
    // reserved-prefix end the donor allocator starts after.
    const uint64_t win=0x3D95000,winBytes=0x39FF000;
    const uint64_t fixedEnd=win+2*winBytes,aperture=0x10000000;
    assert(segmentAdmissible(win,g.bytes,win,winBytes,
        fixedEnd,aperture));
    assert(!segmentAdmissible(win-4096,g.bytes,win,winBytes,
        fixedEnd,aperture));
    assert(!segmentAdmissible(win,winBytes+4096,win,winBytes,
        fixedEnd,aperture));
    assert(!segmentAdmissible(win+1,g.bytes,win,winBytes,
        fixedEnd,aperture));
    assert(!segmentAdmissible(win,g.bytes,win,winBytes,
        win+g.bytes-4096,aperture));
    assert(!segmentAdmissible(win,g.bytes,win,winBytes,
        fixedEnd,win+g.bytes-4096));

    // Allocation table: register, overlap refusal, discard,
    // recyclability, generation mismatch refusal.
    AllocTable t;
    assert(t.activeCount()==0);
    const uint32_t gen=t.registerSegment(win,g.bytes,0x6332);
    assert(gen && t.activeCount()==1);
    assert(t.registered(gen,win,g.bytes));
    assert(t.overlaps(win,g.bytes));
    assert(t.overlaps(win+g.bytes-4096,8192));
    assert(!t.overlaps(win+g.bytes,4096));
    assert(!t.registerSegment(win,4096,1));
    assert(!t.registerSegment(win+g.bytes-4096,8192,1));
    const uint32_t gen2=t.registerSegment(win+g.bytes,4096,2);
    assert(gen2 && gen2!=gen && t.activeCount()==2);
    assert(!t.unregisterSegment(gen,win,4096));
    assert(!t.unregisterSegment(gen2+100,win+g.bytes,4096));
    assert(t.unregisterSegment(gen,win,g.bytes));
    assert(t.activeCount()==1 && !t.registered(gen,win,g.bytes));
    // Discarded segment is recyclable and re-registerable.
    assert(t.canRegister(win,g.bytes));
    const uint32_t gen3=t.registerSegment(win,g.bytes,0x6332);
    assert(gen3 && gen3!=gen);
    assert(t.unregisterSegment(gen3,win,g.bytes));
    assert(t.unregisterSegment(gen2,win+g.bytes,4096));
    assert(t.activeCount()==0);
    // Capacity exhaustion refuses rather than evicting.
    AllocTable full;
    for(unsigned i=0;i<AllocTable::Capacity;++i)
        assert(full.registerSegment(0x1000000+i*4096,4096,i));
    assert(!full.registerSegment(0x2000000,4096,9));
    assert(!full.canRegister(0x2000000,4096));

    // Writer admission distinguishes idle, self-nested (the
    // experiment entered from inside a writer body) and a
    // foreign/leaked writer.
    assert(writerCase(0,0)==WriterCase::Idle);
    assert(writerAdmitted(0,0));
    assert(writerCase(1,1)==WriterCase::SelfNested);
    assert(writerAdmitted(1,1));
    assert(writerCase(2,2)==WriterCase::SelfNested);
    assert(writerCase(1,0)==WriterCase::ForeignOrLeak);
    assert(!writerAdmitted(1,0));
    assert(writerCase(2,1)==WriterCase::ForeignOrLeak);
    assert(!writerAdmitted(2,1));
    assert(writerCase(0,1)==WriterCase::ForeignOrLeak);
    std::puts("dsi_own_backing: PASS");
    return 0;
}
