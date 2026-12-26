// G23b/stage63a2 fork-owned GGTT backing (pre-veto).
//
// The donor scanout allocator (allocscanmem) is unreachable
// pre-veto: its owner (the registered accelerator) does not
// exist until Accepted registration, which the L2 veto
// deliberately blocks. This header is the pure logic for the
// owner-independent replacement: an IOBufferMemoryDescriptor
// whose pages are installed into a GGTT segment inside the
// already-reserved fixed SysMem window (the auxiliary/SysMem
// mechanism), pattern-filled and read back, then discarded
// back to the scratch page. No surface switch (63b), no
// display MMIO.
//
// Every fork-owned GGTT segment is registered in AllocTable
// before its first PTE is written. The table is consulted by
// the SysMem slot allocator and by the shared-reservation
// publication, so a segment held across the stage-64 Accepted
// crossing cannot be handed out again by the donor; discard
// unregisters it and recyclability is verified, not assumed.
#ifndef KERN_DSI_OWN_BACKING_HPP
#define KERN_DSI_OWN_BACKING_HPP
#include <stdint.h>
namespace XELP { namespace DSI { namespace OwnBacking {

// Tile-mode-3 Y geometry, computed by the fork (the donor
// owner's tile-mode field does not exist pre-veto; the format
// choice is ours and is recorded as such in the receipt).
struct Geometry {
    uint32_t columns {},rows {},pitch {},pages {};
    uint64_t bytes {};
    bool valid {};
};
inline Geometry geometry(uint32_t width,uint32_t height,
                         uint32_t tileMode) {
    Geometry g;
    if(!width || !height || width>8192 || height>8192 ||
       tileMode!=3)return g;
    g.columns=(width*4+127)/128;
    g.rows=(height+31)/32;
    g.pitch=g.columns*128;
    g.pages=g.columns*g.rows;
    g.bytes=uint64_t(g.pages)*4096;
    g.valid=g.columns && g.rows && g.bytes;
    return g;
}

// A segment is admissible only inside the fixed SysMem window
// that the shared reservation already withholds from the donor
// task allocator (segment end <= fixedPoolEnd <= aperture), so
// holding it across Accepted cannot collide with donor
// aperture allocation by construction; the table below covers
// the remaining fork-internal allocators (SysMem slots).
inline bool segmentAdmissible(uint64_t base,uint64_t bytes,
                              uint64_t windowBase,
                              uint64_t windowBytes,
                              uint64_t fixedPoolEnd,
                              uint64_t aperture) {
    return bytes && !(base&4095) && !(bytes&4095) &&
        !(windowBase&4095) && windowBytes &&
        base>=windowBase &&
        bytes<=windowBytes-(base-windowBase) &&
        base+bytes<=fixedPoolEnd && fixedPoolEnd<=aperture;
}

struct AllocTable {
    struct Entry {
        uint64_t base {},bytes {};
        uint32_t tag {},generation {};
        bool active {};
    };
    static constexpr unsigned Capacity=8;
    Entry entries[Capacity] {};
    uint32_t nextGeneration {1};

    bool overlaps(uint64_t base,uint64_t bytes,
                  uint32_t exceptGeneration=0) const {
        if(!bytes)return false;
        for(unsigned i=0;i<Capacity;++i) {
            const auto &e=entries[i];
            if(!e.active || e.generation==exceptGeneration)
                continue;
            if(base<e.base+e.bytes && e.base<base+bytes)
                return true;
        }
        return false;
    }
    bool canRegister(uint64_t base,uint64_t bytes) const {
        if(!bytes || (base&4095) || (bytes&4095) ||
           overlaps(base,bytes))return false;
        for(unsigned i=0;i<Capacity;++i)
            if(!entries[i].active)return true;
        return false;
    }
    // Returns the generation (>0) or 0 on refusal. Registration
    // must precede the first PTE write for the segment.
    uint32_t registerSegment(uint64_t base,uint64_t bytes,
                             uint32_t tag) {
        if(!canRegister(base,bytes))return 0;
        for(unsigned i=0;i<Capacity;++i) {
            auto &e=entries[i];
            if(e.active)continue;
            e.base=base;e.bytes=bytes;e.tag=tag;
            e.generation=nextGeneration++;
            if(!nextGeneration)nextGeneration=1;
            e.active=true;
            return e.generation;
        }
        return 0;
    }
    bool unregisterSegment(uint32_t generation,uint64_t base,
                           uint64_t bytes) {
        for(unsigned i=0;i<Capacity;++i) {
            auto &e=entries[i];
            if(!e.active || e.generation!=generation)continue;
            if(e.base!=base || e.bytes!=bytes)return false;
            e.active=false;e.base=0;e.bytes=0;e.tag=0;
            return true;
        }
        return false;
    }
    unsigned activeCount() const {
        unsigned n=0;
        for(unsigned i=0;i<Capacity;++i)
            if(entries[i].active)++n;
        return n;
    }
    bool registered(uint32_t generation,uint64_t base,
                    uint64_t bytes) const {
        for(unsigned i=0;i<Capacity;++i) {
            const auto &e=entries[i];
            if(e.active && e.generation==generation &&
               e.base==base && e.bytes==bytes)return true;
        }
        return false;
    }
};

// Native-writer admission for the pre-veto experiment. The old
// criterion (writers==0) can never pass when the experiment is
// entered from inside a writer body on the same thread (the
// caller is the writer). Admission is: every active writer is
// this thread's own nesting. Foreign writers, or a leaked
// writer whose enter never matched an exit on another thread,
// still fail. The receipt records total/own/other plus
// enter/exit totals so the two cases stay distinguishable.
enum class WriterCase : uint32_t {
    Idle=0,SelfNested=1,ForeignOrLeak=2
};
inline WriterCase writerCase(uint32_t total,uint32_t ownDepth) {
    if(!total && !ownDepth)return WriterCase::Idle;
    if(total==ownDepth)return WriterCase::SelfNested;
    return WriterCase::ForeignOrLeak;
}
inline bool writerAdmitted(uint32_t total,uint32_t ownDepth) {
    return writerCase(total,ownDepth)!=
        WriterCase::ForeignOrLeak;
}

} } }
#endif
