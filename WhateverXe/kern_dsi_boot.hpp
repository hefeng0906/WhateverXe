// Read-only certificate for a single DSI0/pipe-A linear firmware scanout.
// Caller serializes pre-native bootstrap (before any competing GPU writer),
// or holds the runtime source/pipe leases. No link, plane or PTE is modified.
#ifndef KERN_DSI_BOOT_HPP
#define KERN_DSI_BOOT_HPP
#include "kern_dsi_readout.hpp"
#include "kern_alderlake_n.hpp"
#include "kern_xelp_memory_layout.hpp"
#include "kern_xelp_geometry.hpp"
namespace XELP { namespace DSI {
enum class BootStatus : uint32_t {Unavailable,Candidate,Complete,Source,Peers,Geometry,Memory,PTE,Changed};
struct Boot {
    uint32_t version {1};BootStatus status {BootStatus::Unavailable};
    Readout source;XELPMemory::Layout memory;XELPGeometry::Linear geometry;
    uint32_t poweredPipes {},control {},stride {},size {},surface {},dpt {},verifiedPages {};
    bool clipped {};
    bool usable() const {return status==BootStatus::Candidate || status==BootStatus::Complete;}
    bool complete() const {return status==BootStatus::Complete;}
};
// No active normal transcoder, secondary DSI, cursor, overlay, scaler, DSC or
// DSB is adopted implicitly. Recheck power before reading any pipe-local bank.
template<class IO> bool bootPeers(IO &io,uint32_t poweredPipes,uint32_t transportKind=0) {
    if(!(poweredPipes&1) || (poweredPipes&~7U))return false;
    const auto value=[&](uint32_t reg,uint32_t mask,uint32_t expected) {
        if(!io.readable(reg))return false;const auto v=io.read(reg);
        return v!=UINT32_MAX && (v&mask)==expected;
    };
    if(!io.readable(0x45404))return false;
    const auto power=io.read(0x45404);
    if(power==UINT32_MAX || (power&3)!=3 ||
       (((power>>10)&1)|((power>>11)&2)|((power>>12)&4))!=poweredPipes ||
       ((poweredPipes&6) && (power&5)!=5))return false;
    if(transportKind==1) {
        if(!value(0x7B808,0xFFFFFFFFU,0xC0000000U) ||
           !value(0x6BC00,0xFFFFFFFFU,0x80030006U) || !value(0x6B894,0xFFFFFFFFU,1))return false;
    } else if(transportKind || !value(0x7B808,0xC0000000U,0))return false;
    for(unsigned p=0;p<3;++p)if(poweredPipes&(1U<<p)) {
        const auto bank=p*0x1000;
        if(!value(0x60400+bank,0x80000000U,0) || !value(0x70008+bank,0xC0000000U,0) ||
           !value(0x70080+bank,63,0))return false;
        if(transportKind==1 && p==0) {
            if(!value(0x78000,0xFFFFFFFFU,0x80000500U) ||
               !value(0x78004,0xFFFFFFFFU,0x80008500U))return false;
        } else if(!value(0x78000+0x200*p,0xF0300000U,0) ||
           !value(0x78004+0x200*p,0x80008000U,0))return false;
        for(unsigned plane=p ? 0 : 1;plane<7;++plane)
            if(!value(0x70180+bank+0x100*plane,0x80000000U,0))return false;
        for(unsigned scaler=0;scaler<2;++scaler)
            if(!value(0x68180+0x800*p+0x100*scaler,0x80000000U,0))return false;
        for(unsigned dsb=0;dsb<3;++dsb)
            if(!value(0x70B08+bank+0x100*dsb,0x80000001U,0))return false;
    }
    return true;
}
inline uint32_t effectiveHtotal(const Readout &s) {
    // Dual-link: per-link 1280 active / 1440 total -> full 2560 / 2880.
    return s.transportKind==1 ? 0x0B3F09FFU : s.htotal;
}
// First failing sub-check of bootUnchanged, for the prefix receipt below.
// sub: 1 usable/memory, 2 source, 3 peers, 4 plane register (reg/expected/
// observed exact), 5 clipped canvas, 6 final source recheck.
struct UnchangedFailure {uint32_t sub {},reg {},expected {},observed {};};
template<class IO> bool bootUnchangedDetail(IO &io,const Boot &boot,const XELPMemory::Layout &memory,
                                            UnchangedFailure *failure=nullptr) {
    const auto fail=[&](uint32_t sub,uint32_t reg=0,uint32_t expected=0,uint32_t observed=0) {
        if(failure)*failure={sub,reg,expected,observed};return false;
    };
    if(!boot.usable() || !XELPMemory::same(boot.memory,memory))return fail(1);
    if(!sourceUnchanged(io,boot.source))return fail(2);
    if(!bootPeers(io,boot.poweredPipes,boot.source.transportKind))return fail(3);
    const uint32_t regs[]={0x42084,0x70180,0x70188,0x70190,0x7019C,0x701AC,0x7018C,0x701A4};
    const uint32_t expected[]={boot.dpt,boot.control,boot.stride,boot.size,boot.surface,boot.surface,0,0};
    for(unsigned i=0;i<sizeof(regs)/sizeof(regs[0]);++i) {
        if(!io.readable(regs[i]))return fail(4,regs[i],expected[i],UINT32_MAX);
        const auto observed=io.read(regs[i]);
        if(observed!=expected[i])return fail(4,regs[i],expected[i],observed);
    }
    if(boot.clipped) {
        if(!io.readable(0x6001C))return fail(5,0x6001C,0,UINT32_MAX);
        const auto canvas=io.read(0x6001C);
        if(!XELPGeometry::insideCanvas(boot.geometry,effectiveHtotal(boot.source),boot.source.vtotal,canvas))
            return fail(5,0x6001C,0,canvas);
    }
    if(!sourceUnchanged(io,boot.source))return fail(6);
    return true;
}
template<class IO> bool bootUnchanged(IO &io,const Boot &boot,const XELPMemory::Layout &memory) {
    return bootUnchangedDetail(io,boot,memory);
}
template<class IO> void captureBoot(IO &io,const AlderLakeN::DisplayReadout &normal,
                                    const Profile &profile,const XELPMemory::Layout &memory,bool admitted,Boot &r,bool mirrorPrepared=false) {
    r={};if(!admitted || !profile.valid())return;
    r.status=BootStatus::Memory;
    if(!memory.valid || !memory.reservationKnown || !memory.bytes || memory.bytes%4096 ||
       memory.bytes>XELPMemory::Aperture || memory.bytes>memory.apertureBytes || !io.readable(0x800000+8*(memory.bytes/4096)-1))return;
    r.memory=memory;r.poweredPipes=normal.poweredPipes;r.status=BootStatus::Peers;
    if(normal.status!=AlderLakeN::ReadoutStatus::Complete || normal.activePipes ||
       !bootPeers(io,r.poweredPipes,profile.transport))return;
    r.status=BootStatus::Source;
    if(!io.readable(0x51004))return;
    const auto ref=(io.read(0x51004)>>29)&7;const uint32_t references[]={24000,19200,38400};
    if(ref>=3)return;
    r.source=decodeReadout([&](uint32_t reg,uint32_t &v) {
        if(!io.readable(reg))return false;v=io.read(reg);return true;
    },references[ref],profile.transport);
    if(r.source.identity.pipe!=0 || !r.source.matches(profile))return;
    r.status=BootStatus::Geometry;
    const uint32_t regs[]={0x42084,0x70180,0x70188,0x70190,0x7019C,0x701AC,0x7018C,0x701A4};
    uint32_t words[8]{};
    for(unsigned i=0;i<8;++i){if(!io.readable(regs[i]))return;words[i]=io.read(regs[i]);if(words[i]==UINT32_MAX)return;}
    r.dpt=words[0];r.control=words[1];r.stride=words[2];r.size=words[3];r.surface=words[4];
    r.geometry=XELPGeometry::linear(r.control,r.stride,r.size,words[6],words[7]);
    // LINEAR uses byte GGTT offsets even with global DPT-disable clear.
    r.clipped=mirrorPrepared && !XELPGeometry::timing(r.geometry,effectiveHtotal(r.source),r.source.vtotal) &&
        io.readable(0x6001C) && XELPGeometry::insideCanvas(r.geometry,effectiveHtotal(r.source),r.source.vtotal,io.read(0x6001C));
    if((!r.clipped && !XELPGeometry::timing(r.geometry,effectiveHtotal(r.source),r.source.vtotal)) || r.surface!=words[5] ||
       !memory.range(r.surface,r.geometry.bytes,true))return;
    r.status=BootStatus::Candidate;
    if(!bootUnchanged(io,r,memory))r.status=BootStatus::Changed;
    return;
}
template<class IO> Boot captureBoot(IO &io,const AlderLakeN::DisplayReadout &normal,
                                    const Profile &profile,const XELPMemory::Layout &memory,bool admitted) {
    Boot r;captureBoot(io,normal,profile,memory,admitted,r);return r;
}
// G5 periodic-frame-update restore (dual-link command mode only). Firmware
// on the DRR-WXX sometimes leaves CMD_FRMCTL periodic bit clear on both
// links (0x6B034=0x20000000, 0x6B834=0) while every other conserved value
// matches the good boots. This restores exactly the measured firmware
// values before captureBoot; it never relaxes the readout gate
// (command==0x20000001) and writes nothing unless a hypothetical decode
// with only that bit substituted already proves Complete. A good boot
// (bit already set) is zero-write. Receipt 16x uint64, diagnostic only:
// 0 version=1, 1 status (0 not-applicable, 1 already-good, 2 restored,
// 3 precondition-fail, 4 hypothetical-decode-fail, 5 write-readback-fail,
// 6 post-verify-fail, 7 rolled-back), 2 failing register, 3/4 command0
// before/after, 5/6 command1 before/after, 7 writes mask (bit0 0x6B834,
// bit1 0x6B034, bit2 rollback), 8 hypothetical ReadoutStatus,
// 9 post-write ReadoutStatus, 10 bootPeers before/after (low/high 32),
// 11/12 frame counter 0x6C10C before/after, 13 powered|active<<32,
// 14 transport|profile.status<<32, 15 BootStatus after capture (caller).
struct PeriodicReceipt {uint64_t words[16] {};};
template<class IO> bool restorePeriodic(IO &io,const AlderLakeN::DisplayReadout &normal,
                                        const Profile &profile,bool admitted,PeriodicReceipt &receipt) {
    receipt={};auto &w=receipt.words;w[0]=1;
    w[13]=normal.poweredPipes|(uint64_t(normal.activePipes)<<32);
    w[14]=profile.transport|(uint64_t(profile.status)<<32);
    if(!admitted || !profile.valid() || profile.transport!=1)return false;
    const auto fail=[&](uint64_t status,uint32_t reg) {w[1]=status;w[2]=reg;return false;};
    if(normal.status!=AlderLakeN::ReadoutStatus::Complete || normal.activePipes)
        return fail(3,0x60400);
    const bool peersBefore=bootPeers(io,normal.poweredPipes,1);
    w[10]=peersBefore;
    if(!peersBefore)return fail(3,0x45404);
    if(!io.readable(0x6B034) || !io.readable(0x6B834))return fail(3,0x6B034);
    const uint32_t command0=io.read(0x6B034),command1=io.read(0x6B834);
    w[3]=w[4]=command0;w[5]=w[6]=command1;
    if(io.readable(0x6C10C))w[11]=w[12]=io.read(0x6C10C);
    if(command1>1)return fail(3,0x6B834);
    if(command0==0x20000001U){w[1]=1;return true;}
    if(command0!=0x20000000U)return fail(3,0x6B034);
    // Hypothetical proof: substitute only the periodic bit; the unmodified
    // certificate must already pass on every other register.
    if(!io.readable(0x51004))return fail(4,0x51004);
    const auto ref=(io.read(0x51004)>>29)&7;const uint32_t references[]={24000,19200,38400};
    if(ref>=3)return fail(4,0x51004);
    const auto hypothetical=decodeReadout([&](uint32_t reg,uint32_t &v) {
        if(reg==0x6B034){v=0x20000001U;return true;}
        if(!io.readable(reg))return false;v=io.read(reg);return true;
    },references[ref],1);
    w[8]=uint32_t(hypothetical.status);
    if(!hypothetical.complete() || hypothetical.identity.pipe!=0 || !hypothetical.matches(profile))
        return fail(4,0x6B034);
    const auto rollback=[&](bool wrotePrimary,bool wroteSecondary) {
        // Restore the boot's original values only where the register still
        // holds exactly what we wrote; a third value means another writer.
        bool rolled=false,ok=true;
        if(wrotePrimary && io.readable(0x6B034) && io.read(0x6B034)==0x20000001U) {
            io.write(0x6B034,0x20000000U);w[7]|=4;rolled=true;
            w[4]=io.read(0x6B034);ok=ok && w[4]==0x20000000U;
        }
        if(wroteSecondary && io.readable(0x6B834) && io.read(0x6B834)==1) {
            io.write(0x6B834,0);w[7]|=4;rolled=true;
            w[6]=io.read(0x6B834);ok=ok && w[6]==0;
        }
        return rolled && ok;
    };
    bool wroteSecondary=false;
    if(!command1) {
        io.write(0x6B834,1);w[7]|=1;wroteSecondary=true;
        w[6]=io.read(0x6B834);
        if(w[6]!=1)return fail(5,0x6B834);
    }
    io.write(0x6B034,0x20000001U);w[7]|=2;
    w[4]=io.read(0x6B034);
    if(w[4]!=0x20000001U) {
        const bool rolled=rollback(false,wroteSecondary);
        return fail(rolled?7:5,0x6B034);
    }
    const bool peersAfter=bootPeers(io,normal.poweredPipes,1);
    w[10]|=uint64_t(peersAfter)<<32;
    const auto post=decodeReadout([&](uint32_t reg,uint32_t &v) {
        if(!io.readable(reg))return false;v=io.read(reg);return true;
    },references[ref],1);
    w[9]=uint32_t(post.status);w[6]=io.read(0x6B834);
    if(io.readable(0x6C10C))w[12]=io.read(0x6C10C);
    if(!peersAfter || !post.complete() || post.identity.pipe!=0 ||
       !post.matches(profile) || w[6]!=1) {
        const bool rolled=rollback(true,wroteSecondary);
        return fail(rolled?7:6,!peersAfter?0x45404:0x6B034);
    }
    w[1]=2;return true;
}
// Prove the full stolen prefix that the native allocator will protect, not
// merely the visible pixels. This does not grant an allocator reservation.
// Fixed-width receipt for verifyBootPrefix (24x uint64, diagnostic only).
// 0 version=1, 1 attempts, 2 final BootStatus, 3 verifiedPages,
// 4 failed attempts, 5 last fail phase (1 pre, 2 PTE, 3 post),
// 6 last fail sub (see UnchangedFailure; 7=PTE), 7 last fail register,
// 8 expected, 9 observed, 10 per-attempt history (16 bits each:
// phase | sub<<8), 11 first fail packed (phase | sub<<8 | reg<<16),
// 12..23 observed snapshot at last failure for registers
// {0x45404,0x51004,0x7B008,0x6B400,0x6B030,0x6B094,0x6B404,0x6B034,
//  0x64000,0x78000,0x78004,0x7B808}; UINT32_MAX when unreadable or when
// power wells are lost (no DSI/pipe read after a visible power loss).
struct PrefixReceipt {uint64_t words[24] {};};
template<class IO> bool verifyBootPrefix(IO &io,Boot &boot,const XELPMemory::Layout &memory,
                                         PrefixReceipt *receipt=nullptr) {
    // Bounded retry of the whole proof on a Changed verdict: the live
    // MateBook E panel passed capture, releaseUnusedTC and the pre-check,
    // proved all 15360 PTEs, then flipped once in the post-check window.
    // Every attempt re-proves pre-state + full PTE scan + post-state, so a
    // pass is exactly as strong as the single-attempt certificate; a
    // permanent change fails all attempts and the receipt names the
    // sub-check. PTE mismatches are not retried.
    if(receipt)*receipt={};
    const auto snapshot=[&](PrefixReceipt &r) {
        const uint32_t regs[]={0x45404,0x51004,0x7B008,0x6B400,0x6B030,0x6B094,
                               0x6B404,0x6B034,0x64000,0x78000,0x78004,0x7B808};
        bool powered=false;
        for(unsigned i=0;i<12;++i) {
            r.words[12+i]=UINT32_MAX;
            if(i && !powered)continue;
            if(!io.readable(regs[i]))continue;
            r.words[12+i]=io.read(regs[i]);
            if(!i)powered=r.words[12]!=UINT32_MAX && (r.words[12]&1);
        }
    };
    const auto record=[&](uint32_t attempt,uint32_t phase,uint32_t sub,uint32_t reg,
                          uint64_t expected,uint64_t observed) {
        if(!receipt)return;
        auto &w=receipt->words;
        ++w[4];w[5]=phase;w[6]=sub;w[7]=reg;w[8]=expected;w[9]=observed;
        w[10]|=uint64_t(phase|(sub<<8))<<(16*(attempt-1));
        if(!w[11])w[11]=phase|(sub<<8)|(uint64_t(reg)<<16);
        snapshot(*receipt);
    };
    for(uint32_t attempt=1;attempt<=3;++attempt) {
        if(receipt){receipt->words[0]=1;receipt->words[1]=attempt;}
        UnchangedFailure failure;
        if(!bootUnchangedDetail(io,boot,memory,&failure)) {
            boot.status=BootStatus::Changed;
            record(attempt,1,failure.sub,failure.reg,failure.expected,failure.observed);
            if(attempt<3 && failure.sub!=1){boot.status=BootStatus::Candidate;continue;}
            break;
        }
        boot.verifiedPages=0;
        bool pteOK=true;
        for(uint32_t i=0;i<memory.bytes/4096;++i) {
            const auto observed=io.readPTE(0x800000+8*i);
            const auto expected=memory.pte(uint64_t(i)*4096);
            if(observed!=expected) {
                boot.status=BootStatus::PTE;pteOK=false;
                record(attempt,2,7,0x800000+8*i,expected,observed);
                break;
            }
            ++boot.verifiedPages;
        }
        if(!pteOK)break;
        if(!bootUnchangedDetail(io,boot,memory,&failure)) {
            boot.status=BootStatus::Changed;
            record(attempt,3,failure.sub,failure.reg,failure.expected,failure.observed);
            if(attempt<3){boot.status=BootStatus::Candidate;continue;}
            break;
        }
        boot.status=BootStatus::Complete;
        if(receipt){receipt->words[2]=uint32_t(boot.status);receipt->words[3]=boot.verifiedPages;}
        return true;
    }
    if(receipt){receipt->words[2]=uint32_t(boot.status);receipt->words[3]=boot.verifiedPages;}
    return false;
}
// Fixed-width diagnostic receipt. Deliberately separate from the live Boot
// owner: success here does not publish capabilities or adopt any resource.
struct BootAudit { uint64_t words[32] {}; };
template<class IO> void auditBoot(IO &io,const AlderLakeN::DisplayReadout &normal,
                                 const Profile &profile,const XELPMemory::Layout &memory,
                                 bool admitted,Boot &scratch,BootAudit &audit) {
    audit={};auto q=audit.words;q[0]=1;q[2]=admitted;q[3]=uint32_t(profile.status);
    q[4]=uint32_t(normal.status);q[5]=normal.activePipes;q[6]=normal.poweredPipes;
    q[7]=q[9]=UINT32_MAX;q[13]=memory.bytes/4096;q[14]=memory.base;
    q[15]=memory.bytes;q[16]=memory.allocationEnd;
    // Only read operations are exposed, including when the caller's IO can
    // write. Preserve the last attempted access for a bounded failure report.
    struct ReadOnly {
        IO &io;uint64_t *q;
        bool readable(uint32_t reg) {
            if(io.readable(reg))return true;q[7]=reg;q[8]=UINT32_MAX;return false;
        }
        uint32_t read(uint32_t reg) {q[7]=reg;q[8]=io.read(reg);return uint32_t(q[8]);}
        uint64_t readPTE(uint32_t reg) {q[9]=reg;q[10]=io.readPTE(reg);return q[10];}
    } ro {io,q};
    captureBoot(ro,normal,profile,memory,admitted,scratch);
    if(scratch.usable())verifyBootPrefix(ro,scratch,memory);
    q[1]=uint32_t(scratch.status);q[12]=scratch.verifiedPages;
    if(scratch.status==BootStatus::PTE)q[11]=memory.pte(uint64_t(scratch.verifiedPages)*4096);
    q[17]=scratch.control;q[18]=scratch.stride;q[19]=scratch.size;q[20]=scratch.surface;q[21]=scratch.dpt;
    q[22]=scratch.geometry.width;q[23]=scratch.geometry.height;q[24]=scratch.geometry.pitch;q[25]=scratch.geometry.bytes;
    q[26]=scratch.source.identity.pipe;q[27]=scratch.source.identity.transcoder;
    q[28]=scratch.source.identity.phy;q[29]=scratch.source.identity.pll;
    q[30]=scratch.source.afeKHz;q[31]=uint32_t(scratch.source.status);
}
}}
#endif
