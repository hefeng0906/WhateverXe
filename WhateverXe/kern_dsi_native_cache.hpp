// Exact donor boot/active cache view. This is not a register-address translator or a
// restore/programming image: DSI mode/stop must use their own adapter. DP M/N,
// MSA, normal DDI function and unsupported HBLANK have no DSI counterpart here.
#ifndef KERN_DSI_NATIVE_CACHE_HPP
#define KERN_DSI_NATIVE_CACHE_HPP
#include "kern_dsi_boot.hpp"
namespace XELP { namespace DSI { namespace NativeCache {
struct View {
    uint32_t timing[6] {},source {},conf {},misc {},shift {},csc {},cursor {};
    uint32_t plane[6] {},scaler[3] {};
};
constexpr uint32_t PlaneRegisters[]={0x701A4,0x70180,0x701CC,0x70190,0x70188,0x7019C};
constexpr uint32_t PlaneAddressFields[]={0xA8,0x98,0x9C,0xB4,0xB0,0xB8};
constexpr uint32_t PlaneCacheFields[]={0x110,0x100,0x104,0x11C,0x118,0x120};
// G11 diagnostic detail for read/readActive: every sub-condition is
// recorded, production acceptance is unchanged. Word order (21):
// timing0..5, source, conf, misc, shift, csc, cursor, plane0..5,
// scaler0..2. Exact order (14): timing0,2,3,4,5, source, conf,
// cursor&63, plane0,1,3,4,5, scaler0 enable. readActive requires the
// first 7 exact items; the rest are recorded only (mask bits stay 0).
struct Detail {
    bool entryOk {},aOk {},bOk {},memcmpEq {},ok {};
    uint32_t wordFail[2] {},exactMask[2] {};
    uint32_t exactExpected[14] {},exactObserved[14] {};
    struct Unchanged {uint32_t kind {},sub {},reg {},expected {},observed {};} unchanged[4];
    uint32_t diffMask {};
    View a,b;
};
inline uint32_t viewWord(const View &v,unsigned i) {
    if(i<6)return v.timing[i];
    if(i==6)return v.source;if(i==7)return v.conf;if(i==8)return v.misc;
    if(i==9)return v.shift;if(i==10)return v.csc;if(i==11)return v.cursor;
    if(i<18)return v.plane[i-12];return v.scaler[i-18];
}
// Caller owns the FB and shared power locks. Take two bounded snapshots and
// publish no CPU cache field until both agree and the GOP certificate holds.
// Words are read only after the start unchanged proof passes (its power
// gate runs first), exactly as the original short-circuit order.
template<class IO> bool readDetail(IO &io,const Boot &boot,const XELPMemory::Layout *memory,
                                   uint32_t scaler,View &out,bool active,Detail *detail) {
    Detail local;Detail &d=detail ? *detail : local;d={};
    d.entryOk=boot.complete() && boot.source.identity.pipe==0 &&
        (!scaler || scaler==0x68180 || scaler==0x68280) && (active || memory);
    if(!d.entryOk)return false;
    const auto capture=[&](View &v,unsigned slot)->bool {
        auto &start=d.unchanged[slot*2],&finish=d.unchanged[slot*2+1];
        bool unchangedStart;
        if(active) {
            start.kind=2;unchangedStart=sourceUnchanged(io,boot.source);
            start.sub=unchangedStart?0:1;
        } else {
            UnchangedFailure failure;
            unchangedStart=bootUnchangedDetail(io,boot,*memory,&failure);
            start={1,failure.sub,failure.reg,failure.expected,failure.observed};
        }
        if(!unchangedStart)return false;
        const uint32_t regs[21]={0x6B000,0,0x6B008,0x6B00C,0x6B010,0x6B014,
            0x6001C,0x7B008,0x70030,0x6B028,0x4A480,0x70080,
            PlaneRegisters[0],PlaneRegisters[1],PlaneRegisters[2],
            PlaneRegisters[3],PlaneRegisters[4],PlaneRegisters[5],
            scaler,scaler?scaler-0x10:0,scaler?scaler-0xC:0};
        uint32_t words[21] {};
        for(unsigned i=0;i<21;++i) {
            if(i==1 || (i>=18 && !scaler))continue;
            if(!io.readable(regs[i])) {words[i]=UINT32_MAX;d.wordFail[slot]|=1U<<i;continue;}
            words[i]=io.read(regs[i]);
            if(words[i]==UINT32_MAX)d.wordFail[slot]|=1U<<i;
        }
        for(unsigned i=0;i<6;++i)v.timing[i]=words[i];
        v.source=words[6];v.conf=words[7];v.misc=words[8];v.shift=words[9];
        v.csc=words[10];v.cursor=words[11];
        for(unsigned i=0;i<6;++i)v.plane[i]=words[12+i];
        for(unsigned i=0;i<3;++i)v.scaler[i]=words[18+i];
        // PIPE_SRCSZ is full-width source size: dual-link per-link
        // htotal low half (1279) must present as 2559 (effectiveHtotal).
        const uint32_t expected[14]={boot.source.htotal,boot.source.hsync,
            boot.source.vtotal,v.timing[3],boot.source.vsync,
            (effectiveHtotal(boot.source)&65535)<<16 | (boot.source.vtotal&65535),
            boot.source.conf,0,0,boot.control,boot.size,boot.stride,
            boot.surface,0};
        const uint32_t observed[14]={v.timing[0],v.timing[2],v.timing[3],
            v.timing[4],v.timing[5],v.source,v.conf,v.cursor,v.plane[0],
            v.plane[1],v.plane[3],v.plane[4],v.plane[5],v.scaler[0]};
        const unsigned wordOf[14]={0,2,3,4,5,6,7,11,12,13,15,16,17,18};
        const unsigned required=active?7:14;
        bool exact=true;
        for(unsigned i=0;i<14;++i) {
            if(!slot) {d.exactExpected[i]=expected[i];d.exactObserved[i]=observed[i];}
            bool pass;
            if(i==7)pass=!(observed[i]&63);
            else if(i==13)pass=!(observed[i]&0x80000000U);
            else pass=observed[i]==expected[i];
            if(d.wordFail[slot]&(1U<<wordOf[i]))pass=false;
            if(i<required) {if(pass)d.exactMask[slot]|=1U<<i;else exact=false;}
        }
        bool unchangedEnd;
        if(active) {
            finish.kind=2;unchangedEnd=sourceUnchanged(io,boot.source);
            finish.sub=unchangedEnd?0:1;
        } else {
            UnchangedFailure failure;
            unchangedEnd=bootUnchangedDetail(io,boot,*memory,&failure);
            finish={1,failure.sub,failure.reg,failure.expected,failure.observed};
        }
        return !d.wordFail[slot] && exact && unchangedEnd;
    };
    d.aOk=capture(d.a,0);d.bOk=capture(d.b,1);
    for(unsigned i=0;i<21;++i)
        if(viewWord(d.a,i)!=viewWord(d.b,i))d.diffMask|=1U<<i;
    d.memcmpEq=!memcmp(&d.a,&d.b,sizeof(d.a));
    d.ok=d.aOk && d.bOk && d.memcmpEq;
    if(d.ok)out=d.a;
    return d.ok;
}
template<class IO> bool read(IO &io,const Boot &boot,const XELPMemory::Layout &memory,uint32_t scaler,View &out) {
    return readDetail(io,boot,&memory,scaler,out,false,nullptr);
}
// Once native backing is public, plane surfaces and cursor/color caches
// belong to ordinary native transactions. Check the retained DSI link and
// fixed source geometry, but do not require the obsolete GOP plane image.
template<class IO> bool readActive(IO &io,const Boot &boot,uint32_t scaler,View &out) {
    return readDetail(io,boot,nullptr,scaler,out,true,nullptr);
}
// Class sizes and actual path/plane/scaler associations are checked by the
// kernel adapter. Only cache words change; register addresses/ownership don't.
inline void publish(const View &v,void *path,void *plane,void *scaler) {
    const auto put=[](void *object,uint32_t offset,uint32_t value){memcpy(static_cast<uint8_t *>(object)+offset,&value,4);};
    for(unsigned i=0;i<6;++i)put(path,0x138+4*i,v.timing[i]);
    const uint32_t absent[]={0x12C,0x130,0x134,0x160,0x164,0x168,0x16C};
    for(auto offset:absent)put(path,offset,0);
    put(path,0x150,v.source);put(path,0x154,v.conf);put(path,0x158,v.misc);put(path,0x15C,v.shift);
    put(path,0x18C,v.csc);put(path,0x170,v.cursor&~0x8000U);
    for(unsigned i=0;i<6;++i)put(plane,PlaneCacheFields[i],v.plane[i]);
    if(scaler)for(unsigned i=0;i<3;++i)put(scaler,0x44+4*i,v.scaler[i]);
}
}}}
#endif
