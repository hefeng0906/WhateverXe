// Firmware profile, native boot/cache binding and resource qualification.
// Included only by kern_xe.cpp; retains its private owners and lock ordering.

void XE::publishDSILiveGate() {
    dsiLiveGate[0]=1;
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSILiveGate",dsiLiveGate,sizeof(dsiLiveGate));
}

void XE::publishDSIBindReceipt() {
    dsiBindReceipt[0]=1;
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIBindReceipt",dsiBindReceipt,sizeof(dsiBindReceipt));
}

// G14 graded-gate receipt publication. enter/complete/fail/noop
// only update member state under a single trylock and mark dirty;
// they never call setProperty, so they cannot deadlock or serialize
// the registry under a caller's FB mutex, DSIModeScope, c.lock or
// IRQ lock (the G13 lock-held publication risk). The admission
// decision is computed from the configured level alone and never
// depends on the trylock: a contended update is coalesced into the
// dirty flag plus the atomic totals, and the next flush publishes
// the latest state. flushDSIGateReceipt() is called only at known
// lock-free points; it trylocks the publish lock (held across the
// staging copy and setProperty so staging cannot be overwritten
// mid-read or published out of order), trylocks the receipt lock
// for the copy, releases it, then publishes. Any contention
// abandons the flush with dirty retained.
static void dsiGateSaturatingInc(uint64_t *counter) {
    uint64_t value=__atomic_load_n(counter,__ATOMIC_RELAXED);
    while(value<XELP::DSI::Gate::CounterCap &&
          !__atomic_compare_exchange_n(counter,&value,value+1,false,
              __ATOMIC_RELAXED,__ATOMIC_RELAXED)) {}
}

// Stage108 stack split: the G64-and-later receipt publication
// block lives in its own noinline frame so flushDSIGateReceipt
// stays inside the 2048-byte stack budget (CI199: 2184). Called
// only from flushDSIGateReceipt with dsiGatePublishLock held;
// lock ordering and publication order are unchanged.
__attribute__((noinline)) void XE::flushDSIG64Receipts(
        IORegistryEntry *root) {
    // Stage68 invoke receipt (32 words): [0]=1 [1]=flipInvoke
    // [2]=vblInvoke [3]=flipLastPipe [4]=flipLastMs
    // [5]=vblLastPipe [6]=vblLastMs [7]=regVbl [8]=regFlip
    // [9]=regOther [10]=regVblResult [11]=regFlipResult
    // [12]=regLastType [13]=setStateCalls
    // [14]=state|result<<32 [15]=setStateLastMs
    // [16..18]=flush snapshot per FB idx0..2 packed bits
    //   b0 vblFn0 b1 vblEn0 b2 vblFn1 b3 vblEn1 b4 flipFn0
    //   b5 flipEn0 b6 flipFn1 b7 flipEn1 b8 pipeMap[idx]!=0
    //   b16.. pipeMap[idx] FB index field (0x1DC) or ~0
    // [19]=controller present|classSize<<8
    // [20]=pipeMap present [21..23]=pipeMap FB idx per pipe
    // [24]=hookWord (bit i = hook i installed)
    // Stage69 expansion (192 words): [25..27]=all-8-service
    // snapshot per FB idx (service s entry e: fn bit s*4+e*2,
    // enabled bit s*4+e*2+1; order vbl,dci,mccs,pfit,sfit,
    // hdci,aud,aus) [28]=regSeq [29]=setStateSeq
    // [30]=modeSeq [31]=modeBranchLast
    // [32..127]=register ring 24x4 [128..151]=setState
    // ring 8x3 [152..175]=mode ring 8x3.
    // Stage70 publish sub-branch ring in the formerly idle
    // words: [176]=pubSeq [177]=last entry w0 copy (0 when
    // pubSeq=0) [178..191]=7 entries x2 words (w0/w1 layout
    // at dsiG70RecordPublish in backing.inc).
    // Member staging under dsiGatePublishLock (held for the
    // whole flush): a 192-word local would blow the stack
    // budget. Zeroed each flush to keep the local's semantics
    // (unfilled words publish as 0).
    uint64_t *inv=dsiG69InvokeStaging;
    memset(inv,0,sizeof(dsiG69InvokeStaging));inv[0]=2;
    inv[1]=__atomic_load_n(&dsiG68FlipInvoke,__ATOMIC_RELAXED);
    inv[2]=__atomic_load_n(&dsiG68VblInvoke,__ATOMIC_RELAXED);
    inv[3]=__atomic_load_n(&dsiG68FlipLastPipe,__ATOMIC_RELAXED);
    inv[4]=__atomic_load_n(&dsiG68FlipLastMs,__ATOMIC_RELAXED);
    inv[5]=__atomic_load_n(&dsiG68VblLastPipe,__ATOMIC_RELAXED);
    inv[6]=__atomic_load_n(&dsiG68VblLastMs,__ATOMIC_RELAXED);
    inv[7]=__atomic_load_n(&dsiG68RegVbl,__ATOMIC_RELAXED);
    inv[8]=__atomic_load_n(&dsiG68RegFlip,__ATOMIC_RELAXED);
    inv[9]=__atomic_load_n(&dsiG68RegOther,__ATOMIC_RELAXED);
    inv[10]=__atomic_load_n(&dsiG68RegVblResult,__ATOMIC_RELAXED);
    inv[11]=__atomic_load_n(&dsiG68RegFlipResult,__ATOMIC_RELAXED);
    inv[12]=__atomic_load_n(&dsiG68RegLastType,__ATOMIC_RELAXED);
    inv[13]=__atomic_load_n(&dsiG68SetState,__ATOMIC_RELAXED);
    inv[14]=__atomic_load_n(&dsiG68SetStateLast,__ATOMIC_RELAXED);
    inv[15]=__atomic_load_n(&dsiG68SetStateLastMs,__ATOMIC_RELAXED);
    inv[24]=__atomic_load_n(&dsiG68HookWord,__ATOMIC_RELAXED);
    inv[28]=__atomic_load_n(&dsiG69RegSeq,__ATOMIC_RELAXED);
    inv[29]=__atomic_load_n(&dsiG69SetStateSeq,__ATOMIC_RELAXED);
    inv[30]=__atomic_load_n(&dsiG69ModeSeq,__ATOMIC_RELAXED);
    inv[31]=__atomic_load_n(&dsiG69ModeBranch,__ATOMIC_RELAXED);
    for(unsigned i=0;i<96;++i)
        inv[32+i]=__atomic_load_n(&dsiG69RegHist[i],__ATOMIC_RELAXED);
    for(unsigned i=0;i<24;++i)
        inv[128+i]=__atomic_load_n(&dsiG69SetStateHist[i],__ATOMIC_RELAXED);
    for(unsigned i=0;i<24;++i)
        inv[152+i]=__atomic_load_n(&dsiG69ModeHist[i],__ATOMIC_RELAXED);
    inv[176]=__atomic_load_n(&dsiG70PubSeq,__ATOMIC_RELAXED);
    for(unsigned i=0;i<14;++i)
        inv[178+i]=__atomic_load_n(&dsiG70PubHist[i],__ATOMIC_RELAXED);
    if(inv[176])inv[177]=inv[178+((inv[176]-1)%7)*2];
    auto *ctl68=adlnTopologyController;
    const uint64_t ctlSize=ctl68 ?
        ctl68->getMetaClass()->getClassSize() : 0;
    inv[19]=(ctl68?1:0)|(ctlSize<<8);
    IOService **pipeMap68=nullptr;
    if(dsiPipeMap)
        pipeMap68=*reinterpret_cast<IOService ***>(dsiPipeMap);
    inv[20]=pipeMap68!=nullptr;
    for(unsigned i=0;i<3;++i) {
        uint64_t word=0xFFFFULL<<16;
        if(pipeMap68 && pipeMap68[i]) {
            word|=1ULL<<8;
            const uint32_t fbIdx=
                Display13FBMemory::field<uint32_t>(pipeMap68[i],0x1DC);
            word=(word&0xFFFFULL)|(uint64_t(fbIdx)<<16);
            inv[21+i]=fbIdx;
        } else inv[21+i]=0xFFFFFFFFULL;
        if(ctl68 && ctlSize>=0x1C20) {
            const auto *base=reinterpret_cast<const uint8_t *>(ctl68);
            for(unsigned e=0;e<2;++e) {
                const uint8_t *vbl=base+0xD8+i*0x210+e*0x28;
                const uint8_t *flip=base+0x1E0+i*0x210+e*0x28;
                if(*reinterpret_cast<const uintptr_t *>(vbl+0x10))
                    word|=1ULL<<(e*2);
                if(*reinterpret_cast<const uint32_t *>(vbl+0x28))
                    word|=1ULL<<(e*2+1);
                if(*reinterpret_cast<const uintptr_t *>(flip+0x10))
                    word|=1ULL<<(4+e*2);
                if(*reinterpret_cast<const uint32_t *>(flip+0x28))
                    word|=1ULL<<(4+e*2+1);
            }
        }
        if(ctl68 && ctlSize>=0x1C20) {
            const auto *base=reinterpret_cast<const uint8_t *>(ctl68);
            static const uint32_t svcOff[8]={0xD8,0x130,0x188,0x1E0,0x238,0x290,0x708,0x810};
            uint64_t svc=0;
            for(unsigned sv=0;sv<8;++sv) {
                const uint32_t stride=sv<6?0x210:0x58;
                for(unsigned e=0;e<2;++e) {
                    const uint8_t *ent=base+svcOff[sv]+i*stride+e*0x28;
                    if(*reinterpret_cast<const uintptr_t *>(ent+0x10))
                        svc|=1ULL<<(sv*4+e*2);
                    if(*reinterpret_cast<const uint32_t *>(ent+0x28))
                        svc|=1ULL<<(sv*4+e*2+1);
                }
            }
            inv[25+i]=svc;
        }
        inv[16+i]=word;
    }
    root->setProperty("WEX124InvokeReceipt",inv,
        sizeof(dsiG69InvokeStaging));
    memcpy(dsiG75PlaneStaging,dsiG75Plane,sizeof(dsiG75PlaneStaging));
    root->setProperty("WEX124PlaneReceipt",dsiG75PlaneStaging,
        sizeof(dsiG75PlaneStaging));
    memcpy(dsiG79DscStaging,dsiG79Dsc,sizeof(dsiG79DscStaging));
    root->setProperty("WEX124PpsReceipt",dsiG79DscStaging,
        sizeof(dsiG79DscStaging));
    memcpy(dsiG99BtaStaging,dsiG99Bta,sizeof(dsiG99BtaStaging));
    root->setProperty("WEX124BtaReceipt",dsiG99BtaStaging,
        sizeof(dsiG99BtaStaging));
    // Stage91: fill Hs IRQ/flipSeq overlay at flush only
    // (existing publisher path; no hot-path setProperty).
    // Atomic diagnostic snapshot, same as G64 IRQ words.
    {
        auto &st91=display13FBIRQ.state;
        uint64_t *h91=dsiG99Hs;
        __atomic_store_n(&h91[13],__atomic_load_n(
            &dsiG75FlipSeq,__ATOMIC_RELAXED),__ATOMIC_RELAXED);
        __atomic_store_n(&h91[14],__atomic_load_n(
            &st91.interrupts,__ATOMIC_RELAXED),__ATOMIC_RELAXED);
        for(unsigned i91=0;i91<3;++i91) {
            __atomic_store_n(&h91[15+i91*2],__atomic_load_n(
                &st91.vblanks[i91],__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
            __atomic_store_n(&h91[16+i91*2],__atomic_load_n(
                &st91.flips[i91],__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
        }
        __atomic_store_n(&h91[21],__atomic_load_n(
            &st91.underruns[0],__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&h91[22],__atomic_load_n(
            &st91.dsbErrors[0],__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&h91[30],uint64_t(st91.enabled)|
            (uint64_t(st91.faulted)<<8)|
            (uint64_t(st91.active)<<16)|
            (uint64_t(st91.configured)<<24),__ATOMIC_RELAXED);
        __atomic_store_n(&h91[31],124,__ATOMIC_RELAXED);
    }
    memcpy(dsiG99HsStaging,dsiG99Hs,sizeof(dsiG99HsStaging));
    root->setProperty("WEX124HsReceipt",dsiG99HsStaging,
        sizeof(dsiG99HsStaging));
    memcpy(dsiG99PixelStaging,dsiG99Pixel,
        sizeof(dsiG99PixelStaging));
    root->setProperty("WEX124PixelReceipt",dsiG99PixelStaging,
        sizeof(dsiG99PixelStaging));
    // Stage95: collect-softening evidence in Phys spare
    // [15]=collectFailures [16]=foreign|foreignMasked<<32
    // [17]=foreignMaskedCount|softSkips<<32
    // [18]=firstFailure|failureBits<<32 [31]=123.
    // faulted stays in Hs[30]; flush-only, no hot path.
    {
        auto &st99=display13FBIRQ.state;uint64_t *p99=dsiG99Phys;
        __atomic_store_n(&p99[15],__atomic_load_n(
            &st99.collectFailures,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&p99[16],uint64_t(st99.foreign)|
            (uint64_t(st99.foreignMasked)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[17],__atomic_load_n(
            &st99.foreignMaskedCount,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.softSkips,__ATOMIC_RELAXED)<<32),
            __ATOMIC_RELAXED);
        __atomic_store_n(&p99[18],
            uint64_t(static_cast<uint32_t>(st99.firstFailure))|
            (uint64_t(st99.failureBits)<<32),__ATOMIC_RELAXED);
        // Stage101 fallback evidence [19..24]:
        // [19]=armed|hw<<32 [20]=soft|softStale<<32
        // [21]=surf|surflive<<32 [22]=planeCtl|depth<<32
        // [23]=maxDepth|softLive<<32
        // [24]=wouldSoft|depthHighWater(maxDepth)<<32.
        __atomic_store_n(&p99[19],__atomic_load_n(
            &st99.pendingArmed,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.hwCompletions,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[20],__atomic_load_n(
            &st99.softCompletions,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.softSurfStale,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[21],uint64_t(st99.lastSurf)|
            (uint64_t(st99.lastSurflive)<<32),
            __ATOMIC_RELAXED);
        __atomic_store_n(&p99[22],uint64_t(st99.lastPlaneCtl)|
            (__atomic_load_n(&st99.pendingDepth,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[23],__atomic_load_n(
            &st99.maxDepth,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.softSurfLive,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[24],__atomic_load_n(
            &st99.wouldSoft,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.maxDepth,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        // Stage115 presentation evidence [25..30]:
        // [25]=presentSubmits|overwriteLive<<32
        // [26]=pendingOnSubmit|holdLatch<<32
        // [27]=earlyForced|dslMin<<32
        // [28]=dslMax|armedFrmcount<<32
        // [29]=surfA|surfB<<32
        // [30]=surfliveLast|maxFlipExecUs<<32.
        __atomic_store_n(&p99[25],__atomic_load_n(
            &st99.presentSubmits,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.overwriteLive,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[26],__atomic_load_n(
            &st99.pendingOnSubmit,__ATOMIC_RELAXED)|
            (__atomic_load_n(&st99.holdLatch,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[27],__atomic_load_n(
            &st99.earlyForced,__ATOMIC_RELAXED)|
            (uint64_t(__atomic_load_n(&st99.dslMin,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[28],
            uint64_t(__atomic_load_n(&st99.dslMax,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st99.armedFrmcount,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[29],
            uint64_t(__atomic_load_n(&st99.surfA,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st99.surfB,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[30],
            uint64_t(__atomic_load_n(&st99.surfliveLast,
                __ATOMIC_RELAXED))|
            (__atomic_load_n(&st99.maxFlipExecUs,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&p99[31],124,__ATOMIC_RELAXED);
    }
    memcpy(dsiG99PhysStaging,dsiG99Phys,
        sizeof(dsiG99PhysStaging));
    root->setProperty("WEX124PhysReceipt",dsiG99PhysStaging,
        sizeof(dsiG99PhysStaging));
    // Stage121 BkltReceipt 64 words: [0]=1
    // [1]=presentSubmits [2]=overwriteLive
    // [3]=pendingOnSubmit [4]=holdLatch [5]=earlyForced
    // [6]=softCompletions [7]=softSurfLive
    // [8]=softSurfStale [9]=hwCompletions
    // [10]=pendingArmed [11]=pendingDepth [12]=maxDepth
    // [13]=wouldSoft [14]=dslMin|dslMax<<32
    // [15]=surfA|surfB<<32 [16]=surfliveLast|armedFrmcount<<32
    // [17]=maxFlipExecUs [18]=vblanks0 [19]=flips0
    // [20]=flipSeq [21]=bkltState [22]=bkltOutcome
    // [23]=bkltLevel [26]=bkltExtra [27]=bkltCredits
    // [24]=syncFrmctlPreA|preC<<32 (latest guard FRMCTL pre)
    // [25]=syncFrmctlPostA|postC<<32 [28]=getBkltCalls
    // [29]=getDonorOk|getSynth<<32 [30]=getLastResult|value<<32
    // [31]=123 [32]=attrGetSeq [33..40]=attrGetRing
    // [41]=attrSetSeq [42..49]=attrSetRing, packed
    // attr|resultLow8<<32|conn<<40|valueLow16<<44.
    // [50]=identitySets|identityPresent<<32 (stage118).
    // [51]=matchCalls [52]=matchInputs [53]=matchRange
    // [54]=matchOutcome [55]=matchUidText
    // [56]=matchProviderText (stage120 profile match, layout
    // in kern_backlight_profile.hpp). Flush-only.
    {
        auto &st119=display13FBIRQ.state;
        uint64_t *pr=dsiG121Bklt;
        __atomic_store_n(&pr[0],1,__ATOMIC_RELAXED);
        __atomic_store_n(&pr[1],__atomic_load_n(
            &st119.presentSubmits,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[2],__atomic_load_n(
            &st119.overwriteLive,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[3],__atomic_load_n(
            &st119.pendingOnSubmit,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[4],__atomic_load_n(
            &st119.holdLatch,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[5],__atomic_load_n(
            &st119.earlyForced,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[6],__atomic_load_n(
            &st119.softCompletions,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[7],__atomic_load_n(
            &st119.softSurfLive,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[8],__atomic_load_n(
            &st119.softSurfStale,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[9],__atomic_load_n(
            &st119.hwCompletions,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[10],__atomic_load_n(
            &st119.pendingArmed,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[11],__atomic_load_n(
            &st119.pendingDepth,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[12],__atomic_load_n(
            &st119.maxDepth,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[13],__atomic_load_n(
            &st119.wouldSoft,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[14],
            uint64_t(__atomic_load_n(&st119.dslMin,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st119.dslMax,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[15],
            uint64_t(__atomic_load_n(&st119.surfA,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st119.surfB,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[16],
            uint64_t(__atomic_load_n(&st119.surfliveLast,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st119.armedFrmcount,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[17],__atomic_load_n(
            &st119.maxFlipExecUs,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[18],__atomic_load_n(
            &st119.vblanks[0],__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[19],__atomic_load_n(
            &st119.flips[0],__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[20],__atomic_load_n(
            &dsiG75FlipSeq,__ATOMIC_RELAXED),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[21],__atomic_load_n(
            &st119.bkltState,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[22],__atomic_load_n(
            &st119.bkltOutcome,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[23],__atomic_load_n(
            &st119.bkltLevel,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[26],__atomic_load_n(
            &st119.bkltExtra,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[27],__atomic_load_n(
            &st119.bkltCredits,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[24],
            uint64_t(__atomic_load_n(&st119.syncFrmctlPreA,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st119.syncFrmctlPreC,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[25],
            uint64_t(__atomic_load_n(&st119.syncFrmctlPostA,
                __ATOMIC_RELAXED))|
            (uint64_t(__atomic_load_n(&st119.syncFrmctlPostC,
                __ATOMIC_RELAXED))<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[28],__atomic_load_n(
            &st119.getBkltCalls,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[29],
            __atomic_load_n(&st119.getBkltDonorOk,
                __ATOMIC_RELAXED)|
            (__atomic_load_n(&st119.getBkltSynth,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[30],__atomic_load_n(
            &st119.getBkltLast,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[31],124,__ATOMIC_RELAXED);
        __atomic_store_n(&pr[32],__atomic_load_n(
            &st119.attrGetSeq,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        for(unsigned i=0;i<8;++i)
            __atomic_store_n(&pr[33+i],__atomic_load_n(
                &st119.attrGetRing[i],__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
        __atomic_store_n(&pr[41],__atomic_load_n(
            &st119.attrSetSeq,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        for(unsigned i=0;i<8;++i)
            __atomic_store_n(&pr[42+i],__atomic_load_n(
                &st119.attrSetRing[i],__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
        __atomic_store_n(&pr[50],
            __atomic_load_n(&dsiIdentitySets,__ATOMIC_RELAXED)|
            (__atomic_load_n(&dsiIdentityPresent,
                __ATOMIC_RELAXED)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&pr[51],__atomic_load_n(
            &XeBacklightProfile::matchCalls,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[52],__atomic_load_n(
            &XeBacklightProfile::matchInputs,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[53],__atomic_load_n(
            &XeBacklightProfile::matchRange,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[54],__atomic_load_n(
            &XeBacklightProfile::matchOutcome,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[55],__atomic_load_n(
            &XeBacklightProfile::matchUidText,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        __atomic_store_n(&pr[56],__atomic_load_n(
            &XeBacklightProfile::matchProviderText,__ATOMIC_RELAXED),
            __ATOMIC_RELAXED);
        // Stage124 read-only census [57..79]:
        // [57]=samples|guardFails<<32 [58]=firstMs
        // [59]=lastMs [60]=frmcountFirst|frmcountLast<<32
        // [61]=vblanksFirst [62]=vblanksLast
        // [63]=gammaMode first|last<<32
        // [64]=gammaMode min|max<<32
        // [65]=gammaChanged|cscChanged<<32
        // [66]=cscMode first|last<<32 [67]=csc min|max<<32
        // [68]=planeColor first|last<<32
        // [69]=plane min|max<<32
        // [70]=planeChanged|coeffChanged<<32
        // [71]=coeff0 first|last<<32
        // [72]=offset0 first|last<<32
        // [73]=postIdx|postData<<32 (latest)
        // [74]=preIdx|preData<<32 (latest)
        // [75]=postDataChanged|preDataChanged<<32
        // [76]=frmctlAsymBit0|asymBit31<<32
        // [77]=frmctlA|frmctlC<<32 (latest)
        // [78]=censusDslMin|dslMax<<32
        // [79]=bottomColor first|last<<32.
        {
            auto pair32=[](uint32_t a,uint32_t b){
                return uint64_t(a)|(uint64_t(b)<<32);};
            __atomic_store_n(&pr[57],pair32(
                uint32_t(__atomic_load_n(&dsiCensusSamples,
                    __ATOMIC_RELAXED)),
                uint32_t(__atomic_load_n(&dsiCensusGuardFails,
                    __ATOMIC_RELAXED))),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[58],__atomic_load_n(
                &dsiCensusFirstMs,__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
            __atomic_store_n(&pr[59],__atomic_load_n(
                &dsiCensusLastMs,__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
            __atomic_store_n(&pr[60],pair32(
                __atomic_load_n(&dsiCensusFrmFirst,
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusFrmLast,
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[61],__atomic_load_n(
                &dsiCensusVblanksFirst,__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
            __atomic_store_n(&pr[62],__atomic_load_n(
                &dsiCensusVblanksLast,__ATOMIC_RELAXED),
                __ATOMIC_RELAXED);
            // gamma [63..64], csc [66..67], plane [68..69];
            // changed counts ride [65] and [70] below.
            static const unsigned censusSlot[3]={63,66,68};
            for(unsigned i=0;i<3;++i) {
                __atomic_store_n(&pr[censusSlot[i]],pair32(
                    __atomic_load_n(&dsiCensusFirst[i],
                        __ATOMIC_RELAXED),
                    __atomic_load_n(&dsiCensusLast[i],
                        __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
                __atomic_store_n(&pr[censusSlot[i]+1],pair32(
                    __atomic_load_n(&dsiCensusMin[i],
                        __ATOMIC_RELAXED),
                    __atomic_load_n(&dsiCensusMax[i],
                        __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            }
            __atomic_store_n(&pr[65],pair32(
                __atomic_load_n(&dsiCensusChanged[0],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusChanged[1],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[70],pair32(
                __atomic_load_n(&dsiCensusChanged[2],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusAuxChanged[0],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[71],pair32(
                __atomic_load_n(&dsiCensusAuxFirst[0],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusAuxLast[0],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[72],pair32(
                __atomic_load_n(&dsiCensusAuxFirst[1],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusAuxLast[1],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[73],pair32(
                __atomic_load_n(&dsiCensusPal[0],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusPal[1],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[74],pair32(
                __atomic_load_n(&dsiCensusPal[2],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusPal[3],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[75],pair32(
                __atomic_load_n(&dsiCensusPalChanged[0],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusPalChanged[1],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[76],pair32(
                __atomic_load_n(&dsiCensusAsym0,
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusAsym31,
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[77],pair32(
                __atomic_load_n(&dsiCensusFrmctlA,
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusFrmctlC,
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[78],pair32(
                __atomic_load_n(&dsiCensusDslMin,
                    __ATOMIC_RELAXED),
                __ATOMIC_load_n(&dsiCensusDslMax,
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
            __atomic_store_n(&pr[79],pair32(
                __atomic_load_n(&dsiCensusAuxFirst[2],
                    __ATOMIC_RELAXED),
                __atomic_load_n(&dsiCensusAuxLast[2],
                    __ATOMIC_RELAXED)),__ATOMIC_RELAXED);
        }
    }
    memcpy(dsiG121BkltStaging,dsiG121Bklt,
        sizeof(dsiG121BkltStaging));
    root->setProperty("WEX124BkltReceipt",
        dsiG121BkltStaging,sizeof(dsiG121BkltStaging));
    memcpy(dsiG99CursorStaging,dsiG99Cursor,
        sizeof(dsiG99CursorStaging));
    root->setProperty("WEX124CursorReceipt",dsiG99CursorStaging,
        sizeof(dsiG99CursorStaging));
}

__attribute__((noinline)) void XE::flushDSIGateReceipt() {
    if(!__atomic_load_n(&dsiGateDirty,__ATOMIC_ACQUIRE))return;
    if(__sync_lock_test_and_set(&dsiGatePublishLock,1))return;
    if(__sync_lock_test_and_set(&dsiGateLock,1)) {
        __sync_lock_release(&dsiGatePublishLock);return;
    }
    // Clear dirty before releasing the receipt lock: an update that
    // lands after the copy re-marks dirty and is published by the
    // next flush, never silently folded into this staging.
    __atomic_store_n(&dsiGateDirty,0U,__ATOMIC_RELEASE);
    memcpy(dsiGateStaging,dsiGateReceipt,sizeof(dsiGateStaging));
    memcpy(dsiGateStagingExt,dsiGateReceiptExt,sizeof(dsiGateStagingExt));
    memcpy(dsiG15TraceStaging,dsiG15Trace,sizeof(dsiG15TraceStaging));
    // G16 receipt is one-shot and immutable once valid (release
    // store after the fill), so this copy needs no extra lock.
    const bool g16Valid=__atomic_load_n(&dsiG16Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g16Valid)
        memcpy(dsiG16Staging,dsiG16Receipt,sizeof(dsiG16Staging));
    const bool g17Valid=__atomic_load_n(&dsiG17Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g17Valid)
        memcpy(dsiG17Staging,dsiG17Receipt,sizeof(dsiG17Staging));
    const bool g18Valid=__atomic_load_n(&dsiG18Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g18Valid)
        memcpy(dsiG18Staging,dsiG18Receipt,sizeof(dsiG18Staging));
    const bool g20Valid=__atomic_load_n(&dsiG20Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g20Valid)
        memcpy(dsiG20Staging,dsiG20Receipt,sizeof(dsiG20Staging));
    const bool g21Valid=__atomic_load_n(&dsiG21Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g21Valid)
        memcpy(dsiG21Staging,dsiG21Receipt,sizeof(dsiG21Staging));
    const bool g22Valid=__atomic_load_n(&dsiG22Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g22Valid)
        memcpy(dsiG22Staging,dsiG22Receipt,sizeof(dsiG22Staging));
    const bool g23Valid=__atomic_load_n(&dsiG23Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g23Valid)
        memcpy(dsiG23Staging,dsiG23Receipt,sizeof(dsiG23Staging));
    const bool g64Valid=__atomic_load_n(&dsiG64Valid,
        __ATOMIC_ACQUIRE)!=0;
    if(g64Valid) {
        memcpy(dsiG64Staging,dsiG64Receipt,sizeof(dsiG64Staging));
        dsiG64Staging[4]=__atomic_load_n(&dsiG64PcodeGroups,
            __ATOMIC_RELAXED);
        dsiG64Staging[5]=__atomic_load_n(&dsiG64PcodeDataCount,
            __ATOMIC_RELAXED);
        for(unsigned i=0;i<4;++i)
            dsiG64Staging[6+i]=uint64_t(dsiG64PcodeData[2*i])|
                (uint64_t(dsiG64PcodeData[2*i+1])<<32);
        dsiG64Staging[10]=__atomic_load_n(&dsiG64PcodeDeviant,
            __ATOMIC_RELAXED);
        dsiG64Staging[11]=__atomic_load_n(
            &dsiG64PcodeWindowPassed,__ATOMIC_RELAXED);
        dsiG64Staging[12]=__atomic_load_n(
            &dsiG64PcodeCmd8Blocked,__ATOMIC_RELAXED);
        dsiG64Staging[13]=__atomic_load_n(&dsiG64Heartbeat,
            __ATOMIC_RELAXED);
        dsiG64Staging[14]=__atomic_load_n(&dsiG64LastAction,
            __ATOMIC_RELAXED);
        dsiG64Staging[15]=__atomic_load_n(&dsiGateBlockTotal,
            __ATOMIC_RELAXED);
        dsiG64Staging[16]=__atomic_load_n(&dsiGateNoopTotal,
            __ATOMIC_RELAXED);
        dsiG64Staging[17]=__atomic_load_n(&dsiGateCounters[7],
            __ATOMIC_RELAXED);
        dsiG64Staging[18]=__atomic_load_n(&dsiGateCounters[2],
            __ATOMIC_RELAXED);
        dsiG64Staging[19]=__atomic_load_n(&dsiGateCounters[0],
            __ATOMIC_RELAXED)+__atomic_load_n(&dsiGateCounters[1],
            __ATOMIC_RELAXED);
        dsiG64Staging[20]=__atomic_load_n(&dsiGateCounters[3],
            __ATOMIC_RELAXED)+__atomic_load_n(&dsiGateCounters[4],
            __ATOMIC_RELAXED)+__atomic_load_n(&dsiGateCounters[5],
            __ATOMIC_RELAXED)+__atomic_load_n(&dsiGateCounters[6],
            __ATOMIC_RELAXED);
        for(unsigned i=0;i<4;++i)
            dsiG64Staging[21+i]=__atomic_load_n(&dsiG64FirstMs[i],
                __ATOMIC_RELAXED);
        // Stage64d overlay (record-only): publisher/accel/entry/IRQ.
        dsiG64Staging[25]=__atomic_load_n(&dsiG64Publisher,
            __ATOMIC_RELAXED);
        auto *ctl=adlnTopologyController;
        dsiG64Staging[26]=ctl && ctl->getMetaClass()->
            getClassSize()>=0x1C20 &&
            Display13FBMemory::field<uintptr_t>(ctl,0xC0)!=0;
        dsiG64Staging[27]=__atomic_load_n(&dsiG64AccelEver,
            __ATOMIC_RELAXED);
        dsiG64Staging[28]=__atomic_load_n(&dsiG64AccelFirstMs,
            __ATOMIC_RELAXED);
        dsiG64Staging[29]=__atomic_load_n(&adlnSharedOwner,
            __ATOMIC_ACQUIRE)!=nullptr;
        dsiG64Staging[30]=__atomic_load_n(&dsiG64LastEntry,
            __ATOMIC_RELAXED);
        uint64_t entryTotal=0;
        for(unsigned i=0;i<16;++i) {
            dsiG64Staging[32+i]=__atomic_load_n(
                &dsiG64EntryEnter[i],__ATOMIC_RELAXED);
            entryTotal+=dsiG64Staging[32+i];
            dsiG64Staging[48+i]=__atomic_load_n(
                &dsiG64EntryExit[i],__ATOMIC_RELAXED);
            dsiG64Staging[64+i]=__atomic_load_n(
                &dsiG64EntryFirstMs[i],__ATOMIC_RELAXED);
        }
        dsiG64Staging[31]=entryTotal;
        // IRQ counters are mutated under the IRQ lock in collect;
        // atomic loads here are a diagnostic snapshot only (no
        // lock taken inside the gate lock, no MMIO read).
        auto &irq=display13FBIRQ;auto &st=irq.state;
        const uint64_t irqNow[12]={
            __atomic_load_n(&st.interrupts,__ATOMIC_RELAXED),
            __atomic_load_n(&st.vblanks[0],__ATOMIC_RELAXED),
            __atomic_load_n(&st.flips[0],__ATOMIC_RELAXED),
            __atomic_load_n(&st.underruns[0],__ATOMIC_RELAXED),
            __atomic_load_n(&st.dsbErrors[0],__ATOMIC_RELAXED),
            __atomic_load_n(&st.collectFailures,__ATOMIC_RELAXED),
            st.foreign,st.rawOr[0],
            __atomic_load_n(&irq.processIRQEntries,
                __ATOMIC_RELAXED),
            __atomic_load_n(&irq.processDEEntries,
                __ATOMIC_RELAXED),
            __atomic_load_n(&irq.configureVBLRequests,
                __ATOMIC_RELAXED),
            __atomic_load_n(&irq.configureVBLSuppressed,
                __ATOMIC_RELAXED)};
        for(unsigned i=0;i<12;++i) {
            const uint64_t base=__atomic_load_n(&dsiG64IrqBase[i],
                __ATOMIC_RELAXED);
            dsiG64Staging[80+i]=i>=6 && i<=7 ? irqNow[i] :
                irqNow[i]>=base ? irqNow[i]-base : 0;
        }
        dsiG64Staging[92]=uint64_t(st.enabled)|
            (uint64_t(st.faulted)<<8)|(uint64_t(st.active)<<16)|
            (uint64_t(st.configured)<<24);
        const uint64_t hb=dsiG64Staging[13];
        dsiG64Staging[93]=hb>=dsiG64Staging[25] ?
            hb-dsiG64Staging[25] : 0;
        // Stage64e overlay: newUserClient admission + started/
        // registered sampling (record-only).
        dsiG64Staging[94]=__atomic_load_n(&dsiG64ClientCalls,
            __ATOMIC_RELAXED);
        dsiG64Staging[95]=__atomic_load_n(&dsiG64ClientLast,
            __ATOMIC_RELAXED);
        dsiG64Staging[96]=__atomic_load_n(&dsiG64ClientFirstMs,
            __ATOMIC_RELAXED);
        dsiG64Staging[97]=__atomic_load_n(&dsiG64ClientLastMs,
            __ATOMIC_RELAXED);
        dsiG64Staging[98]=__atomic_load_n(&dsiG64StartedFirstMs,
            __ATOMIC_RELAXED);
        dsiG64Staging[99]=__atomic_load_n(
            &dsiG64RegisteredFirstMs,__ATOMIC_RELAXED);
        dsiG64Staging[100]=__atomic_load_n(
            &framebufferStartedController,__ATOMIC_ACQUIRE)!=nullptr;
        dsiG64Staging[101]=ctl && ctl->getMetaClass()->
            getClassSize()>=0x1C20 &&
            Display13FBMemory::field<uintptr_t>(ctl,0x1BF8)!=0;
        // Stage64g overlay: service publication + setAttribute
        // identity + AGDC register/callback (record-only).
        dsiG64Staging[102]=__atomic_load_n(&dsiG64SvcCtl,
            __ATOMIC_RELAXED);
        dsiG64Staging[103]=__atomic_load_n(&dsiG64SvcProvider,
            __ATOMIC_RELAXED);
        dsiG64Staging[104]=__atomic_load_n(&dsiG64SetAttrLast,
            __ATOMIC_RELAXED);
        dsiG64Staging[105]=__atomic_load_n(
            &dsiG64SetAttrLastResult,__ATOMIC_RELAXED);
        dsiG64Staging[106]=__atomic_load_n(&dsiG64SetAttrLastMs,
            __ATOMIC_RELAXED);
        dsiG64Staging[107]=__atomic_load_n(&dsiG64SetAttrFirst,
            __ATOMIC_RELAXED);
        dsiG64Staging[108]=__atomic_load_n(&dsiG64AgdcCbCalls,
            __ATOMIC_RELAXED);
        dsiG64Staging[109]=__atomic_load_n(&dsiG64AgdcCbLast,
            __ATOMIC_RELAXED);
        dsiG64Staging[110]=__atomic_load_n(&dsiG64AgdcRegCalls,
            __ATOMIC_RELAXED)|
            (__atomic_load_n(&dsiG64AgdcRegLast,
                __ATOMIC_RELAXED)<<32);
        dsiG64Staging[111]=__atomic_load_n(&dsiG64SvcSamples,
            __ATOMIC_RELAXED);
        // Stage64h overlay: first-seen phase latches.
        for(unsigned i=0;i<6;++i)
            dsiG64Staging[112+i]=__atomic_load_n(
                &dsiG64SvcFirstMs[i],__ATOMIC_RELAXED);
        dsiG64Staging[118]=__atomic_load_n(
            &dsiG64SetAttrFirstMs,__ATOMIC_RELAXED);
        dsiG64Staging[119]=__atomic_load_n(
            &dsiG64PhasePrinted,__ATOMIC_RELAXED);
        // Stage64i overlay: guarded FB publication attempt.
        dsiG64Staging[120]=__atomic_load_n(&dsiG64AttachWord,
            __ATOMIC_RELAXED);
        dsiG64Staging[121]=__atomic_load_n(&dsiG64AttachMs,
            __ATOMIC_RELAXED);
        // Stage67 overlay: VBL state sync evidence (reuses the
        // dead 64j/64k publishFB words; see kern_xe.hpp).
        dsiG64Staging[122]=__atomic_load_n(&dsiG67VblSyncCount,
            __ATOMIC_RELAXED);
        dsiG64Staging[123]=__atomic_load_n(&dsiG67VblLast,
            __ATOMIC_RELAXED);
        for(unsigned i=0;i<4;++i)
            dsiG64Staging[124+i]=__atomic_load_n(
                &dsiG67VblHist[i],__ATOMIC_RELAXED);
    }
    __sync_lock_release(&dsiGateLock);
    dsiGateStaging[0]=1;dsiGateStagingExt[0]=1;
    dsiGateStaging[5]=__atomic_load_n(&dsiGateBlockTotal,__ATOMIC_RELAXED);
    dsiGateStaging[13]=__atomic_load_n(&dsiGateNoopTotal,__ATOMIC_RELAXED);
    dsiGateStagingExt[2]=__atomic_load_n(&dsiGateSharedBlockTotal,
        __ATOMIC_RELAXED);
    for(unsigned i=0;i<72;++i)
        dsiGateStagingExt[8+i]=dsiGateEvidence[i];
    dsiGateStagingExt[25]=__atomic_load_n(&dsiGateEvidenceValid,
        __ATOMIC_ACQUIRE);
    for(unsigned i=0;i<22;++i)
        dsiGateStagingExt[50+i]=__atomic_load_n(&dsiGateCounters[i],
            __ATOMIC_RELAXED);
    auto root=IORegistryEntry::getRegistryRoot();
    root->setProperty("WEXDSIGateReceipt",dsiGateStaging,
        sizeof(dsiGateStaging));
    root->setProperty("WEXDSIGateReceipt2",dsiGateStagingExt,
        sizeof(dsiGateStagingExt));
    if(dsiGateDual()) {
        dsiG15TraceStaging[0]=1;
        root->setProperty("WEXDSIG15Trace",dsiG15TraceStaging,
            sizeof(dsiG15TraceStaging));
    }
    if(g16Valid) {
        dsiG16Staging[0]=1;
        root->setProperty("WEXDSIG16WMReceipt",dsiG16Staging,
            sizeof(dsiG16Staging));
    }
    if(g17Valid) {
        dsiG17Staging[0]=1;
        root->setProperty("WEXDSIG17WMHardwareReceipt",
            dsiG17Staging,sizeof(dsiG17Staging));
    }
    if(g18Valid) {
        dsiG18Staging[0]=1;
        root->setProperty("WEXDSIG18LatchDryRunReceipt",
            dsiG18Staging,sizeof(dsiG18Staging));
    }
    if(g20Valid) {
        dsiG20Staging[0]=1;
        root->setProperty("WEXDSIG20WritebackReceipt",
            dsiG20Staging,sizeof(dsiG20Staging));
    }
    if(g21Valid) {
        dsiG21Staging[0]=1;
        root->setProperty("WEXDSIG21WMProgramReceipt",
            dsiG21Staging,sizeof(dsiG21Staging));
    }
    if(g22Valid) {
        dsiG22Staging[0]=1;
        root->setProperty("WEXDSIG22DBUFReceipt",
            dsiG22Staging,sizeof(dsiG22Staging));
    }
    if(g23Valid) {
        // v2: preserve the receipt version (not forced to 1)
        // and overlay post-experiment collection words.
        if(!dsiG23Staging[0])dsiG23Staging[0]=1;
        g23OverlayCollect(dsiG23Staging);
        root->setProperty("WEXDSIG23BackingReceipt",
            dsiG23Staging,sizeof(dsiG23Staging));
    }
    if(g64Valid) {
        root->setProperty("WEXDSIG64Receipt",
            dsiG64Staging,sizeof(dsiG64Staging));
    }
    if(g64Valid)flushDSIG64Receipts(root);
    __sync_lock_release(&dsiGatePublishLock);
}


// G15r stage trace helpers. mark/own/word only mutate member words
// under the gate trylock (contended update still sets dirty; the
// stage sequence is donor-serial in practice) and never publish.
void XE::dsiG15Mark(XELP::DSI::Gate::Stage stage,uint32_t result,
                    uint32_t ownershipAdd) {
    if(!dsiGateDual())return;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::traceMark(dsiG15Trace,stage,result,ownershipAdd);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG15Own(uint32_t ownershipAdd) {
    if(!dsiGateDual())return;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::traceOwn(dsiG15Trace,ownershipAdd);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG15Word(unsigned index,uint64_t value) {
    if(!dsiGateDual() || index>=80)return;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        dsiG15Trace[0]=1;dsiG15Trace[index]=value;
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
// Read-only CDCLK snapshot (slot 0 after allocate, slot 1 after
// heartbeat). Pure MMIO read + Display13Clock::decode from the IRQ
// BAR base; no fault latch, no c.clock overwrite, no setProperty
// of its own (trace flush publishes). Failure records status only,
// never a guessed frequency.
void XE::dsiG15CaptureClock(unsigned slot,
                            XELP::DSI::Gate::Stage sampleStage) {
    if(!dsiGateDual() || slot>1)return;
    if(dsiG15Trace[79]&(1ULL<<(1+slot)))return; // first sample wins
    Display13Clock::Readout r;
    const uintptr_t base=display13FBIRQ.base;
    if(base) {
        auto read=[&](uint32_t reg) {
            return *reinterpret_cast<volatile uint32_t *>(base+reg);
        };
        r=Display13Clock::decode(read(Display13Clock::DSSM),
            read(Display13Clock::PLL),read(Display13Clock::Control),
            read(Display13Clock::Squash),display13ClockVariant());
    }
    const unsigned out=47+12*slot;
    const uint32_t decimal=r.cdclkKHz ?
        (2*r.cdclkKHz+500)/1000-2 : 0;
    const uint32_t controlDecimal=r.control&0x7FF;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        uint64_t *w=&dsiG15Trace[out];
        w[0]=uint64_t(static_cast<uint32_t>(r.status))|
            (uint64_t(sampleStage)<<32);
        w[1]=uint64_t(r.dssm)|(uint64_t(r.pll)<<32);
        w[2]=uint64_t(r.control)|(uint64_t(r.squash)<<32);
        w[3]=uint64_t(r.refIndex)|(uint64_t(r.refKHz)<<32);
        w[4]=uint64_t(r.ratio)|(uint64_t(r.divider)<<32);
        w[5]=r.cdclkKHz;w[6]=r.nativeHz();
        w[7]=uint64_t(decimal)|(uint64_t(controlDecimal)<<32);
        w[8]=uint64_t((r.pll>>31)&1)|((uint64_t((r.pll>>30)&1))<<8)|
            (uint64_t((r.squash>>31)&1)<<16)|
            (uint64_t(r.cdclkKHz && decimal==controlDecimal)<<24);
        w[9]=r.maxKHz;w[10]=0;w[11]=0;
        dsiG15Trace[79]|=1ULL<<(1+slot);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage64c trace/heartbeat (collective: Kimi lastBlocked+alive,
// Zhipu heartbeat into registry + counts + first times + last
// action; screen text may stop updating after Accepted, so the
// registry receipt is flushed every heartbeat second too).
static uint64_t dsiG64NowMs() {
    uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks,&ns);return ns/1000000;
}
void XE::dsiG64Trace(uint32_t kind,uint32_t code) {
    if(!dsiGateAcceptedReleased())return;
    const uint64_t ms=dsiG64NowMs();
    __atomic_store_n(&dsiG64LastAction,
        uint64_t(kind)|(uint64_t(code)<<8)|(ms<<16),
        __ATOMIC_RELAXED);
    int first=-1;
    if(kind==5)first=0;
    else if(kind==3 && code==XELP::DSI::Gate::NoopMode)first=1;
    else if(kind==3 && code==XELP::DSI::Gate::NoopFlip)first=2;
    else if(kind==4)first=3;
    bool firstSeen=false;
    if(first>=0) {
        uint64_t expected=0;
        firstSeen=__atomic_compare_exchange_n(
            &dsiG64FirstMs[first],&expected,ms,false,
            __ATOMIC_ACQ_REL,__ATOMIC_RELAXED);
    }
    const uint64_t total=kind==3 ?
        __atomic_load_n(&dsiGateNoopTotal,__ATOMIC_RELAXED) :
        kind==2 ? __atomic_load_n(&dsiGateBlockTotal,
            __ATOMIC_RELAXED) :
        kind==4 ? __atomic_load_n(&dsiG64PcodeCmd8Blocked,
            __ATOMIC_RELAXED) : 0;
    if(firstSeen || (total && total%60==0))
        SYSLOG("igfx","WEX124 trace kind=%u code=%u ms=%llu "
            "noop=%llu blocked=%llu modeNoop=%llu flipNoop=%llu "
            "pcode8Blocked=%llu",kind,code,
            (unsigned long long)ms,
            (unsigned long long)__atomic_load_n(&dsiGateNoopTotal,
                __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&dsiGateBlockTotal,
                __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&dsiGateCounters[7],
                __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(&dsiGateCounters[2],
                __ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(
                &dsiG64PcodeCmd8Blocked,__ATOMIC_RELAXED));
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG64Entry(uint32_t id,bool enter) {
    if(id>=16 || !dsiGateAcceptedReleased())return;
    const uint64_t ms=dsiG64NowMs();
    if(enter) {
        const uint64_t n=__atomic_add_fetch(
            &dsiG64EntryEnter[id],1,__ATOMIC_RELAXED);
        uint64_t expected=0;
        __atomic_compare_exchange_n(&dsiG64EntryFirstMs[id],
            &expected,ms,false,__ATOMIC_ACQ_REL,__ATOMIC_RELAXED);
        // Stage64e: first enter per id is photo evidence; the
        // 64d alive line overflowed the screen before entryOut.
        if(n==1)SYSLOG("igfx","WEX124 ent id=%u ms=%llu",id,
            (unsigned long long)ms);
    } else {
        const uint64_t n=__atomic_add_fetch(
            &dsiG64EntryExit[id],1,__ATOMIC_RELAXED);
        if(n==1)SYSLOG("igfx","WEX124 exit id=%u ms=%llu in=%llu",
            id,(unsigned long long)ms,
            (unsigned long long)__atomic_load_n(
                &dsiG64EntryEnter[id],__ATOMIC_RELAXED));
    }
    __atomic_store_n(&dsiG64LastEntry,
        uint64_t(enter?6:7)|(uint64_t(id)<<8)|(ms<<16),
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64LastAction,
        uint64_t(enter?6:7)|(uint64_t(id)<<8)|(ms<<16),
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG64ClientRecord(uint32_t type,bool bound,bool started,
    bool registered,uint32_t result) {
    if(!dsiGateAcceptedReleased())return;
    const uint64_t ms=dsiG64NowMs();
    const uint64_t n=__atomic_add_fetch(&dsiG64ClientCalls,1,
        __ATOMIC_RELAXED);
    uint64_t expected=0;
    __atomic_compare_exchange_n(&dsiG64ClientFirstMs,&expected,ms,
        false,__ATOMIC_ACQ_REL,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64ClientLastMs,ms,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64ClientLast,
        uint64_t(type)|(uint64_t(bound)<<8)|(uint64_t(started)<<16)|
        (uint64_t(registered)<<24)|(uint64_t(result)<<32),
        __ATOMIC_RELAXED);
    if(n<=8 || n%60==0)
        SYSLOG("igfx","WEX124 client n=%llu type=%u bound=%u "
            "started=%u reg=%u result=0x%x ms=%llu accMs=%llu",
            (unsigned long long)n,type,bound,started,registered,
            result,(unsigned long long)ms,
            (unsigned long long)__atomic_load_n(&dsiG64FirstMs[0],
                __ATOMIC_RELAXED));
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
// Stage64g record-only (collective: Kimi AGDC registration
// first, Zhipu IOFB publication first; both record both):
// 64f cli=0, only id4 setAttribute entered (x3, em=0x10).
// Name those calls and whether AGDC ever registered or
// called back. First setAttribute wins the first slot.
void XE::dsiG64SetAttrRecord(uint32_t src,uint32_t attribute,
    uint64_t value,uint32_t result) {
    if(!dsiGateAcceptedReleased())return;
    const uint64_t packed=uint64_t(attribute)|
        (uint64_t(uint32_t(value))<<32);
    uint64_t expected=0;
    __atomic_compare_exchange_n(&dsiG64SetAttrFirst,&expected,
        packed,false,__ATOMIC_ACQ_REL,__ATOMIC_RELAXED);
    uint64_t expectedMs=0;
    __atomic_compare_exchange_n(&dsiG64SetAttrFirstMs,
        &expectedMs,dsiG64NowMs(),false,__ATOMIC_ACQ_REL,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64SetAttrLast,packed,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64SetAttrLastResult,
        uint64_t(result)|(uint64_t(src)<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64SetAttrLastMs,dsiG64NowMs(),
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG64AgdcRecord(bool isRegister,uint32_t event,
    uint32_t result) {
    // Not gated on Accepted: registration may precede the
    // release (64f reg=1 by 42.7s, release at 41.7s), and a
    // gated count would read as a false never-registered.
    if(isRegister) {
        __atomic_add_fetch(&dsiG64AgdcRegCalls,1,
            __ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64AgdcRegLast,uint64_t(result),
            __ATOMIC_RELAXED);
    } else {
        __atomic_add_fetch(&dsiG64AgdcCbCalls,1,
            __ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64AgdcCbLast,
            uint64_t(event)|(uint64_t(result)<<32),
            __ATOMIC_RELAXED);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
void XE::dsiG64CaptureIrqBase() {
    auto &irq=display13FBIRQ;auto &st=irq.state;
    const uint64_t now[12]={
        __atomic_load_n(&st.interrupts,__ATOMIC_RELAXED),
        __atomic_load_n(&st.vblanks[0],__ATOMIC_RELAXED),
        __atomic_load_n(&st.flips[0],__ATOMIC_RELAXED),
        __atomic_load_n(&st.underruns[0],__ATOMIC_RELAXED),
        __atomic_load_n(&st.dsbErrors[0],__ATOMIC_RELAXED),
        __atomic_load_n(&st.collectFailures,__ATOMIC_RELAXED),
        st.foreign,st.rawOr[0],
        __atomic_load_n(&irq.processIRQEntries,__ATOMIC_RELAXED),
        __atomic_load_n(&irq.processDEEntries,__ATOMIC_RELAXED),
        __atomic_load_n(&irq.configureVBLRequests,
            __ATOMIC_RELAXED),
        __atomic_load_n(&irq.configureVBLSuppressed,
            __ATOMIC_RELAXED)};
    for(unsigned i=0;i<12;++i)
        __atomic_store_n(&dsiG64IrqBase[i],now[i],
            __ATOMIC_RELAXED);
}
// Stage64d heartbeat correction (Zhipu): the heartbeat thread
// only increments and reschedules -- no registry write -- so a
// stalled print cannot freeze the heartbeat count. Printing/
// flushing live in the publisher thread; if the publisher
// stalls, heartbeat-publisher lag [93] grows while the
// heartbeat itself stays truthful.
// Stage64m pure-record control: 64l (publishFB disabled) still
// stalled with the 2s heartbeat mark line vanishing, weakening
// the attach/register-trigger theory. 64m removes ONLY the
// high-frequency mark print (heartbeat count/reschedule kept,
// markerPrints stays 0); alive/svc/first 10s group, sample/
// flush, publishFB-disabled and noaccel are identical to 64l.
// If alive lines stay photographable past the 64l stall point,
// the mark print itself was a necessary trigger; if they still
// vanish, the stall is post-Accepted natural console/thread_call
// blockage unrelated to mark or publication.
static thread_call_t dsiG64HeartbeatCall,dsiG64PublisherCall;
void XE::dsiG64HeartbeatTick(void *,void *) {
    auto *xe=callbackXE;
    const uint64_t sec=__atomic_add_fetch(&xe->dsiG64Heartbeat,1,
        __ATOMIC_RELAXED);
    if(sec<3600 && dsiG64HeartbeatCall) {
        uint64_t deadline;
        clock_interval_to_deadline(1000,kMillisecondScale,&deadline);
        thread_call_enter_delayed(dsiG64HeartbeatCall,deadline);
    }
}
// Stage64g service-publication sample (record-only): who
// did the native controller actually publish? Native start
// publishes FB children before its AGDC nub, so count
// service-plane children of the controller and of its
// provider (PCI), classified by class name. Read-only
// registry walk from the publisher thread (no FB lock, no
// hardware); bounded, iterator released. A missing FB or
// AGDC child with cli=0 localizes the stall to publication;
// both present+active points at WindowServer enumeration.
static bool dsiG64NameHas(const char *name,const char *sub) {
    if(!name)return false;
    for(const char *p=name;*p;++p) {
        const char *a=p,*b=sub;
        while(*a && *b && *a==*b){++a;++b;}
        if(!*b)return true;
    }
    return false;
}
void XE::dsiG64SampleServices() {
    auto *ctl=adlnTopologyController;
    uint64_t ctlWord=0,provWord=0;
    if(ctl) {
        unsigned total=0,fb=0,fbActive=0,agdc=0,agdcActive=0,
            other=0;
        bool fb0Inactive=false,fb0InPlane=false,
            agdcInPlane=false;
        if(OSIterator *it=ctl->getChildIterator(
               gIOServicePlane)) {
            while(OSObject *obj=it->getNextObject()) {
                if(total>=64)break;
                ++total;
                auto *svc=OSDynamicCast(IOService,obj);
                const char *name=svc ?
                    svc->getMetaClass()->getClassName() :
                    nullptr;
                const bool active=svc && !svc->isInactive();
                if(dsiG64NameHas(name,"AGDC") ||
                   dsiG64NameHas(name,
                       "GraphicsDeviceControl")) {
                    ++agdc;agdcActive+=active;
                    agdcInPlane=true;
                } else if(dsiG64NameHas(name,"Framebuffer")) {
                    if(!fb) {
                        fb0Inactive=svc && svc->isInactive();
                        fb0InPlane=true;
                    }
                    ++fb;fbActive+=active;
                } else ++other;
            }
            it->release();
        }
        ctlWord=uint64_t(total&0xFF)|(uint64_t(fb&0xFF)<<8)|
            (uint64_t(fbActive&0xFF)<<16)|
            (uint64_t(agdc&0xFF)<<24)|
            (uint64_t(agdcActive&0xFF)<<32)|
            (uint64_t(other&0xFF)<<40)|
            (uint64_t(ctl->isInactive())<<48)|
            (uint64_t(ctl->getProvider()!=nullptr)<<56);
        unsigned pTotal=0,pFb=0,pAgdc=0,pBoot=0,pBootActive=0;
        if(auto *prov=ctl->getProvider()) {
            if(OSIterator *it=prov->getChildIterator(
                   gIOServicePlane)) {
                while(OSObject *obj=it->getNextObject()) {
                    if(pTotal>=64)break;
                    ++pTotal;
                    auto *svc=OSDynamicCast(IOService,obj);
                    const char *name=svc ?
                        svc->getMetaClass()->getClassName() :
                        nullptr;
                    if(dsiG64NameHas(name,"BootFramebuffer")) {
                        ++pBoot;
                        pBootActive+=svc && !svc->isInactive();
                    } else if(dsiG64NameHas(name,"AGDC") ||
                        dsiG64NameHas(name,
                            "GraphicsDeviceControl")) ++pAgdc;
                    else if(dsiG64NameHas(name,"Framebuffer"))
                        ++pFb;
                }
                it->release();
            }
        }
        provWord=uint64_t(pTotal&0xFF)|
            (uint64_t(pFb&0xFF)<<8)|(uint64_t(pAgdc&0xFF)<<16)|
            (uint64_t(pBoot&0xFF)<<24)|
            (uint64_t(pBootActive&0xFF)<<32)|
            (uint64_t(fb0Inactive)<<40)|
            (uint64_t(fb0InPlane)<<48)|
            (uint64_t(agdcInPlane)<<56);
    }
    // Stage64h: latch first-seen ms per class (1s sampling
    // from the publisher) so a late publication is told from
    // never-published even when the photo pair is early.
    {
        const unsigned counts[6]={
            unsigned((ctlWord>>8)&0xFF),
            unsigned((ctlWord>>16)&0xFF),
            unsigned((ctlWord>>24)&0xFF),
            unsigned((ctlWord>>32)&0xFF),
            unsigned((provWord>>24)&0xFF),
            unsigned((provWord>>32)&0xFF)};
        const uint64_t now=dsiG64NowMs();
        for(unsigned i=0;i<6;++i) if(counts[i]) {
            uint64_t expected=0;
            __atomic_compare_exchange_n(&dsiG64SvcFirstMs[i],
                &expected,now,false,__ATOMIC_ACQ_REL,
                __ATOMIC_RELAXED);
        }
    }
    __atomic_store_n(&dsiG64SvcCtl,ctlWord,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiG64SvcProvider,provWord,
        __ATOMIC_RELAXED);
    __atomic_add_fetch(&dsiG64SvcSamples,1,
        __ATOMIC_RELAXED);
}

// Stage64i publication fix (single variable, gate4 only):
// 64h proved native controller start succeeded yet no FB/
// AGDC service-plane child ever appeared and cli stayed 0.
// Audit: publication is entirely native-donor; WEX never
// called attach/registerService anywhere. If the FB objects
// exist in the controller slots (0xD60+i, owner field 0x1D0)
// but were never put in the service plane, attach (only
// when provider is null) + registerService once, >=15s
// after started first-seen so native publication had its
// chance. A FB already parented elsewhere is recorded
// (provCode) and left alone; an empty slot records absent,
// which would move the dead point to FB creation. AGDC nub
// object is not identified in source, so it is not touched
// this round; fb appearing + cli>0 is the verdict.
void XE::dsiG64PublishFB() {
    if(!dsiGateAcceptedReleased())return;
    auto *ctl=adlnTopologyController;
    if(!ctl || ctl->getMetaClass()->getClassSize()<0x1C20)return;
    if(__atomic_load_n(&framebufferStartedController,
           __ATOMIC_ACQUIRE)!=ctl)return;
    const uint64_t startedMs=__atomic_load_n(
        &dsiG64StartedFirstMs,__ATOMIC_RELAXED);
    const uint64_t now=dsiG64NowMs();
    if(!startedMs || now<startedMs+15000)return;
    const uint64_t phase=__atomic_load_n(&dsiG64PubPhase,
        __ATOMIC_RELAXED);
    const uint64_t phaseMs=__atomic_load_n(&dsiG64PubPhaseMs,
        __ATOMIC_RELAXED);
    auto slotByte=[&](unsigned i,IOService **out)->uint64_t {
        auto *fb=Display13FBMemory::field<IOService *>(
            ctl,0xD60+8*i);
        *out=nullptr;
        if(!fb || fb->getMetaClass()->getClassSize()<0x4B90 ||
           Display13FBMemory::field<IOService *>(fb,0x1D0)!=ctl)
            return 0;
        *out=fb;
        auto *prov=fb->getProvider();
        const uint64_t provCode=!prov ? 0 :
            prov==ctl ? 1 :
            prov==ctl->getProvider() ? 2 : 3;
        uint64_t byte=1|(provCode<<1);
        if(fb->inPlane(gIOServicePlane))byte|=1ULL<<6;
        return byte;
    };
    // Stage64k: latch intent before acting, clear on return.
    auto intent=[&](uint64_t v) {
        __atomic_store_n(&dsiG64PubIntentMs,v?now:0,
            __ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubIntent,v,__ATOMIC_RELAXED);
    };
    if(phase==0) {
        intent(1);
        uint64_t word=0;bool any=false;
        for(unsigned i=0;i<3;++i) {
            IOService *fb;const uint64_t b=slotByte(i,&fb);
            if(b)any=true;
            word|=b<<(8*i);
        }
        __atomic_store_n(&dsiG64SlotWord,word,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhaseMs,now,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhase,any?1:9,
            __ATOMIC_RELAXED);
        intent(0);
        SYSLOG("igfx","WEX124 %s slots=0x%llx ms=%llu",
            any?"pre-attach":"absent",
            (unsigned long long)word,(unsigned long long)now);
        return;
    }
    if(phase==1 && now>=phaseMs+10000) {
        intent(2);
        uint64_t word=1ULL<<24;
        for(unsigned i=0;i<3;++i) {
            IOService *fb;uint64_t byte=slotByte(i,&fb);
            if(!byte)continue;
            if(!fb->inPlane(gIOServicePlane)) {
                auto *prov=fb->getProvider();
                bool attachOk=prov==ctl;
                if(!prov)attachOk=fb->attach(ctl);
                if(attachOk)byte|=1ULL<<4;
            }
            if(fb->inPlane(gIOServicePlane))byte|=1ULL<<6;
            word|=byte<<(8*i);
        }
        __atomic_store_n(&dsiG64AttachWord,word,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64AttachMs,now,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhaseMs,now,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhase,2,__ATOMIC_RELAXED);
        intent(0);
        SYSLOG("igfx","WEX124 post-attach-pre-register "
            "att=0x%llx ms=%llu",(unsigned long long)word,
            (unsigned long long)now);
        return;
    }
    if(phase==2 && now>=phaseMs+10000) {
        intent(3);
        uint64_t word=0;
        for(unsigned i=0;i<3;++i) {
            IOService *fb;word|=slotByte(i,&fb)<<(8*i);
        }
        __atomic_store_n(&dsiG64PubPhaseMs,now,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhase,3,__ATOMIC_RELAXED);
        intent(0);
        SYSLOG("igfx","WEX124 pre-register slots=0x%llx ms=%llu",
            (unsigned long long)word,(unsigned long long)now);
        return;
    }
    if(phase==3 && now>=phaseMs+10000) {
        intent(4);
        uint64_t word=1ULL<<24;
        for(unsigned i=0;i<3;++i) {
            IOService *fb;uint64_t byte=slotByte(i,&fb);
            if(!byte)continue;
            if(!fb->inPlane(gIOServicePlane) &&
               fb->getProvider()==ctl) {
                fb->registerService();
                byte|=1ULL<<5;
            }
            if(fb->inPlane(gIOServicePlane))byte|=1ULL<<6;
            word|=byte<<(8*i);
        }
        __atomic_store_n(&dsiG64RegWord,word,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhaseMs,now,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG64PubPhase,4,__ATOMIC_RELAXED);
        intent(0);
        SYSLOG("igfx","WEX124 post-register reg=0x%llx ms=%llu",
            (unsigned long long)word,(unsigned long long)now);
    }
}
void XE::dsiG64PublisherTick(void *,void *) {
    auto *xe=callbackXE;
    const uint64_t pub=__atomic_add_fetch(&xe->dsiG64Publisher,1,
        __ATOMIC_RELAXED);
    // Stage64k capture: publisher checkpoint for the heartbeat
    // marker (1 sample-head 2 sampleServices 3 publishFB
    // 4 flush 5 print 0 idle). Record-only atomic store.
    __atomic_store_n(&xe->dsiG64PubStage,1,__ATOMIC_RELAXED);
    // Sample accelerator field 0xC0 here (not in heartbeat):
    // expected to stay null under -wex-noaccel; ever/first-ms
    // prove whether registration ever landed.
    auto *ctl=xe->adlnTopologyController;
    if(ctl && ctl->getMetaClass()->getClassSize()>=0x1C20 &&
       Display13FBMemory::field<uintptr_t>(ctl,0xC0)) {
        uint64_t expected=0;
        if(__atomic_compare_exchange_n(&xe->dsiG64AccelEver,
               &expected,1,false,__ATOMIC_ACQ_REL,
               __ATOMIC_RELAXED))
            __atomic_store_n(&xe->dsiG64AccelFirstMs,
                dsiG64NowMs(),__ATOMIC_RELAXED);
    }
    // Stage64e: sample started/registered first-seen here so
    // the photo line answers "was admission ever satisfiable".
    if(__atomic_load_n(&xe->framebufferStartedController,
           __ATOMIC_ACQUIRE)) {
        uint64_t expected=0;
        if(__atomic_compare_exchange_n(&xe->dsiG64StartedFirstMs,
               &expected,dsiG64NowMs(),false,__ATOMIC_ACQ_REL,
               __ATOMIC_RELAXED))
            SYSLOG("igfx","WEX124 started seen ms=%llu",
                (unsigned long long)__atomic_load_n(
                    &xe->dsiG64StartedFirstMs,__ATOMIC_RELAXED));
    }
    if(ctl && ctl->getMetaClass()->getClassSize()>=0x1C20 &&
       Display13FBMemory::field<uintptr_t>(ctl,0x1BF8)) {
        uint64_t expected=0;
        if(__atomic_compare_exchange_n(
               &xe->dsiG64RegisteredFirstMs,&expected,
               dsiG64NowMs(),false,__ATOMIC_ACQ_REL,
               __ATOMIC_RELAXED))
            SYSLOG("igfx","WEX124 registered seen ms=%llu",
                (unsigned long long)__atomic_load_n(
                    &xe->dsiG64RegisteredFirstMs,
                    __ATOMIC_RELAXED));
    }
    // Stage64h: sample services every second (was only at
    // the 10s print) so first-seen latches pin the phase.
    __atomic_store_n(&xe->dsiG64PubStage,2,__ATOMIC_RELAXED);
    xe->dsiG64SampleServices();
    // Stage64l control (single variable vs 64k): publishFB
    // fully disabled -- no slot scan, no attach, no
    // registerService. Mark/alive/sample/flush identical to
    // 64k, so lines surviving past the 64k stall point prove
    // attach/register triggered the console stall, while
    // lines vanishing again prove a natural post-Accepted
    // stall. Stage 3 checkpoint kept for comparability;
    // ph/intent stay 0 by construction.
    __atomic_store_n(&xe->dsiG64PubStage,3,__ATOMIC_RELAXED);
    // Flush first, print second: a stalled SYSLOG then leaves a
    // fresh registry receipt behind instead of a stale one.
    __atomic_store_n(&xe->dsiG64PubStage,4,__ATOMIC_RELAXED);
    xe->dsiBkltTick(pub);
    xe->dsiCensusTick();
    __atomic_store_n(&xe->dsiGateDirty,1U,__ATOMIC_RELEASE);
    xe->flushDSIGateReceipt();
    const uint64_t sec=__atomic_load_n(&xe->dsiG64Heartbeat,
        __ATOMIC_RELAXED);
    const uint64_t last=__atomic_load_n(&xe->dsiG64LastEntry,
        __ATOMIC_RELAXED);
    uint64_t enterTotal=0,exitTotal=0,enterMask=0,exitMask=0;
    for(unsigned i=0;i<16;++i) {
        const uint64_t e=__atomic_load_n(&xe->dsiG64EntryEnter[i],
            __ATOMIC_RELAXED);
        const uint64_t x=__atomic_load_n(&xe->dsiG64EntryExit[i],
            __ATOMIC_RELAXED);
        enterTotal+=e;exitTotal+=x;
        if(e)enterMask|=1ULL<<i;
        if(x)exitMask|=1ULL<<i;
    }
    // Stage64f slow trace: 64e alive every second was flushed
    // off the verbose screen before Feng could photograph it.
    // Publisher still samples/flushes the registry every second,
    // but the screen line prints only every 10 seconds, and the
    // decisive client line repeats with it -- a photo any time
    // in that window carries in/out/last/em/xm/cli/result.
    // em/xm = entered/exited id bitmaps.
    // Stage64h phase pair: also print once 20s after the
    // first setAttribute, whenever that falls, so the pair
    // Feng photographs is provably post-setAttribute phase.
    bool phasePair=false;
    {
        const uint64_t saMs=__atomic_load_n(
            &xe->dsiG64SetAttrFirstMs,__ATOMIC_RELAXED);
        if(saMs && dsiG64NowMs()>=saMs+20000) {
            uint64_t expected=0;
            phasePair=__atomic_compare_exchange_n(
                &xe->dsiG64PhasePrinted,&expected,1,false,
                __ATOMIC_ACQ_REL,__ATOMIC_RELAXED);
        }
    }
    if(pub%10==0 || phasePair) {
    __atomic_store_n(&xe->dsiG64PubStage,5,__ATOMIC_RELAXED);
    SYSLOG("igfx","WEX124 alive s=%llu ph=%llu irq=%llu "
        "in=%llu out=%llu "
        "last=%llu/%llu em=%llx xm=%llx cli=%llu st=%llu "
        "reg=%llu acc=%llu pc=%llu noop=%llu",
        (unsigned long long)sec,
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64PubPhase,__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &display13FBIRQ.state.interrupts,
            __ATOMIC_RELAXED),
        (unsigned long long)enterTotal,
        (unsigned long long)exitTotal,
        (unsigned long long)((last>>8)&0xFF),
        (unsigned long long)(last&0xFF),
        (unsigned long long)enterMask,
        (unsigned long long)exitMask,
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64ClientCalls,__ATOMIC_RELAXED),
        (unsigned long long)(__atomic_load_n(
            &xe->dsiG64StartedFirstMs,__ATOMIC_RELAXED)!=0),
        (unsigned long long)(__atomic_load_n(
            &xe->dsiG64RegisteredFirstMs,__ATOMIC_RELAXED)!=0),
        (unsigned long long)__atomic_load_n(&xe->dsiG64AccelEver,
            __ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64PcodeCmd8Blocked,__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(&xe->dsiGateNoopTotal,
            __ATOMIC_RELAXED));
    // Stage64g svc line repeats with alive: published
    // children (fb/agdc/boot, active counts), the id4
    // setAttribute identity, AGDC register/callback counts.
    {
        const uint64_t svc=__atomic_load_n(&xe->dsiG64SvcCtl,
            __ATOMIC_RELAXED);
        const uint64_t prv=__atomic_load_n(
            &xe->dsiG64SvcProvider,__ATOMIC_RELAXED);
        const uint64_t sa=__atomic_load_n(
            &xe->dsiG64SetAttrLast,__ATOMIC_RELAXED);
        const uint64_t sar=__atomic_load_n(
            &xe->dsiG64SetAttrLastResult,__ATOMIC_RELAXED);
        SYSLOG("igfx","WEX124 svc ch=%llu fb=%llu/%llu "
            "agdc=%llu/%llu oth=%llu boot=%llu/%llu att=0x%llx "
            "pfb=%llu pagdc=%llu "
            "ctlInact=%llu attr=0x%llx val=%llu res=0x%llx "
            "agcb=%llu agre=%llu",
            (unsigned long long)(svc&0xFF),
            (unsigned long long)((svc>>8)&0xFF),
            (unsigned long long)((svc>>16)&0xFF),
            (unsigned long long)((svc>>24)&0xFF),
            (unsigned long long)((svc>>32)&0xFF),
            (unsigned long long)((svc>>40)&0xFF),
            (unsigned long long)((prv>>24)&0xFF),
            (unsigned long long)((prv>>32)&0xFF),
            (unsigned long long)__atomic_load_n(
                &xe->dsiG64AttachWord,__ATOMIC_RELAXED),
            (unsigned long long)((prv>>8)&0xFF),
            (unsigned long long)((prv>>16)&0xFF),
            (unsigned long long)((svc>>48)&0xFF),
            (unsigned long long)(sa&0xFFFFFFFF),
            (unsigned long long)(sa>>32),
            (unsigned long long)(sar&0xFFFFFFFF),
            (unsigned long long)__atomic_load_n(
                &xe->dsiG64AgdcCbCalls,__ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(
                &xe->dsiG64AgdcRegCalls,__ATOMIC_RELAXED));
    }
    SYSLOG("igfx","WEX124 first fb=%llu fbA=%llu agdc=%llu "
        "agdcA=%llu boot=%llu bootA=%llu sa=%llu",
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[0],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[1],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[2],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[3],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[4],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SvcFirstMs[5],__ATOMIC_RELAXED),
        (unsigned long long)__atomic_load_n(
            &xe->dsiG64SetAttrFirstMs,__ATOMIC_RELAXED));
    const uint64_t cliN=__atomic_load_n(&xe->dsiG64ClientCalls,
        __ATOMIC_RELAXED);
    if(cliN) {
        const uint64_t cli=__atomic_load_n(&xe->dsiG64ClientLast,
            __ATOMIC_RELAXED);
        SYSLOG("igfx","WEX124 client n=%llu type=%llu bound=%llu "
            "started=%llu reg=%llu result=0x%llx ms=%llu accMs=%llu",
            (unsigned long long)cliN,
            (unsigned long long)(cli&0xFF),
            (unsigned long long)((cli>>8)&0xFF),
            (unsigned long long)((cli>>16)&0xFF),
            (unsigned long long)((cli>>24)&0xFF),
            (unsigned long long)(cli>>32),
            (unsigned long long)__atomic_load_n(
                &xe->dsiG64ClientLastMs,__ATOMIC_RELAXED),
            (unsigned long long)__atomic_load_n(
                &xe->dsiG64FirstMs[0],__ATOMIC_RELAXED));
    }
    }
    __atomic_store_n(&xe->dsiG64PubStage,0,__ATOMIC_RELAXED);
    if(pub<3600 && dsiG64PublisherCall) {
        uint64_t deadline;
        clock_interval_to_deadline(1000,kMillisecondScale,&deadline);
        thread_call_enter_delayed(dsiG64PublisherCall,deadline);
    }
}
void XE::dsiG64StartHeartbeat() {
    if(dsiG64HeartbeatCall)return;
    dsiG64HeartbeatCall=thread_call_allocate_with_options(
        XE::dsiG64HeartbeatTick,nullptr,THREAD_CALL_PRIORITY_KERNEL,
        THREAD_CALL_OPTIONS_ONCE);
    dsiG64PublisherCall=thread_call_allocate_with_options(
        XE::dsiG64PublisherTick,nullptr,THREAD_CALL_PRIORITY_KERNEL,
        THREAD_CALL_OPTIONS_ONCE);
    if(!dsiG64HeartbeatCall || !dsiG64PublisherCall) {
        SYSLOG("igfx","WEX124 heartbeat alloc failed");return;
    }
    uint64_t deadline;
    clock_interval_to_deadline(1000,kMillisecondScale,&deadline);
    thread_call_enter_delayed(dsiG64HeartbeatCall,deadline);
    thread_call_enter_delayed(dsiG64PublisherCall,deadline);
    SYSLOG("igfx","WEX124 heartbeat started");
}

bool XE::dsiGateEnter(XELP::DSI::Gate::Action action,bool target) {
    const bool admitted=XELP::DSI::Gate::allows(dsiGateLevel,
        dsiGateDual(),action,target);
    if(!dsiGateDual())return admitted;
    if(XELP::DSI::Gate::scope(action)==XELP::DSI::Gate::Scope::Target &&
       !target)return admitted;
    if(!admitted) {
        dsiGateSaturatingInc(&dsiGateBlockTotal);
        if(XELP::DSI::Gate::scope(action)==
           XELP::DSI::Gate::Scope::Shared)
            dsiGateSaturatingInc(&dsiGateSharedBlockTotal);
    }
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::enter(dsiGateReceipt,dsiGateReceiptExt,
            dsiGateLevel,true,action,dsiGateBlocked,target);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    dsiG64Trace(admitted?1:2,action);
    return admitted;
}

void XE::dsiGateComplete(XELP::DSI::Gate::Action action,bool target) {
    if(!dsiGateDual())return;
    if(XELP::DSI::Gate::scope(action)==XELP::DSI::Gate::Scope::Target &&
       !target)return;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::complete(dsiGateReceipt,true,action,target);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

void XE::dsiGateFail(XELP::DSI::Gate::Action action,uint64_t code,
                     bool target) {
    if(!dsiGateDual())return;
    if(XELP::DSI::Gate::scope(action)==XELP::DSI::Gate::Scope::Target &&
       !target)return;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::fail(dsiGateReceipt,true,action,code,target);
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

void XE::dsiGateNoop(uint32_t kind) {
    if(!dsiGateDual())return;
    dsiGateSaturatingInc(&dsiGateNoopTotal);
    if(kind<8)dsiGateSaturatingInc(&dsiGateCounters[kind]);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    dsiG64Trace(3,kind);
}

// Transaction entry/exit evidence. Entry is recorded before any
// noop/org dispatch so an org call that hangs still leaves an
// entry without a matching exit. Counters are atomic and saturating;
// no lock and no publication happen here.
void XE::dsiGateTxnEntry(uint32_t kind,IOService *fb) {
    if(!dsiGateDual() || kind>1)return;
    dsiGateSaturatingInc(&dsiGateCounters[8+2*kind]);
    const bool fb0=fb && fb->getMetaClass()->getClassSize()>=0x4B90 &&
        !Display13FBMemory::field<uint32_t>(fb,0x1DC);
    dsiGateSaturatingInc(&dsiGateCounters[18+2*kind+(fb0?0:1)]);
    uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks,&ns);
    __atomic_store_n(&dsiGateCounters[16+kind],ns/1000,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

void XE::dsiGateTxnExit(uint32_t kind,uint32_t result) {
    if(!dsiGateDual() || kind>1)return;
    dsiGateSaturatingInc(&dsiGateCounters[9+2*kind]);
    __atomic_store_n(&dsiGateCounters[14+kind],result,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

void XE::dsiGateTxnOrg(uint32_t kind) {
    if(!dsiGateDual() || kind>1)return;
    dsiGateSaturatingInc(&dsiGateCounters[12+kind]);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Read-only register evidence: PIPE_WM_LINETIME (0x45270, decides
// the 58 vs 82 canonical question), MBUS/joined (0x4438C) and the
// current DDB allocation (0x7027C/0x7017C). The caller has already
// proved pipe0 powered; this only reads. First capture wins so a
// later WM/DBUF write cannot rewrite the boot-time evidence.
void XE::dsiGateCaptureRegs(uintptr_t base) {
    if(!dsiGateDual() || !base)return;
    uint32_t expected=__atomic_load_n(&dsiGateEvidenceValid,
        __ATOMIC_ACQUIRE);
    if(expected&2)return;
    auto read=[&](uint32_t reg) {
        return *reinterpret_cast<volatile uint32_t *>(base+reg);
    };
    dsiGateEvidence[13]=read(0x45270); // ext[21]
    dsiGateEvidence[14]=read(0x4438C); // ext[22]
    dsiGateEvidence[15]=read(0x7027C); // ext[23]
    dsiGateEvidence[16]=read(0x7017C); // ext[24]
    __atomic_fetch_or(&dsiGateEvidenceValid,2U,__ATOMIC_RELEASE);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// WM dual-canonical shadow evidence. G19: adopted canonical is
// 4060/82 (G18a enabled-only hardware proof); the 2880/58 plan is
// computed by the caller with identical width/pixel/allocation/
// latency and recorded only as the shadow comparison. First
// pair wins.
void XE::dsiGateWMShadow(const Display13WM::Plan &canonical,
                         const Display13WM::Plan &shadow) {
    if(!dsiGateDual())return;
    if(__atomic_load_n(&dsiGateEvidenceValid,__ATOMIC_ACQUIRE)&4)return;
    const Display13WM::Plan *plans[2]={&canonical,&shadow};
    for(unsigned i=0;i<2;++i) {
        const auto &plan=*plans[i];
        uint64_t *out=&dsiGateEvidence[18+12*i]; // ext[26+12i..]
        uint32_t maxMinimum=0,enabledMask=0;
        for(unsigned level=0;level<6;++level) {
            if(plan.normal[level].enable)enabledMask|=1U<<level;
            if(plan.normal[level].minimum>maxMinimum)
                maxMinimum=plan.normal[level].minimum;
        }
        if(plan.transition.enable)enabledMask|=1U<<6;
        if(plan.sagv.enable)enabledMask|=1U<<7;
        if(plan.sagvTransition.enable)enabledMask|=1U<<8;
        if(plan.transition.minimum>maxMinimum)
            maxMinimum=plan.transition.minimum;
        if(plan.sagv.minimum>maxMinimum)maxMinimum=plan.sagv.minimum;
        out[0]=plan.htotal;
        out[1]=Display13WM::pipeLineTime(plan.htotal,plan.pixelHz);
        out[2]=uint64_t(static_cast<uint32_t>(plan.status))|
            (uint64_t(plan.allocation)<<32);
        out[3]=plan.normal[0].encoded();out[4]=plan.normal[0].minimum;
        out[5]=plan.transition.encoded();out[6]=plan.transition.minimum;
        out[7]=plan.sagv.encoded();out[8]=plan.sagv.minimum;
        out[9]=maxMinimum;
        out[10]=uint64_t(int64_t(plan.allocation)-int64_t(maxMinimum));
        out[11]=enabledMask;
    }
    __atomic_fetch_or(&dsiGateEvidenceValid,4U,__ATOMIC_RELEASE);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// G13 gate flag parse: boolean flags only (boot_arguments.py asserts
// every literal starts with -wex). Called from display13BoardWiring
// before the prepared check, so even a rejected wiring records the
// level; the gate itself only bites when the profile transport==1.
// G14: the configured level is recorded verbatim, the effective
// level is hard-capped at L2 (capped bit in both receipts).
void XE::parseDSIGate() {
    const bool gatePresent[10]={
        checkKernelArgument("-wex-dsi-gate0"),
        checkKernelArgument("-wex-dsi-gate1"),
        checkKernelArgument("-wex-dsi-gate2"),
        checkKernelArgument("-wex-dsi-gate3"),
        checkKernelArgument("-wex-dsi-gate4"),
        checkKernelArgument("-wex-dsi-gate5"),
        checkKernelArgument("-wex-dsi-gate6"),
        checkKernelArgument("-wex-dsi-gate7"),
        checkKernelArgument("-wex-dsi-gate8"),
        checkKernelArgument("-wex-dsi-gate9")};
    dsiGateLevel=XELP::DSI::Gate::parseLevel(gatePresent);
    dsiGateBlocked=false;
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::configure(dsiGateReceipt,dsiGateReceiptExt,
            dsiGateLevel,gatePresent);
        XELP::DSI::Gate::traceInit(dsiG15Trace);
        __sync_lock_release(&dsiGateLock);
    }
    if(dsiGateAcceptedReleased()) {
        dsiG64Receipt[0]=9;
        dsiG64Receipt[1]=dsiGateLevel|
            (uint64_t(dsiGateEffectiveLevel())<<8)|(1ULL<<16)|
            (uint64_t(checkKernelArgument("-wex-noaccel"))<<24);
        __atomic_store_n(&dsiG64Valid,1U,__ATOMIC_RELEASE);
    }
    SYSLOG("igfx","WEX124 gate configured=%u effective=%u "
        "acceptedReleased=%u noaccel=%u",dsiGateLevel,
        dsiGateEffectiveLevel(),dsiGateAcceptedReleased(),
        checkKernelArgument("-wex-noaccel"));
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    flushDSIGateReceipt();
    if(dsiGateAcceptedReleased())dsiG64StartHeartbeat();
}

// G14 vblank heartbeat window. Called from setupWorkLoop after the
// first successful IRQ enable and before adopt, with no owner/FB
// lock held. It writes no DSI/TE/periodic register and kicks
// nothing: two short IRQ-lock snapshots bracket a 1100ms
// (G19, >1s) unlocked
// sleep, so delivered vblanks prove pipe vblank reached the
// counting path (TE source not separately proven) before the
// accepted veto freezes the counters. No delivered
// vblank stops the level: IRQ is disabled, adopt is skipped and
// the boot falls back to the 15MB GOP desktop with this evidence.
// The false-stop cost is only that safe fallback.
bool XE::dsiGateHeartbeat(IOService *controller) {
    if(!dsiGateDual() || dsiGateEffectiveLevel()<1 ||
       dsiGateEffectiveLevel()>2)return true;
    if(__atomic_exchange_n(&dsiGateHeartbeatDone,1U,__ATOMIC_ACQ_REL))
        return !__atomic_load_n(&dsiGateHeartbeatStopped,__ATOMIC_ACQUIRE);
    auto &irq=display13FBIRQ;
    if(!irq.lock || !irq.base || !adlnIRQOwner(controller)) {
        dsiGateEvidence[0]=uint64_t(XELP::DSI::Gate::Heartbeat::Skipped);
        __atomic_fetch_or(&dsiGateEvidenceValid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
        flushDSIGateReceipt();return true;
    }
    struct Snapshot {
        uint64_t interrupts,vblanks,flips,dsbCompletions;
        // G15r zero-vblank layering: hardware event vs collect vs
        // donor-entry counters, sampled at both window ends.
        uint64_t collectFailures,processIRQ,processDE;
        uint64_t configureVBLRequests,configureVBLSuppressed;
        uint32_t rawOr;
        uint32_t framecount,command,utilPin,iir,ier,imr,master;
        bool powered,enabled;
    };
    const auto snapshot=[&]() {
        Snapshot s {};
        Display13FBIRQIO io {irq.base};
        const auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        s.interrupts=irq.state.interrupts;
        s.vblanks=irq.state.vblanks[0];s.flips=irq.state.flips[0];
        s.dsbCompletions=irq.state.dsbCompletions[0];
        s.rawOr=irq.state.rawOr[0];
        s.collectFailures=irq.state.collectFailures;
        s.processIRQ=irq.processIRQEntries;
        s.processDE=irq.processDEEntries;
        s.configureVBLRequests=irq.configureVBLRequests;
        s.configureVBLSuppressed=irq.configureVBLSuppressed;
        s.enabled=irq.state.enabled && !irq.state.faulted;
        s.powered=Display13FBIRQ::powered(io.read(Display13FBIRQ::Driver),0);
        if(s.powered) {
            s.framecount=io.read(0x70040);
            s.command=io.read(0x6B034);s.utilPin=io.read(0x48408);
            s.iir=io.read(Display13FBIRQ::PipeIIR(0));
            s.ier=io.read(Display13FBIRQ::PipeIIR(0)+4);
            s.imr=io.read(Display13FBIRQ::PipeIIR(0)-4);
            s.master=io.read(Display13FBIRQ::Master);
        }
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        return s;
    };
    dsiG15Mark(XELP::DSI::Gate::StageH0);
    const auto t0=snapshot();
    if(!t0.enabled) {
        dsiGateEvidence[0]=uint64_t(XELP::DSI::Gate::Heartbeat::Skipped);
        __atomic_fetch_or(&dsiGateEvidenceValid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
        flushDSIGateReceipt();return true;
    }
    if(t0.powered)dsiGateCaptureRegs(irq.base);
    uint64_t startTicks=0,startNs=0;clock_get_uptime(&startTicks);
    absolutetime_to_nanoseconds(startTicks,&startNs);
    IOSleep(XELP::DSI::Gate::HeartbeatWindowMs);
    const auto t1=snapshot();
    uint64_t endTicks=0,endNs=0;clock_get_uptime(&endTicks);
    absolutetime_to_nanoseconds(endTicks,&endNs);
    const uint64_t deltaVblanks=t1.vblanks-t0.vblanks;
    const uint64_t deltaFrames=t0.powered && t1.powered ?
        uint32_t(t1.framecount-t0.framecount) : 0;
    const auto verdict=XELP::DSI::Gate::heartbeatVerdict(deltaVblanks,
        deltaFrames);
    dsiG15Mark(XELP::DSI::Gate::StageH1,
        static_cast<uint32_t>(verdict));
    dsiGateEvidence[0]=uint64_t(verdict);
    dsiGateEvidence[1]=deltaVblanks;
    dsiGateEvidence[2]=t1.flips-t0.flips;
    dsiGateEvidence[3]=t1.interrupts-t0.interrupts;
    dsiGateEvidence[4]=t1.dsbCompletions-t0.dsbCompletions;
    dsiGateEvidence[5]=deltaFrames;
    dsiGateEvidence[6]=(endNs-startNs)/1000;
    dsiGateEvidence[7]=t0.command;dsiGateEvidence[8]=t1.command;
    dsiGateEvidence[9]=t0.utilPin;dsiGateEvidence[10]=t1.utilPin;
    dsiGateEvidence[11]=uint64_t(t0.iir)|(uint64_t(t0.ier)<<32);
    dsiGateEvidence[12]=uint64_t(t0.imr)|(uint64_t(t0.master)<<32);
    // G15r trace heartbeat extension (words 37..46,78,79 bit0).
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        dsiG15Trace[37]=uint32_t(t1.rawOr-t0.rawOr);
        dsiG15Trace[38]=t1.collectFailures-t0.collectFailures;
        dsiG15Trace[39]=t1.processIRQ-t0.processIRQ;
        dsiG15Trace[40]=t1.processDE-t0.processDE;
        dsiG15Trace[41]=t1.configureVBLRequests-t0.configureVBLRequests;
        dsiG15Trace[42]=t1.configureVBLSuppressed-t0.configureVBLSuppressed;
        dsiG15Trace[43]=uint64_t(t1.iir)|(uint64_t(t1.ier)<<32);
        dsiG15Trace[44]=uint64_t(t1.imr)|(uint64_t(t1.master)<<32);
        dsiG15Trace[45]=uint64_t(t0.iir)|(uint64_t(t0.ier)<<32);
        dsiG15Trace[46]=uint64_t(t0.imr)|(uint64_t(t0.master)<<32);
        dsiG15Trace[78]=uint64_t(verdict);
        dsiG15Trace[79]|=1ULL;
        __sync_lock_release(&dsiGateLock);
    }
    __atomic_fetch_or(&dsiGateEvidenceValid,1U,__ATOMIC_RELEASE);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    const bool stop=XELP::DSI::Gate::heartbeatStops(verdict);
    if(stop) {
        __atomic_store_n(&dsiGateHeartbeatStopped,1U,__ATOMIC_RELEASE);
        wrapDisplay13FBDisableIRQ(controller);
    }
    dsiG15CaptureClock(1,XELP::DSI::Gate::StageH1);
    flushDSIGateReceipt();
    return !stop;
}

// G19 latch dry-run context: plain values/pointers captured
// under the FB mutex -> owner lock in the pre-veto helper, so
// the dry run itself can live in its own noinline frame (the
// capture helper frame budget is 2048 bytes).
struct G18DryRunContext {
    IOService *fb;
    OSObject *path;
    const Display13WM::Plan *canonicalPlan,*shadowPlan;
    const uint32_t *hwWM;
    const uint64_t *r17;
    uint64_t prereq,identity,faults,pixelHz,clockNativeHz,r3;
    uint64_t firmwareNativeHz,underruns;
    uint32_t bindingStatus,bindingPipe,bindingDdi;
    uint32_t wells,width,height,canonicalHtotal,shadowHtotal;
    uint32_t allocation;
    Display13WM::Latency latency;
    uint32_t ipcRaw,controllerIPC,latency0;
    uint32_t hwPrimaryRaw,hwCursorRaw,hwLinetime;
    uint32_t g18TimingHt,g18TimingVt,g18PipeConf;
    uint32_t g18FrameBefore,g18OtherPlaneMask,g18PoweredMask;
    uint32_t g18DSB[3];
    uint32_t g18ControllerWm0Only;
    Display13DBUF::Range primaryRange,cursorRange;
    bool powered,mapValid,yTiled,ipc;
    bool fitsValid,canonicalFits,shadowFits;
};

static_assert(sizeof(G18DryRunContext)<=48*sizeof(uint64_t),
    "G19 dry-run context exceeds member storage");
static_assert(offsetof(G18DryRunContext,firmwareNativeHz)==
    12*sizeof(uint64_t) &&
    offsetof(G18DryRunContext,underruns)==13*sizeof(uint64_t),
    "G19 inherited-clock member slots moved");
__attribute__((noinline)) void XE::dsiGateG18DryRun(
        const void *contextPtr) {
    using namespace XELP::DSI::Gate;
    const auto &x=*static_cast<const G18DryRunContext *>(
        contextPtr);
    auto &c=display13FBPower;
    uint64_t *r18=dsiG18Receipt;
    IOService *fb=x.fb;
    OSObject *path=x.path;
    const Display13WM::Plan *canonicalPlan=x.canonicalPlan;
    const Display13WM::Plan *shadowPlan=x.shadowPlan;
    const uint32_t *hwWM=x.hwWM;
    const uint64_t *r17=x.r17;
    const uint64_t prereq=x.prereq,identity=x.identity;
    const uint64_t faults=x.faults,pixelHz=x.pixelHz;
    const uint64_t clockNativeHz=x.clockNativeHz;
    const uint64_t r3=x.r3;
    const uint32_t bindingStatus=x.bindingStatus;
    const uint32_t bindingPipe=x.bindingPipe;
    const uint32_t bindingDdi=x.bindingDdi;
    const uint32_t wells=x.wells,width=x.width,height=x.height;
    const uint32_t canonicalHtotal=x.canonicalHtotal;
    const uint32_t shadowHtotal=x.shadowHtotal;
    const uint32_t ipcRaw=x.ipcRaw;
    const uint32_t controllerIPC=x.controllerIPC;
    const uint32_t latency0=x.latency0;
    const uint32_t hwPrimaryRaw=x.hwPrimaryRaw;
    const uint32_t hwCursorRaw=x.hwCursorRaw;
    const uint32_t hwLinetime=x.hwLinetime;
    const uint32_t g18TimingHt=x.g18TimingHt;
    const uint32_t g18TimingVt=x.g18TimingVt;
    const uint32_t g18PipeConf=x.g18PipeConf;
    const uint32_t g18FrameBefore=x.g18FrameBefore;
    const uint32_t g18OtherPlaneMask=x.g18OtherPlaneMask;
    const uint32_t g18PoweredMask=x.g18PoweredMask;
    const uint32_t *g18DSB=x.g18DSB;
    const uint32_t g18ControllerWm0Only=x.g18ControllerWm0Only;
    const auto primaryRange=x.primaryRange;
    const auto cursorRange=x.cursorRange;
    const bool powered=x.powered,mapValid=x.mapValid;
    const bool yTiled=x.yTiled,ipc=x.ipc;
    const bool fitsValid=x.fitsValid;
    const bool canonicalFits=x.canonicalFits;
    const bool shadowFits=x.shadowFits;
    const uint64_t firmwareNativeHz=x.firmwareNativeHz;
    const uint64_t underruns=x.underruns;
    (void)fb;
    uint32_t g18ScalerSize=0,g18FbByte=0,g18PathField=0;
    const auto &pipe=c.pipe[0];
    auto scaler=Display13FBMemory::field<OSObject *>(
        path,0x32C0);
    g18ScalerSize=scaler ?
        uint32_t(scaler->getMetaClass()->getClassSize()) : 0;
    g18FbByte=Display13FBMemory::field<uint8_t>(fb,0x4A48);
    g18PathField=
        Display13FBMemory::field<uint32_t>(path,0x35F0);
    const uint32_t primaryRawExpected=
        Display13DBUF::hardwareRaw(c.dbuf,0,primaryRange);
    const uint32_t cursorRawExpected=
        Display13DBUF::hardwareRaw(c.dbuf,0,cursorRange);
    const uint32_t hwSurf=uint32_t(r17[37]);
    const uint32_t hwLive=uint32_t(r17[37]>>32);
    const uint32_t hwPlaneCtl=uint32_t(r17[7]>>32);
    const uint32_t hwCursorCtl=uint32_t(r17[36]>>32);
    const uint32_t hwPlaneSize=uint32_t(r17[36]);
    const uint32_t canonicalLinetime=
        Display13WM::pipeLineTime(canonicalHtotal,pixelHz);
    const uint32_t shadowLinetime=
        Display13WM::pipeLineTime(shadowHtotal,pixelHz);
    // Fresh clock + timing + frame rereads for the
    // stability checks (reads only, same lock context).
    uint32_t frameAfter=UINT32_MAX,htAgain=UINT32_MAX;
    uint32_t vtAgain=UINT32_MAX;
    uint64_t nativeHzAgain=0;
    if(powered && mapValid) {
        const uintptr_t base=c.map->getVirtualAddress();
        struct ClockIO {
            uintptr_t base;
            bool readable(uint32_t reg) const {
                return reg==Display13Clock::DSSM ||
                    reg==Display13Clock::PLL ||
                    reg==Display13Clock::Control ||
                    reg==Display13Clock::Squash;
            }
            uint32_t read(uint32_t reg) const {
                return *reinterpret_cast<volatile uint32_t *>(
                    base+reg);
            }
        } clockIO {base};
        nativeHzAgain=Display13Clock::read(clockIO,
            display13ClockVariant()).nativeHz();
        auto read=[&](uint32_t reg) {
            return *reinterpret_cast<volatile uint32_t *>(
                base+reg);
        };
        htAgain=read(c.transcoders.timing(0));
        vtAgain=read(c.transcoders.timing(0)+0xC);
        frameAfter=read(0x70040);
    }
    // G19 FrameAdvance: G18a sampled twice <1ms apart and landed
    // in the same ~17ms frame. Wait (reads only, bounded 50ms)
    // for the frame counter to change, then resample. Holding
    // FB mutex + owner lock here is the existing capture context;
    // the IRQ/frame path needs neither lock, and the wait is
    // capped so a stopped pipe cannot hang the boot.
    uint32_t frameWaitUs=0;
    bool frameWaited=false,frameWaitTimeout=false;
    if(powered && mapValid &&
       g18FrameBefore!=UINT32_MAX &&
       frameAfter==g18FrameBefore) {
        frameWaited=true;
        const uintptr_t base=c.map->getVirtualAddress();
        uint64_t startTicks=0,startNs=0;
        clock_get_uptime(&startTicks);
        absolutetime_to_nanoseconds(startTicks,&startNs);
        for(unsigned waitedMs=0;
            waitedMs<FrameAdvanceWaitBudgetUs/1000;++waitedMs) {
            IOSleep(1);
            frameAfter=*reinterpret_cast<volatile uint32_t *>(
                base+0x70040);
            if(frameAfter!=g18FrameBefore)break;
        }
        uint64_t endTicks=0,endNs=0;
        clock_get_uptime(&endTicks);
        absolutetime_to_nanoseconds(endTicks,&endNs);
        frameWaitUs=static_cast<uint32_t>((endNs-startNs)/1000);
        frameWaitTimeout=frameAfter==g18FrameBefore;
    }
    // G19 inherited-clock ClockFits: donor formula result kept
    // verbatim (canonicalFits); pass may come from inheritance.
    const auto inheritedClock=
        Display13WM::inheritedClockFits(
            fitsValid && canonicalFits,fitsValid,clockNativeHz,
            firmwareNativeHz,underruns);
    // verifyWM expectation set with the controller
    // wm0Only byte applied, per plan.
    uint32_t wmFirstIndex[2]={UINT32_MAX,UINT32_MAX};
    uint32_t wmFirstReg[2]={},wmFirstExp[2]={};
    uint32_t wmFirstObs[2]={},wmMismatch[2]={};
    for(unsigned i=0;i<2;++i) {
        for(unsigned level=0;level<9;++level) {
            uint32_t expected=
                Display13WM::expectedHardwareWM(
                    *(i?shadowPlan:canonicalPlan),level,0);
            if(g18ControllerWm0Only &&
               ((level>=1 && level<=5) || level==6))
                expected=0;
            if(hwWM[level]!=expected) {
                wmMismatch[i]|=1U<<level;
                if(wmFirstIndex[i]==UINT32_MAX) {
                    wmFirstIndex[i]=level;
                    wmFirstReg[i]=
                        Display13WM::hardwareWMRegister(
                            level);
                    wmFirstExp[i]=expected;
                    wmFirstObs[i]=hwWM[level];
                }
            }
        }
    }
    const uint32_t htTotal=
        ((g18TimingHt>>16)&0x3FFF)+1;
    const uint32_t htActive=(g18TimingHt&0x3FFF)+1;
    const uint32_t vtTotal=
        ((g18TimingVt>>16)&0x3FFF)+1;
    const uint64_t periodUs=pixelHz ?
        (uint64_t(canonicalHtotal)*vtTotal*1000000+
            pixelHz-1)/pixelHz : 0;
    // G19 WMRegisters check uses the enabled-only match:
    // firmware programs only normal0+SAGV, so full verifyWM
    // equality measures policy distance, not a latch dead
    // point. The full-set mismatch mask/first mismatch are
    // still recorded ([26..29], shadow subset) as the debt a
    // future program step must close; they no longer fail
    // check 20 by themselves.
    const auto enabledCan=
        Display13WM::compareEnabledHardwareWM(
            *canonicalPlan,hwWM,canonicalLinetime);
    const auto enabledShadow=
        Display13WM::compareEnabledHardwareWM(
            *shadowPlan,hwWM,shadowLinetime);
    const bool cursorActive=(hwCursorCtl&0x27)!=0;
    uint32_t pass=0;
    auto check=[&](unsigned index,bool ok) {
        if(ok)pass|=1U<<index;
    };
    check(0,bindingStatus==static_cast<uint32_t>(
            TGLFBBinding::Status::Complete) &&
        bindingPipe==0 && bindingDdi==0);
    check(1,g18ScalerSize>=0x58 && !g18FbByte &&
        !g18PathField);
    check(2,g18PipeConf!=UINT32_MAX &&
        (g18PipeConf&0xC0000000U)==0xC0000000U);
    check(3,pipe.wmProgram[0].status==
        Display13WM::Status::Complete &&
        (!cursorActive || pipe.wmProgram[1].status==
            Display13WM::Status::Complete));
    check(4,primaryRawExpected!=UINT32_MAX &&
        cursorRawExpected!=UINT32_MAX);
    check(5,inheritedClock.pass);
    check(6,canonicalPlan->status==
        Display13WM::Status::Complete &&
        canonicalPlan->normal[0].enable &&
        canonicalPlan->sagv.enable);
    check(7,powered);
    check(8,g18TimingHt!=UINT32_MAX &&
        g18TimingVt!=UINT32_MAX && htTotal==1440 &&
        htActive==width/2 && !(width&1) &&
        vtTotal>=height && periodUs>=1000 &&
        periodUs<=100000);
    check(9,g18PipeConf!=UINT32_MAX &&
        (g18PipeConf&0xC0000000U)==0xC0000000U &&
        hwPlaneCtl!=UINT32_MAX &&
        (hwPlaneCtl&(1U<<31)) &&
        Display13WM::supportedRGBControl(hwPlaneCtl) &&
        (((hwPlaneCtl>>10)&7)==4)==yTiled &&
        hwCursorCtl!=UINT32_MAX && !cursorActive);
    check(10,!g18OtherPlaneMask);
    check(11,g18DSB[0]!=UINT32_MAX &&
        g18DSB[1]!=UINT32_MAX &&
        g18DSB[2]!=UINT32_MAX &&
        !((g18DSB[0]|g18DSB[1]|g18DSB[2])&
            ((1U<<31)|1U)));
    check(12,nativeHzAgain &&
        nativeHzAgain==clockNativeHz);
    check(13,htAgain==g18TimingHt &&
        vtAgain==g18TimingVt);
    check(14,hwLinetime==canonicalLinetime);
    check(15,hwPlaneSize==
        ((uint32_t(height-1)<<16)|(width-1)));
    check(16,hwPrimaryRaw==primaryRawExpected);
    check(17,hwCursorRaw==cursorRawExpected);
    check(18,ipcRaw!=UINT32_MAX);
    check(19,hwSurf==pipe.wmSurface[0]);
    check(20,enabledCan.complete);
    check(21,g18FrameBefore!=UINT32_MAX &&
        frameAfter!=UINT32_MAX &&
        frameAfter!=g18FrameBefore &&
        uint32_t(frameAfter-g18FrameBefore)<0x80000000U);
    check(22,hwLive==pipe.wmSurface[0]);
    const uint32_t firstFail=g18FirstFail(pass);
    // First-fail register/expected/observed where the
    // check has a single register; otherwise zeros and
    // the decoder names the check.
    uint32_t failReg=0,failExp=0,failObs=0;
    switch(firstFail) {
    case 2: case 9:
        failReg=c.transcoders.control(0);
        failExp=0xC0000000U;failObs=g18PipeConf;break;
    case 8: case 13:
        failReg=c.transcoders.timing(0);
        failExp=htAgain;failObs=g18TimingHt;break;
    case 14:
        failReg=0x45270;failExp=canonicalLinetime;
        failObs=hwLinetime;break;
    case 15:
        failReg=0x70190;
        failExp=(uint32_t(height-1)<<16)|(width-1);
        failObs=hwPlaneSize;break;
    case 16:
        failReg=0x7027C;failExp=primaryRawExpected;
        failObs=hwPrimaryRaw;break;
    case 17:
        failReg=0x7017C;failExp=cursorRawExpected;
        failObs=hwCursorRaw;break;
    case 19:
        failReg=0x7019C;failExp=pipe.wmSurface[0];
        failObs=hwSurf;break;
    case 20:
        failReg=wmFirstReg[0];failExp=wmFirstExp[0];
        failObs=wmFirstObs[0];break;
    case 22:
        failReg=0x701AC;failExp=pipe.wmSurface[0];
        failObs=hwLive;break;
    default:break;
    }
    r18[2]=prereq;r18[3]=identity;r18[4]=r3;
    r18[5]=uint64_t(wells)|
        (uint64_t(g18PoweredMask)<<32);
    r18[6]=pass;
    r18[7]=(~pass)&((1U<<G18CheckCount)-1);
    r18[8]=uint64_t(firstFail)|(uint64_t(failReg)<<32);
    r18[9]=uint64_t(failExp)|(uint64_t(failObs)<<32);
    r18[10]=uint64_t(fitsValid &&
            shadowFits)|
        (uint64_t(hwLinetime==shadowLinetime)<<1)|
        (uint64_t(!wmMismatch[1])<<2)|
        (uint64_t(wmFirstIndex[1]&0xFF)<<8)|
        (uint64_t(wmMismatch[1])<<16);
    r18[11]=uint64_t(g18ControllerWm0Only&0xFF)|
        (uint64_t(pipe.wm0Only[0])<<8)|
        (uint64_t(pipe.wm0Only[1])<<16)|
        (uint64_t(static_cast<uint32_t>(
            pipe.wm[0].status)&0xFF)<<24)|
        (uint64_t(pipe.wm[0].htotal)<<32);
    r18[12]=uint64_t(g18ScalerSize)|
        (uint64_t(g18FbByte&0xFF)<<32)|
        (uint64_t(g18PathField&0xFFFFFF)<<40);
    r18[15]=uint64_t(g18FrameBefore)|
        (uint64_t(frameAfter)<<32);
    r18[16]=clockNativeHz;r18[17]=pixelHz;
    r18[18]=uint64_t(primaryRawExpected)|
        (uint64_t(hwPrimaryRaw)<<32);
    r18[19]=uint64_t(cursorRawExpected)|
        (uint64_t(hwCursorRaw)<<32);
    r18[20]=uint64_t(pipe.wmSurface[0])|
        (uint64_t(hwSurf)<<32);
    r18[21]=uint64_t(hwLive)|(uint64_t(ipcRaw)<<32);
    r18[22]=uint64_t(hwPlaneCtl)|
        (uint64_t(hwCursorCtl)<<32);
    r18[23]=uint64_t(hwPlaneSize)|
        (uint64_t(hwLinetime&0xFFFF)<<32)|
        (uint64_t(canonicalLinetime&0xFFFF)<<48);
    r18[24]=uint64_t(g18DSB[0])|
        (uint64_t(g18DSB[1])<<32);
    r18[25]=uint64_t(g18DSB[2])|
        (uint64_t(g18OtherPlaneMask)<<32);
    r18[26]=uint64_t(wmFirstIndex[0])|
        (uint64_t(wmFirstReg[0])<<32);
    r18[27]=uint64_t(wmFirstExp[0])|
        (uint64_t(wmFirstObs[0])<<32);
    r18[28]=uint64_t(wmFirstIndex[1])|
        (uint64_t(wmFirstReg[1])<<32);
    r18[29]=uint64_t(wmFirstExp[1])|
        (uint64_t(wmFirstObs[1])<<32);
    r18[33]=faults;
    // Enabled-only match for both domains (Kimi G17):
    // firmware enables normal0+SAGV only, so full
    // equality is policy distance. Pure CPU on the
    // already-sampled registers; G19 canonical is
    // 4060/82 and 2880/58 is the shadow comparison.
    r18[74]=uint64_t(enabledCan.matchMask)|
        (uint64_t(enabledCan.mismatchMask)<<32);
    r18[75]=uint64_t(enabledShadow.matchMask)|
        (uint64_t(enabledShadow.mismatchMask)<<32);
    r18[76]=uint64_t(enabledShadow.enabledMask)|
        (uint64_t(enabledCan.complete)<<32)|
        (uint64_t(enabledShadow.complete)<<40);
    // WM0 rounding inputs: blocks-per-line, latency0,
    // IPC raw vs controller byte vs value used.
    const uint32_t bpl=(width*4+511)/512+1;
    r18[77]=uint64_t(bpl&0xFFFF)|
        (uint64_t(latency0&0xFFFF)<<16)|
        (uint64_t(ipcRaw&0xFF)<<32)|
        (uint64_t(controllerIPC&0xFF)<<40)|
        (uint64_t(ipc)<<48);
    r18[78]=uint64_t(hwWM[0]&0xFFF)|
        (uint64_t(canonicalPlan->normal[0].
            blocks&0xFFF)<<16)|
        (uint64_t(shadowPlan->normal[0].
            blocks&0xFFF)<<32);
    r18[79]=uint64_t(fitsValid &&
            shadowFits)|
        (uint64_t(hwLinetime==shadowLinetime)<<1)|
        (uint64_t(enabledShadow.complete)<<2)|
        (uint64_t(!wmMismatch[1])<<3);
    // G19 words [80..87]. ipcUsed=ipcRaw plan: same inputs as
    // canonical but ipc from the hardware register bit only
    // (0x45004 bit3), not the controller byte. Pure CPU; the
    // WM0 value is recorded beside hardware 0x70240 so the
    // 21-vs-22-block question is answered by the receipt.
    const auto ipcRawPlan=Display13WM::plan(width,
        canonicalHtotal,pixelHz,x.allocation,x.latency,
        (ipcRaw&8)!=0,yTiled,height);
    r18[80]=uint64_t(inheritedClock.donorFits)|
        (uint64_t(inheritedClock.inherited)<<1)|
        (uint64_t(inheritedClock.pass)<<2)|
        (uint64_t(firmwareNativeHz!=0)<<3)|
        (uint64_t(underruns==0)<<4)|
        (uint64_t(frameWaited)<<5)|
        (uint64_t(frameWaitTimeout)<<6)|
        (uint64_t(ipcRawPlan.status==
            Display13WM::Status::Complete)<<7)|
        (uint64_t(ipcRawPlan.normal[0].encoded()==
            hwWM[0])<<8);
    r18[81]=firmwareNativeHz;
    r18[82]=underruns;
    r18[83]=uint64_t(frameWaitUs)|
        (uint64_t(FrameAdvanceWaitBudgetUs)<<32);
    r18[84]=uint64_t(ipcRawPlan.normal[0].encoded())|
        (uint64_t(ipcRawPlan.normal[0].lines)<<32);
    r18[85]=uint64_t(static_cast<uint32_t>(
            ipcRawPlan.status))|
        (uint64_t(ipcRawPlan.normal[0].minimum)<<32);
    r18[86]=uint64_t(ipcRawPlan.sagv.encoded())|
        (uint64_t(ipcRawPlan.transition.encoded())<<32);
    r18[87]=uint64_t(canonicalHtotal)|
        (uint64_t(shadowHtotal)<<32);
}

// G16 pre-veto WM observation. Donor order is allocate -> IRQ ->
// heartbeat -> adopt -> latency -> accepted -> WM/DBUF/scanout, so
// at L2 the accepted veto left both WM plans unsampled (G15r
// all-zero groups: missing data, not plan failure). This one-shot
// helper runs after the pre-veto snapshot and before the veto
// poisons memory/clock/watermark/DBUF state. It re-proves the
// strict pipe0 identity under the established FB mutex -> owner
// lock order, reads the real plane/DDB/latency inputs exactly as
// adlnWMSetup would, evaluates canonical 4060/82 plus shadow
// 2880/58 (shadow even when canonical fails) and primary-only
// clockFits at the freshly read CDCLK, and records everything in
// WEXDSIG16WMReceipt plus the ext WM-shadow words. G17 rides
// the same capture: real hardware WM registers compared with
// both encoded plans, current/next-tier fits, and the missing
// active-clock certificates, in WEXDSIG17WMHardwareReceipt.
// It writes no
// register, plane WM field or pipe WM state, calls no donor org,
// latches no fault, and its result cannot change the veto: a
// missing sample records its first reason and the veto proceeds.
__attribute__((noinline)) void XE::dsiGateCapturePreVetoWM(
        IOService *that) {
    using namespace XELP::DSI::Gate;
    if(!dsiGateDual() || dsiGateEffectiveLevel()!=2)return;
    if(__atomic_exchange_n(&dsiG16Done,1U,__ATOMIC_ACQ_REL))return;
    auto &c=display13FBPower;
    uint64_t *r=dsiG16Receipt;
    uint64_t *r17=dsiG17Receipt;
    uint64_t *r18=dsiG18Receipt;
    r[0]=1;r17[0]=1;r18[0]=2; // G19 receipt v2
    uint32_t g17VerdictValue=UINT32_MAX;
    bool g17Sampled=false,g17Powered=false;
    uint32_t g18VerdictValue=UINT32_MAX;
    bool g18Sampled=false,g18Powered=false;
    const uint32_t bit2Before=
        (__atomic_load_n(&dsiGateEvidenceValid,__ATOMIC_ACQUIRE)&4)?1:0;
    uint64_t prereq=1ULL<<0; // dual-link effective L2
    // G19 inherited-clock inputs, sampled before any lock is
    // taken here: pipe0 underruns under the IRQ lock, and the
    // firmware CDCLK snapshot (trace slot0 nativeHz, captured
    // after allocate; no clock write is admitted at L2, so it
    // is the inherited firmware value). Unavailable stays
    // UINT64_MAX/0 and inheritance simply does not apply.
    // Member slots 12/13 of the dry-run context (see the
    // offsetof asserts above): keeping these two uint64 values
    // off this frame is what keeps it inside the 2048 budget.
    dsiG18Context[13]=UINT64_MAX;
    if(display13FBIRQ.lock) {
        const auto saved=IOSimpleLockLockDisableInterrupt(
            display13FBIRQ.lock);
        dsiG18Context[13]=display13FBIRQ.state.underruns[0];
        IOSimpleLockUnlockEnableInterrupt(display13FBIRQ.lock,
            saved);
    }
    dsiG18Context[12]=
        (dsiG15Trace[79]&2ULL) ? dsiG15Trace[53] : 0;
    uint32_t outcome=G16Unavailable,reason=G16None,source=G16AllocNone;
    auto finish=[&]() {
        const uint32_t bit2After=
            (__atomic_load_n(&dsiGateEvidenceValid,__ATOMIC_ACQUIRE)&4)?1:0;
        r[1]=uint64_t(outcome)|(uint64_t(reason)<<8)|
            (uint64_t(source)<<16)|(uint64_t(bit2Before)<<24)|
            (uint64_t(bit2After)<<32)|
            (uint64_t(dsiGateEffectiveLevel())<<40)|
            (uint64_t(dsiGateLevel)<<48);
        r[2]=prereq;
        // G17 shares this capture: on an early stop it records
        // the missing-sample class only (Power/Identity/
        // NotReady), never a hardware verdict.
        if(g17VerdictValue==UINT32_MAX) {
            g17VerdictValue=reason==G16Power ? G17Power :
                (reason==G16Controller || reason==G16Framebuffer ||
                 reason==G16BoundPipe || reason==G16SinglePath ||
                 reason==G16Binding || reason==G16PlanePort ||
                 reason==G16DualWMIdentity ||
                 reason==G16LockObject) ? G17Identity :
                G17NotReady;
            r17[2]=prereq;r17[3]=r[4];r17[4]=r[3];r17[5]=r[5];
            r17[51]=r[46];
        }
        r17[1]=uint64_t(g17VerdictValue)|(uint64_t(reason)<<8)|
            (uint64_t(dsiGateEffectiveLevel())<<16)|
            (uint64_t(dsiGateLevel)<<24)|
            (uint64_t(g17Sampled)<<32)|(uint64_t(g17Powered)<<40);
        // G18a shares this capture the same way: early stop
        // records the missing-sample class only.
        if(g18VerdictValue==UINT32_MAX) {
            g18VerdictValue=reason==G16Power ? G18Power :
                (reason==G16Controller || reason==G16Framebuffer ||
                 reason==G16BoundPipe || reason==G16SinglePath ||
                 reason==G16Binding || reason==G16PlanePort ||
                 reason==G16DualWMIdentity ||
                 reason==G16LockObject) ? G18Identity :
                G18NotReady;
            r18[2]=prereq;r18[3]=r[4];r18[4]=r[3];r18[33]=r[46];
        }
        r18[1]=uint64_t(g18VerdictValue)|(uint64_t(reason)<<8)|
            (uint64_t(dsiGateEffectiveLevel())<<16)|
            (uint64_t(dsiGateLevel)<<24)|
            (uint64_t(g18Sampled)<<32)|(uint64_t(g18Powered)<<40);
        __atomic_store_n(&dsiG16Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiG17Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiG18Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    };
    if(!that || that!=c.controller ||
       that->getMetaClass()->getClassSize()<0x1C20) {
        reason=G16Controller;finish();return;
    }
    prereq|=1ULL<<1;
    auto fb=__atomic_load_n(&c.pipe[0].memoryFramebuffer,
        __ATOMIC_ACQUIRE);
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90) {
        reason=G16Framebuffer;finish();return;
    }
    prereq|=1ULL<<2;
    fb->retain();
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);
    if(!mutex || !c.lock) {
        reason=G16LockObject;fb->release();finish();return;
    }
    // Established order: FB recursive mutex, then owner lock
    // (adlnWMEnable -> adlnWMSetup). Identity is revalidated
    // inside; nothing here publishes or takes the IRQ lock.
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    do {
        uint64_t identity=0;
        if(__atomic_load_n(&c.pipe[0].memoryFramebuffer,
               __ATOMIC_ACQUIRE)==fb)identity|=1ULL<<0;
        if(Display13FBMemory::boundPipe(c.pipe,fb)==0) {
            identity|=1ULL<<1;prereq|=1ULL<<3;
        }
        auto path=Display13FBMemory::singlePath<OSObject *>(fb);
        if(path && path->getMetaClass()->getClassSize()>=0x3730) {
            identity|=1ULL<<2;prereq|=1ULL<<4;
        }
        auto plane=path && (prereq&(1ULL<<4)) ?
            Display13FBMemory::field<OSObject *>(path,0x32C8) : nullptr;
        auto port=path && (prereq&(1ULL<<4)) ?
            Display13FBMemory::field<OSObject *>(path,0x3648) : nullptr;
        if(plane && plane->getMetaClass()->getClassSize()>=0x1C8 &&
           Display13FBMemory::field<IOService *>(plane,0x68)==fb)
            identity|=1ULL<<3;
        if(port && c.dsiPort && port==c.dsiPort)identity|=1ULL<<4;
        if(Display13FBMemory::field<void *>(fb,0x1D0)==c.controller)
            identity|=1ULL<<5;
        if(c.transcoders.dsi0Pipe==0)identity|=1ULL<<6;
        if(path && (prereq&(1ULL<<4)) &&
           Display13FBMemory::field<uint32_t>(path,0x3640)==0 &&
           Display13FBMemory::field<uint32_t>(path,0x3644)==2)
            identity|=1ULL<<7;
        r[4]=identity;
        r[44]=Display13FBMemory::field<uint32_t>(fb,0x1DC)|
            (uint64_t(dsiLogicalSurface(fb)!=0)<<32);
        if(!(prereq&(1ULL<<3))) {reason=G16BoundPipe;break;}
        if(!(prereq&(1ULL<<4))) {reason=G16SinglePath;break;}
        const auto binding=adlnInspectPathBinding(fb,path,
            adlnPlatform,adlnOutputWiring,true);
        r[3]=uint64_t(static_cast<uint32_t>(binding.status))|
            (uint64_t(binding.pipe&0xFF)<<16)|
            (uint64_t(binding.ddi&0xFF)<<24)|
            (uint64_t(binding.plane&0xFFFF)<<32)|
            (uint64_t(binding.framebuffer&0xFFFF)<<48);
        if(binding.status!=TGLFBBinding::Status::Complete ||
           binding.pipe!=0 || binding.ddi!=0) {
            reason=G16Binding;break;
        }
        prereq|=1ULL<<5;
        if(!(identity&(1ULL<<3)) || !port ||
           port->getMetaClass()->getClassSize()<0x580) {
            reason=G16PlanePort;break;
        }
        prereq|=1ULL<<6;
        if(c.pipe[0].destroyingPath || c.pipe[0].wmProgramming ||
           c.pipe[0].wmCommitting || c.pipe[0].wmPending) {
            reason=G16PipeBusy;break;
        }
        prereq|=1ULL<<7;
        if(display13FBWatermarkHooksReady)prereq|=1ULL<<8;
        if(c.engineEnabled)prereq|=1ULL<<9;
        if(c.dbuf.begun && !c.dbuf.faulted && !(c.dbuf.updating&1))
            prereq|=1ULL<<10;
        const uint64_t faults=
            uint64_t(c.bridge.state.faulted)|
            (uint64_t(c.clockFaulted)<<1)|
            (uint64_t(c.memoryFaulted)<<2)|
            (uint64_t(c.watermarkFaulted)<<3)|
            (uint64_t(c.dbuf.faulted)<<4);
        r[46]=faults;
        r[47]=uint64_t(display13FBWatermarkHooksReady)|
            (uint64_t(c.bridge.begun)<<8)|
            (uint64_t(c.bridge.bootAdopted)<<16)|
            (uint64_t(c.engineEnabled)<<24);
        if(!faults)prereq|=1ULL<<11;
        if(c.latency.status==Display13WM::Status::Complete)
            prereq|=1ULL<<12;
        const bool mapValid=c.map && c.map->getLength()==0x1000000 &&
            c.map->getVirtualAddress();
        if(mapValid)prereq|=1ULL<<13;
        // Latency and DBUF state are recorded even when a later
        // prerequisite stops the evaluation.
        r[22]=uint64_t(static_cast<uint32_t>(c.latency.status))|
            (uint64_t(c.latency.sagvUs)<<32);
        uint64_t latencyUs=0;
        for(unsigned i=0;i<6;++i)
            latencyUs|=uint64_t(c.latency.us[i]&0xFF)<<(8*i);
        r[23]=latencyUs;
        r[24]=uint64_t(c.latency.raw[0])|
            (uint64_t(c.latency.raw[1])<<32);
        r[25]=uint64_t(c.dbuf.requested)|
            (uint64_t(c.dbuf.powered)<<32);
        r[26]=uint64_t(c.dbuf.consumers)|
            (uint64_t(c.dbuf.owned)<<32)|
            (uint64_t(c.dbuf.selected&0xFFFF)<<48)|
            (uint64_t(c.dbuf.updating&0xFF)<<56);
        r[45]=c.dbuf.initialRequests;
        const auto &tracked=c.dbuf.pipe[0];
        r[11]=uint64_t(tracked.cursor.start&0xFFFF)<<16|
            (uint64_t(tracked.cursor.end&0xFFFF)<<32)|
            (uint64_t(tracked.consumers&0xFFFF)<<48);
        r[12]=uint64_t(tracked.primary.start&0xFFFF)|
            (uint64_t(tracked.primary.end&0xFFFF)<<16)|
            (uint64_t(tracked.cursor.start&0xFFFF)<<32)|
            (uint64_t(tracked.cursor.end&0xFFFF)<<48);
        r[13]=tracked.pendingRaw;
        // Plane inputs exactly as adlnWMSetup reads them.
        const uint32_t planeSize=
            Display13FBMemory::field<uint32_t>(plane,0x11C);
        const uint32_t width=(planeSize&0x1FFF)+1;
        const uint32_t height=((planeSize>>16)&0x1FFF)+1;
        const uint32_t ctl=
            Display13FBMemory::field<uint32_t>(plane,0x100);
        const uint32_t pendingRaw=
            Display13FBMemory::field<uint32_t>(plane,0x10C);
        const uint32_t rawHtotal=
            (Display13FBMemory::field<uint16_t>(path,0x13A)&0x3FFF)+1;
        r[6]=uint64_t(width)|(uint64_t(height)<<32);
        r[7]=ctl;
        r[8]=rawHtotal;
        r[43]=planeSize;
        r[10]=pendingRaw;
        const auto pendingRange=
            Display13DBUF::hardwareRange(c.dbuf,0,pendingRaw);
        if(pendingRange.start!=UINT32_MAX)
            r[10]|=(uint64_t(pendingRange.start&0xFFFF)<<32);
        r[11]|=uint64_t(pendingRange.end==UINT32_MAX ? 0 :
            pendingRange.end&0xFFFF);
        // Fresh actual CDCLK via the verified read-only path;
        // never adlnClockReadout (its failure latches clockFaulted
        // and overwrites c.clock) and never ClockSet.
        Display13Clock::Readout clock;
        uint32_t wells=0,hwCtl=0,ipcRaw=UINT32_MAX;
        uint32_t hwPrimaryRaw=0,hwCursorRaw=0;
        // G17 hardware snapshot (powered bank only, read-only).
        uint32_t hwWM[Display13WM::HardwareWMEntries] {};
        uint32_t hwCursorWM[Display13WM::HardwareWMEntries] {};
        uint32_t hwLinetime=0,hw4438C=0;
        bool powered=false;
        // G18a dry-run raw inputs (scalars only; expansion
        // samples go straight into the member receipt).
        uint32_t g18TimingHt=UINT32_MAX,g18TimingVt=UINT32_MAX;
        uint32_t g18PipeConf=UINT32_MAX,g18FrameBefore=UINT32_MAX;
        uint32_t g18DSB[3]={UINT32_MAX,UINT32_MAX,UINT32_MAX};
        uint32_t g18OtherPlaneMask=0,g18PoweredMask=0;
        uint32_t g18ScalerSize=0,g18FbByte=0,g18PathField=0;
        const uint32_t g18ControllerWm0Only=
            Display13FBMemory::field<uint8_t>(that,0x1B0B);
        if(mapValid) {
            const uintptr_t base=c.map->getVirtualAddress();
            auto read=[&](uint32_t reg) {
                return *reinterpret_cast<volatile uint32_t *>(
                    base+reg);
            };
            struct ClockIO {
                uintptr_t base;
                bool readable(uint32_t reg) const {
                    return reg==Display13Clock::DSSM ||
                        reg==Display13Clock::PLL ||
                        reg==Display13Clock::Control ||
                        reg==Display13Clock::Squash;
                }
                uint32_t read(uint32_t reg) const {
                    return *reinterpret_cast<volatile uint32_t *>(
                        base+reg);
                }
            } clockIO {base};
            clock=Display13Clock::read(clockIO,
                display13ClockVariant());
            wells=read(0x45404);
            powered=Display13FBIRQ::powered(wells,0);
            if(powered) {
                // Unpowered banks are never read (adlnWMSetup
                // gates IPC the same way).
                hwCtl=read(0x70180);
                ipcRaw=read(0x45004);
                hwPrimaryRaw=read(0x7027C);
                hwCursorRaw=read(0x7017C);
                hw4438C=read(0x4438C);
                hwLinetime=read(0x45270);
                r[27]=uint64_t(hw4438C)|(uint64_t(hwLinetime)<<32);
                r[45]|=uint64_t(hwLinetime)<<32;
                // G17: real primary/cursor WM registers plus the
                // live-surface/frame/DSB evidence the latch proof
                // would consume. Reads only; no posting write, no
                // surface trigger, no frame wait.
                for(unsigned i=0;i<9;++i) {
                    hwWM[i]=read(Display13WM::hardwareWMRegister(i));
                    hwCursorWM[i]=read(0x70140+
                        (Display13WM::hardwareWMRegister(i)-0x70240));
                }
                hwWM[9]=hwLinetime;hwCursorWM[9]=hwLinetime;
                r17[34]=uint64_t(hwLinetime)|(uint64_t(hw4438C)<<32);
                r17[35]=uint64_t(hwPrimaryRaw)|
                    (uint64_t(hwCursorRaw)<<32);
                r17[36]=uint64_t(read(0x70190))|
                    (uint64_t(read(0x70080))<<32);
                r17[37]=uint64_t(read(0x7019C))|
                    (uint64_t(read(0x701AC))<<32);
                r17[38]=uint64_t(read(0x70040))|
                    (uint64_t(read(0x70008))<<32);
                r17[39]=uint64_t(read(
                        Display13FBIRQ::DSBControl(0,0)))|
                    (uint64_t(read(
                        Display13FBIRQ::DSBControl(0,1)))<<32);
                r17[40]=uint64_t(read(
                        Display13FBIRQ::DSBControl(0,2)))|
                    (uint64_t(read(0x70280))<<32);
                // G18a expansion, same powered bank, reads only:
                // timing/conf/frame for the latch-order replay,
                // pipe0 plane2..5 ctl/DDB/WM, DBUF/MBUS
                // neighbourhood, and pipes B/C where powered
                // (unpowered banks are never read).
                struct RawIO {
                    uintptr_t base;
                    uint32_t read(uint32_t reg) const {
                        return *reinterpret_cast<volatile uint32_t *>(
                            base+reg);
                    }
                } rawIO {base};
                const uint32_t timingReg=
                    c.transcoders.timing(0);
                g18TimingHt=read(timingReg);
                g18TimingVt=read(timingReg+0xC);
                g18PipeConf=Display13Transcoder::control(
                    rawIO,0,c.transcoders);
                g18FrameBefore=uint32_t(r17[38]);
                for(unsigned d=0;d<3;++d)
                    g18DSB[d]=read(
                        Display13FBIRQ::DSBControl(0,d));
                r18[13]=uint64_t(timingReg)|
                    (uint64_t(g18TimingHt)<<32);
                r18[14]=uint64_t(g18TimingVt)|
                    (uint64_t(g18PipeConf)<<32);
                r18[30]=uint64_t(read(0x45008))|
                    (uint64_t(read(0x44FE8))<<32);
                r18[31]=uint64_t(read(0x44300))|
                    (uint64_t(read(0x44304))<<32);
                r18[32]=uint64_t(ipcRaw)|
                    (uint64_t(hw4438C)<<32);
                for(unsigned planeIdx=1;planeIdx<5;++planeIdx) {
                    const uint32_t ctlReg=0x70180+0x100*planeIdx;
                    const uint32_t ctl=read(ctlReg);
                    if(ctl&(1U<<31))
                        g18OtherPlaneMask|=1U<<(planeIdx-1);
                    uint64_t *out=&r18[34+6*(planeIdx-1)];
                    out[0]=uint64_t(ctl)|
                        (uint64_t(read(ctlReg+0xFC))<<32);
                    const uint32_t wmBase=ctlReg+0xC0;
                    const uint32_t offs[9]={0,4,8,0xC,0x10,0x14,
                        0x28,0x18,0x1C};
                    for(unsigned i=0;i<9;++i) {
                        const uint32_t value=read(wmBase+offs[i]);
                        if(i&1)out[1+i/2]|=uint64_t(value)<<32;
                        else out[1+i/2]=value;
                    }
                }
                for(unsigned p=0;p<3;++p)
                    if(Display13FBIRQ::powered(wells,p))
                        g18PoweredMask|=1U<<p;
                for(unsigned p=1;p<3;++p) {
                    uint64_t *out=&r18[58+8*(p-1)];
                    const bool bankPowered=
                        Display13FBIRQ::powered(wells,p);
                    out[0]=bankPowered;
                    if(!bankPowered)continue;
                    const uint32_t bank=0x1000*p;
                    out[0]|=uint64_t(read(0x70008+bank))<<32;
                    out[1]=uint64_t(read(0x70180+bank))|
                        (uint64_t(read(0x70080+bank))<<32);
                    out[2]=uint64_t(read(0x7027C+bank))|
                        (uint64_t(read(0x7017C+bank))<<32);
                    out[3]=uint64_t(read(0x70240+bank))|
                        (uint64_t(read(0x70258+bank))<<32);
                    out[4]=uint64_t(read(0x45270+4*p))|
                        (uint64_t(read(0x70040+bank))<<32);
                    uint32_t mask=0;
                    uint32_t ctls[4];
                    for(unsigned planeIdx=1;planeIdx<5;
                            ++planeIdx) {
                        ctls[planeIdx-1]=
                            read(0x70180+bank+0x100*planeIdx);
                        if(ctls[planeIdx-1]&(1U<<31))
                            mask|=1U<<(planeIdx-1);
                    }
                    out[5]=uint64_t(mask)|
                        (uint64_t(ctls[0])<<32);
                    out[6]=uint64_t(ctls[1])|
                        (uint64_t(ctls[2])<<32);
                    out[7]=ctls[3];
                }
            }
        }
        r[5]=uint64_t(wells)|(uint64_t(powered)<<32)|
            (uint64_t(c.engineEnabled)<<40)|
            (uint64_t(c.dbuf.begun)<<48)|
            (uint64_t(c.dbuf.joined)<<56);
        r[7]|=uint64_t(hwCtl)<<32;
        r[8]|=uint64_t(ipcRaw)<<32;
        r[13]|=uint64_t(hwPrimaryRaw)<<32;
        r[14]=hwCursorRaw;
        r[28]=uint64_t(static_cast<uint32_t>(clock.status))|
            (uint64_t(clock.refIndex&0xFF)<<8)|
            (uint64_t(clock.ratio&0xFF)<<16)|
            (uint64_t(clock.divider&0xFF)<<24)|
            (uint64_t(clock.refKHz)<<32);
        r[29]=uint64_t(clock.cdclkKHz)|
            (uint64_t(clock.maxKHz)<<32);
        r[30]=clock.nativeHz();r[31]=clock.nativeMaxHz();
        r[32]=uint64_t(clock.dssm)|(uint64_t(clock.pll)<<32);
        r[33]=uint64_t(clock.control)|(uint64_t(clock.squash)<<32);
        const uint32_t decimal=clock.cdclkKHz ?
            (2*clock.cdclkKHz+500)/1000-2 : 0;
        r[48]=uint64_t(decimal)|
            (uint64_t(clock.control&0x7FF)<<32);
        if(powered)prereq|=1ULL<<14;
        const bool rgb=Display13WM::supportedRGBControl(ctl);
        const bool yTiled=((ctl>>10)&7)==4;
        const uint32_t controllerIPC=
            Display13FBMemory::field<uint8_t>(that,0x1B4C);
        const bool ipc=powered &&
            ((ipcRaw&8) || controllerIPC);
        const bool dualWM=Display13WM::dualLinkWM(
            dsiProfile.transport,adlnOutputWiring.dsi,0,
            c.transcoders.dsi0Pipe,dsiLifecycleTarget(fb,path),
            binding.status==TGLFBBinding::Status::Complete &&
                binding.pipe==0 && binding.ddi==0);
        r[9]=uint64_t(ipc)|(uint64_t(rgb)<<8)|
            (uint64_t(yTiled)<<16)|
            (uint64_t(controllerIPC&0xFF)<<24)|
            (uint64_t(dualWM)<<32);
        if(rgb)prereq|=1ULL<<15;
        if(dualWM)prereq|=1ULL<<17;
        if(clock.status==Display13Clock::Status::Complete)
            prereq|=1ULL<<18;
        // Allocation sources: pending (donor input) first, then
        // tracked primary, then hardware register; fallback only
        // over an empty source, malformed present source stops.
        const auto rangeState=[&](Display13DBUF::Range range,
                bool present) -> uint32_t {
            if(!present)return 0;
            return Display13DBUF::valid(range) &&
                !(Display13DBUF::slices(range)&
                    ~Display13DBUF::allowed(c.dbuf,0)) &&
                !Display13DBUF::overlap(range,tracked.cursor) ?
                1 : 2;
        };
        const auto hwRange=Display13DBUF::hardwareRange(c.dbuf,0,
            hwPrimaryRaw);
        const uint32_t pendingState=rangeState(pendingRange,
            pendingRaw!=0);
        const uint32_t trackedState=rangeState(tracked.primary,
            tracked.primary.end!=0 || tracked.primary.start!=0);
        const uint32_t hwState=rangeState(hwRange,
            powered && hwPrimaryRaw!=0);
        source=g16AllocSource(pendingState,trackedState,hwState);
        const Display13DBUF::Range allocationRange=
            source==G16AllocPending ? pendingRange :
            source==G16AllocTracked ? tracked.primary :
            source==G16AllocHardware ? hwRange :
            Display13DBUF::Range {};
        if(source!=G16AllocNone) {
            prereq|=1ULL<<16;
            r[14]|=uint64_t(allocationRange.start&0xFFFF)<<32;
            r[15]=uint64_t(allocationRange.end-
                allocationRange.start)|
                (uint64_t(allocationRange.end&0xFFFF)<<32);
        }
        if(!(prereq&(1ULL<<8))) {reason=G16Hooks;break;}
        if(!(prereq&(1ULL<<9))) {reason=G16Engine;break;}
        if(!(prereq&(1ULL<<10))) {reason=G16DBUF;break;}
        if(!(prereq&(1ULL<<11))) {reason=G16Fault;break;}
        if(!(prereq&(1ULL<<12))) {reason=G16Latency;break;}
        if(!(prereq&(1ULL<<13))) {reason=G16Map;break;}
        if(!(prereq&(1ULL<<14))) {reason=G16Power;break;}
        if(!(prereq&(1ULL<<15))) {reason=G16RGBControl;break;}
        if(!(prereq&(1ULL<<17))) {reason=G16DualWMIdentity;break;}
        if(!(prereq&(1ULL<<16))) {reason=G16Allocation;break;}
        const uint64_t pixelHz=
            uint64_t(dsiProfile.mode.clockKHz)*1000;
        const uint32_t canonicalHtotal=dsiProfile.wmHtotal();
        const uint32_t shadowHtotal=dsiProfile.wmShadowHtotal();
        const auto evaluation=Display13WM::evaluateDual(width,
            height,pixelHz,
            allocationRange.end-allocationRange.start,c.latency,
            ipc,yTiled,canonicalHtotal,shadowHtotal,
            clock.nativeHz(),
            clock.status==Display13Clock::Status::Complete);
        prereq|=1ULL<<19;
        r[16]=pixelHz;
        r[17]=uint64_t(canonicalHtotal)|
            (uint64_t(Display13WM::pipeLineTime(canonicalHtotal,
                pixelHz))<<32);
        r[18]=uint64_t(shadowHtotal)|
            (uint64_t(Display13WM::pipeLineTime(shadowHtotal,
                pixelHz))<<32);
        r[19]=uint64_t(static_cast<uint32_t>(
                evaluation.canonical.status))|
            (uint64_t(static_cast<uint32_t>(
                evaluation.shadow.status))<<32);
        r[20]=uint64_t(evaluation.canonical.allocation)|
            (uint64_t(evaluation.shadow.allocation)<<32);
        r[21]=uint64_t(evaluation.bareFits)|
            (uint64_t(evaluation.canonicalFits)<<1)|
            (uint64_t(evaluation.shadowFits)<<2)|
            (uint64_t(clock.status==
                Display13Clock::Status::Complete)<<3)|
            (uint64_t(evaluation.canonical.status==
                Display13WM::Status::Complete)<<4)|
            (uint64_t(evaluation.shadow.status==
                Display13WM::Status::Complete)<<5)|
            (uint64_t(evaluation.fitsValid)<<6);
        const Display13WM::Plan *plans[2]=
            {&evaluation.canonical,&evaluation.shadow};
        uint64_t enabledMasks=0;
        for(unsigned i=0;i<2;++i) {
            const auto &plan=*plans[i];
            uint32_t maxMinimum=0,enabledMask=0;
            for(unsigned level=0;level<6;++level) {
                if(plan.normal[level].enable)
                    enabledMask|=1U<<level;
                if(plan.normal[level].minimum>maxMinimum)
                    maxMinimum=plan.normal[level].minimum;
            }
            if(plan.transition.enable)enabledMask|=1U<<6;
            if(plan.sagv.enable)enabledMask|=1U<<7;
            if(plan.sagvTransition.enable)enabledMask|=1U<<8;
            if(plan.transition.minimum>maxMinimum)
                maxMinimum=plan.transition.minimum;
            if(plan.sagv.minimum>maxMinimum)
                maxMinimum=plan.sagv.minimum;
            uint64_t *out=&r[34+4*i];
            out[0]=uint64_t(plan.normal[0].encoded())|
                (uint64_t(plan.normal[0].minimum)<<32);
            out[1]=uint64_t(plan.transition.encoded())|
                (uint64_t(plan.transition.minimum)<<32);
            out[2]=uint64_t(plan.sagv.encoded())|
                (uint64_t(plan.sagv.minimum)<<32);
            out[3]=uint64_t(maxMinimum)|
                (uint64_t(uint32_t(int32_t(plan.allocation)-
                    int32_t(maxMinimum)))<<32);
            enabledMasks|=uint64_t(enabledMask)<<(32*i);
        }
        r[42]=enabledMasks;
        // G17 hardware comparison + active-clock gap inventory,
        // from the same identity/lock context. Read-only: the
        // pipe program/latch/watermark fields are recorded as
        // found, never completed here.
        {
            g17Sampled=true;g17Powered=powered;
            const auto variant=display13ClockVariant();
            const uint32_t targetKHz=
                clock.status==Display13Clock::Status::Complete ?
                Display13Clock::nextFrequency(clock.refKHz,
                    clock.cdclkKHz,variant) : 0;
            const uint64_t targetNativeHz=uint64_t(targetKHz)*2000;
            uint32_t targetRatio=0,targetDivider=0,targetControl=0;
            const bool targetValid=targetKHz &&
                Display13Clock::plan(clock.refKHz,targetNativeHz,
                    targetRatio,targetDivider,targetControl,variant);
            const auto canMatch=Display13WM::compareHardwareWM(
                evaluation.canonical,hwWM,
                Display13WM::pipeLineTime(canonicalHtotal,pixelHz));
            const auto shadowMatch=Display13WM::compareHardwareWM(
                evaluation.shadow,hwWM,
                Display13WM::pipeLineTime(shadowHtotal,pixelHz));
            bool targetFits[2]={},targetBare=false;
            if(targetValid) {
                targetBare=pixelHz<=targetNativeHz/2;
                for(unsigned i=0;i<2;++i) {
                    Display13WM::Snapshot s;
                    s.primary=plans[i];s.pipePixelHz=pixelHz;
                    s.pipeLineTime=Display13WM::pipeLineTime(
                        plans[i]->htotal,pixelHz);
                    targetFits[i]=Display13WM::clockFits(s,
                        targetNativeHz);
                }
            }
            const auto &pipe=c.pipe[0];
            const bool programComplete=
                pipe.wmProgram[0].status==
                    Display13WM::Status::Complete;
            const bool latchComplete=
                pipe.wmLatch.status==Display13WM::Status::Complete;
            const bool watermarkCurrent=clock.nativeHz() &&
                pipe.watermarkClockHz==clock.nativeHz();
            const bool liveMatch=
                uint32_t(r17[37])==uint32_t(r17[37]>>32) &&
                uint32_t(r17[37])!=0;
            uint32_t gaps=0;
            if(!programComplete)gaps|=G17GapProgram;
            if(!latchComplete)gaps|=G17GapLatch;
            if(!watermarkCurrent)gaps|=G17GapWatermarkClock;
            if(pipe.wmPending)gaps|=G17GapWMPending;
            if(pipe.wmProgramming || pipe.wmCommitting)
                gaps|=G17GapWMBusy;
            if(c.dbuf.faulted || (c.dbuf.updating&1))
                gaps|=G17GapDBUF;
            if(!liveMatch)gaps|=G17GapLiveSurface;
            if(!targetValid)gaps|=G17GapTargetClock;
            else if(!(targetFits[0] || targetFits[1]))
                gaps|=G17GapTargetFits;
            if(!canMatch.complete && !shadowMatch.complete)
                gaps|=G17GapHardwareMatch;
            // Matched-plan target fits drives the verdict; with
            // no match the verdict stops at HardwareMismatch.
            const bool matchedTargetFits=
                (canMatch.complete && targetFits[0]) ||
                (shadowMatch.complete && targetFits[1]);
            g17VerdictValue=g17Verdict(true,
                canMatch.complete || shadowMatch.complete,
                targetValid,matchedTargetFits,programComplete,
                latchComplete,watermarkCurrent);
            r17[2]=prereq;r17[3]=identity;r17[4]=r[3];r17[5]=r[5];
            r17[6]=r[6];r17[7]=r[7];r17[8]=r[8];r17[9]=pixelHz;
            r17[10]=clock.nativeHz();r17[11]=targetNativeHz;
            r17[12]=uint64_t(clock.cdclkKHz)|
                (uint64_t(targetKHz)<<32);
            r17[13]=uint64_t(clock.refKHz)|
                (uint64_t(clock.ratio&0xFF)<<32)|
                (uint64_t(clock.divider&0xFF)<<40)|
                (uint64_t(targetRatio&0xFF)<<48)|
                (uint64_t(targetDivider&0xFF)<<56);
            r17[14]=uint64_t(evaluation.bareFits)|
                (uint64_t(evaluation.canonicalFits)<<1)|
                (uint64_t(evaluation.shadowFits)<<2)|
                (uint64_t(targetBare)<<3)|
                (uint64_t(targetFits[0])<<4)|
                (uint64_t(targetFits[1])<<5)|
                (uint64_t(evaluation.fitsValid)<<6)|
                (uint64_t(targetValid)<<7);
            r17[15]=r[17];r17[16]=r[18];r17[17]=r[19];
            r17[18]=uint64_t(canMatch.matchMask)|
                (uint64_t(shadowMatch.matchMask)<<32);
            r17[19]=uint64_t(canMatch.mismatchMask)|
                (uint64_t(shadowMatch.mismatchMask)<<32);
            r17[20]=uint64_t(canMatch.firstIndex)|
                (uint64_t(canMatch.firstRegister)<<32);
            r17[21]=uint64_t(canMatch.firstExpected)|
                (uint64_t(canMatch.firstObserved)<<32);
            r17[22]=uint64_t(shadowMatch.firstIndex)|
                (uint64_t(shadowMatch.firstRegister)<<32);
            r17[23]=uint64_t(shadowMatch.firstExpected)|
                (uint64_t(shadowMatch.firstObserved)<<32);
            for(unsigned i=0;i<5;++i) {
                r17[24+i]=uint64_t(hwWM[2*i])|
                    (uint64_t(hwWM[2*i+1])<<32);
                r17[29+i]=uint64_t(hwCursorWM[2*i])|
                    (uint64_t(hwCursorWM[2*i+1])<<32);
                r17[54+i]=uint64_t(Display13WM::expectedHardwareWM(
                        evaluation.canonical,2*i,
                        Display13WM::pipeLineTime(
                            canonicalHtotal,pixelHz)))|
                    (uint64_t(Display13WM::expectedHardwareWM(
                        evaluation.canonical,2*i+1,
                        Display13WM::pipeLineTime(
                            canonicalHtotal,pixelHz)))<<32);
                r17[59+i]=uint64_t(Display13WM::expectedHardwareWM(
                        evaluation.shadow,2*i,
                        Display13WM::pipeLineTime(shadowHtotal,pixelHz)))|
                    (uint64_t(Display13WM::expectedHardwareWM(
                        evaluation.shadow,2*i+1,
                        Display13WM::pipeLineTime(shadowHtotal,pixelHz)))<<32);
            }
            for(unsigned i=0;i<2;++i) {
                const auto &program=pipe.wmProgram[i];
                r17[41+2*i]=uint64_t(static_cast<uint32_t>(
                        program.status))|
                    (uint64_t(program.writes&0xFF)<<8)|
                    (uint64_t(program.readbacks&0xFF)<<16)|
                    (uint64_t(program.lastReg)<<32);
                r17[42+2*i]=uint64_t(program.expected)|
                    (uint64_t(program.observed)<<32);
            }
            r17[45]=uint64_t(static_cast<uint32_t>(
                    pipe.wmLatch.status))|
                (uint64_t(static_cast<uint32_t>(
                    pipe.wmLatch.check))<<32);
            r17[46]=pipe.wmLatch.clockHz;
            r17[47]=pipe.watermarkClockHz;
            r17[48]=uint64_t(pipe.wmPending&0xFF)|
                (uint64_t(pipe.wmProgramming)<<8)|
                (uint64_t(pipe.wmCommitting)<<16)|
                (uint64_t(pipe.destroyingPath)<<24)|
                (uint64_t(pipe.wm0Only[0])<<32)|
                (uint64_t(pipe.wm0Only[1])<<40);
            r17[49]=uint64_t(c.dbuf.updating&0xFF)|
                (uint64_t(c.dbuf.faulted)<<8)|
                (uint64_t(c.dbuf.begun)<<16)|
                (uint64_t(c.dbuf.joined)<<24)|
                (uint64_t(c.dbuf.consumers&0xFFFF)<<32)|
                (uint64_t(c.dbuf.owned&0xFFFF)<<48);
            r17[50]=gaps;r17[51]=faults;r17[52]=r[22];
            r17[53]=uint64_t(allocationRange.start&0xFFFF)|
                (uint64_t(allocationRange.end&0xFFFF)<<32);
        }
        // G19 latch dry run in its own noinline frame.
        {
            g18Sampled=true;g18Powered=powered;
            g18VerdictValue=G18DryRunSampled;
            // Context lives in member storage, not on the
            // capture frame (2048-byte budget).
            auto &x=*reinterpret_cast<G18DryRunContext *>(
                dsiG18Context);
            for(unsigned i=0;i<48;++i)
                if(i!=12 && i!=13)dsiG18Context[i]=0;
            x.fb=fb;x.path=path;
            x.canonicalPlan=&evaluation.canonical;
            x.shadowPlan=&evaluation.shadow;
            x.hwWM=hwWM;x.r17=r17;
            x.prereq=prereq;x.identity=identity;x.faults=faults;
            x.pixelHz=pixelHz;x.clockNativeHz=clock.nativeHz();
            x.r3=r[3];
            x.bindingStatus=static_cast<uint32_t>(binding.status);
            x.bindingPipe=binding.pipe;x.bindingDdi=binding.ddi;
            x.wells=wells;x.width=width;x.height=height;
            x.canonicalHtotal=canonicalHtotal;
            x.shadowHtotal=shadowHtotal;
            x.allocation=allocationRange.end-
                allocationRange.start;
            x.latency=c.latency;
            // firmwareNativeHz/underruns already in member
            // slots 12/13 from the capture prologue.
            x.ipcRaw=ipcRaw;x.controllerIPC=controllerIPC;
            x.latency0=c.latency.us[0];
            x.hwPrimaryRaw=hwPrimaryRaw;
            x.hwCursorRaw=hwCursorRaw;x.hwLinetime=hwLinetime;
            x.g18TimingHt=g18TimingHt;x.g18TimingVt=g18TimingVt;
            x.g18PipeConf=g18PipeConf;
            x.g18FrameBefore=g18FrameBefore;
            x.g18OtherPlaneMask=g18OtherPlaneMask;
            x.g18PoweredMask=g18PoweredMask;
            x.g18DSB[0]=g18DSB[0];x.g18DSB[1]=g18DSB[1];
            x.g18DSB[2]=g18DSB[2];
            x.g18ControllerWm0Only=g18ControllerWm0Only;
            x.primaryRange=tracked.primary;
            x.cursorRange=tracked.cursor;
            x.powered=powered;x.mapValid=mapValid;
            x.yTiled=yTiled;x.ipc=ipc;
            x.fitsValid=evaluation.fitsValid;
            x.canonicalFits=evaluation.canonicalFits;
            x.shadowFits=evaluation.shadowFits;
            dsiGateG18DryRun(&x);
        }
        // Fill ext[26..49] + evidence bit2 regardless of
        // canonical status; first pair still wins.
        dsiGateWMShadow(evaluation.canonical,evaluation.shadow);
        if(evaluation.fitsValid) {
            outcome=G16Evaluated;reason=G16None;
        } else {
            outcome=G16EvaluatedClockUnavailable;
            reason=G16ClockUnavailable;
        }
    } while(false);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    fb->release();
    finish();
}

// G20/stage60 first true write. Runs once, pre-veto, after the
// G16-G19 read-only capture and before the veto poisons state:
// identity writeback rounds against the firmware-programmed WM
// state (enabled WM0/SAGV originals, disabled-level marker,
// restore), each round queueing exactly one surface trigger
// and arming once inside the WriteRegister32 interception
// window. It never crosses Accepted, never raises CDCLK,
// never runs gate3/gate6, fills no program/latch state and
// cannot change the veto: any failed hard condition or round
// stops the sequence (one restore attempt if the marker was
// written) and the veto proceeds exactly as before. Lock
// order mirrors adlnWMEnable: FB mutex -> owner lock for
// snapshot/write, owner released for PrepareTrigger, both
// released for armUpdate.
struct G20Context {
    IOService *fb;
    OSObject *path;
    IORecursiveLock *mutex;
    uint32_t surface {},wm0 {},sagv {};
    uint32_t markerOriginal {},marker {};
    bool markerWritten {},markerVisible {};
    uint32_t roundPassMask {};
    mach_vm_address_t wmWrite32 {},wmPrepareTrigger {},wmArmUpdate {};
    Display13WM::Writeback::Snapshot t0,cur;
};
static_assert(sizeof(G20Context)<=72*sizeof(uint64_t),
    "G20 context exceeds member storage");
static void g20Snapshot(uintptr_t base,
        Display13WM::Writeback::Snapshot &snapshot) {
    using namespace Display13WM::Writeback;
    for(unsigned i=0;i<SnapshotCount;++i)
        snapshot.v[i]=*reinterpret_cast<volatile uint32_t *>(
            base+SnapshotRegisters[i]);
    snapshot.frame=*reinterpret_cast<volatile uint32_t *>(
        base+0x70040);
}
static void g20PackSnapshot(uint64_t *words,
        const Display13WM::Writeback::Snapshot &snapshot) {
    using namespace Display13WM::Writeback;
    for(unsigned i=0;i<SnapshotCount;i+=2)
        words[i/2]=uint64_t(snapshot.v[i]) |
            (uint64_t(i+1<SnapshotCount ? snapshot.v[i+1] : 0)<<32);
}
static uint64_t g20Underruns() {
    if(!display13FBIRQ.lock)return UINT64_MAX;
    const auto saved=IOSimpleLockLockDisableInterrupt(
        display13FBIRQ.lock);
    const uint64_t underruns=display13FBIRQ.state.underruns[0];
    IOSimpleLockUnlockEnableInterrupt(display13FBIRQ.lock,saved);
    return underruns;
}
static uint32_t g20FaultBitmap() {
    auto &c=display13FBPower;
    return uint32_t(c.bridge.state.faulted) |
        (uint32_t(c.clockFaulted)<<1) |
        (uint32_t(c.memoryFaulted)<<2) |
        (uint32_t(c.watermarkFaulted)<<3) |
        (uint32_t(c.dbuf.faulted)<<4);
}
__attribute__((noinline)) static uint32_t g20Round(
        G20Context &x,uint64_t *receipt,unsigned round,
        bool restoreAttempt) {
    using namespace Display13WM::Writeback;
    auto &c=display13FBPower;
    uint64_t *rw=&receipt[XELP::DSI::Gate::G20RoundBase +
        XELP::DSI::Gate::G20RoundWords*round];
    for(unsigned i=0;i<XELP::DSI::Gate::G20RoundWords;++i)rw[i]=0;
    rw[0]=round|(1ULL<<48)|(uint64_t(restoreAttempt)<<56);
    g20Window.allowedSeen=0;g20Window.blocked=0;
    g20Window.recorded=0;g20Window.pcodeBlocked=0;
    g20Window.pcodeStage=0;g20Window.pcodeDataCount=0;
    for(auto &v:g20Window.pcodeData)v=0;
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    g20Window.armPermitIssued=0;g20Window.armPermitConsumed=0;
    g20Window.permitRejectMask=0;g20Window.nativeBypassed=0;
    const uintptr_t base=c.map->getVirtualAddress();
    auto read=[&](uint32_t reg) {
        return *reinterpret_cast<volatile uint32_t *>(base+reg);
    };
    uint32_t fail=0;
    bool queued=false,queueDrained=false,timeout=false;
    bool readbackOk=false,pendingClear=false,faultsClear=false;
    uint32_t queueBefore=UINT32_MAX,queueAfterArm=UINT32_MAX;
    uint32_t frameBefore=0,frameT1=0,frameT2=0,waitUs=0;
    uint32_t readback0=0,readback1=0,iirT1=0;
    uint64_t diffT1=0,diffT2=0,ledgerDelta[2]={0,0};
    const uint64_t markerExempt=round==1 ? (1ULL<<MarkerIndex) : 0;
    // Phase A: recheck hard conditions, write WM, under both
    // locks. A failed recheck writes nothing this round.
    IORecursiveLockLock(x.mutex);
    IOLockLock(c.lock);
    queueBefore=Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    const bool preOk=!queueBefore &&
        !Display13FBMemory::field<uint8_t>(x.fb,0x4A48) &&
        !c.dbuf.updating && !c.dbuf.faulted &&
        !c.dbuf.pipe[0].pendingRaw && !g20FaultBitmap() &&
        !c.pipe[0].wmPending && !c.pipe[0].wmProgramming &&
        !c.pipe[0].wmCommitting && !c.pipe[0].destroyingPath &&
        read(0x7019C)==x.surface;
    if(preOk) {
        auto write=[&](uint32_t reg,uint32_t value) {
            reinterpret_cast<void (*)(void *,uint64_t,uint32_t)>(
                x.wmWrite32)(c.access,reg,value);
        };
        if(round==0) {
            write(0x70240,x.wm0);write(0x70258,x.sagv);
            readback0=read(0x70240);readback1=read(0x70258);
            readbackOk=readback0==x.wm0 && readback1==x.sagv;
        } else {
            const uint32_t value=round==1 ? x.marker :
                x.markerOriginal;
            write(0x70254,value);
            if(round==1)x.markerWritten=true;
            readback0=read(0x70254);
            // Pre-arm readback may return either copy; the T2
            // value after the frame advance is the judge. Only
            // a foreign value fails here.
            readbackOk=readback0==x.marker ||
                readback0==x.markerOriginal;
        }
        frameBefore=read(0x70040);
    } else {
        if(queueBefore ||
           Display13FBMemory::field<uint8_t>(x.fb,0x4A48) ||
           read(0x7019C)!=x.surface)fail|=RoundQueue;
        if(c.dbuf.updating || c.dbuf.faulted ||
           c.dbuf.pipe[0].pendingRaw || c.pipe[0].wmPending ||
           c.pipe[0].wmProgramming || c.pipe[0].wmCommitting ||
           c.pipe[0].destroyingPath)fail|=RoundPending;
        if(g20FaultBitmap())fail|=RoundFault;
        if(!fail)fail=RoundQueue;
    }
    IOLockUnlock(c.lock);
    if(!preOk) {
        IORecursiveLockUnlock(x.mutex);
        rw[0]|=uint64_t(fail)<<16;
        rw[1]=queueBefore;
        return fail;
    }
    // Queue the single surface trigger under the FB mutex
    // (owner released), exactly as adlnWMEnable does, and
    // verify the appended packet before arming.
    reinterpret_cast<void (*)(void *,uint32_t,uint32_t,uint32_t)>(
        x.wmPrepareTrigger)(
            x.path,0x7019C,x.surface,0x13);
    queued=Display13FBMemory::field<uint32_t>(x.path,0x35F0)==1 &&
        Display13FBMemory::field<uint32_t>(x.path,0x32F0)==0x7019C &&
        Display13FBMemory::field<uint32_t>(x.path,0x32F4)==x.surface &&
        Display13FBMemory::field<uint32_t>(x.path,0x32F8)==0x13;
    queueAfterArm=Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    IORecursiveLockUnlock(x.mutex);
    if(queued) {
        // Arm inside the interception window with the
        // single-use permit: only the queued {0x7019C,surface}
        // write may reach hardware from any thread; anything
        // else is dropped and recorded.
        const uint64_t ledgerBefore[2]={
            __atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED),
            __atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED)};
        g20Window.allowedReg=0x7019C;
        g20Window.allowedValue=x.surface;
        g20Window.allowedCount=1;
        g20Window.allowed[0].reg=0x7019C;
        g20Window.allowed[0].value=x.surface;
        g20Window.allowed[0].claimed=0;
        g20Window.tolerateWatermarkFault=0;
        g20Window.allowedSeen=0;g20Window.blocked=0;
        g20Window.recorded=0;g20Window.pcodeBlocked=0;
        g20Window.pcodeStage=0;g20Window.pcodeDataCount=0;
        for(auto &v:g20Window.pcodeData)v=0;
        __atomic_store_n(&g20Window.thread,
            reinterpret_cast<uintptr_t>(current_thread()),
            __ATOMIC_RELAXED);
        // Stage60c: issue the single-use arm permit (global
        // cap 3, one per round) with the window; cleared
        // after the arm call whatever happened.
        if(g20Window.armPermitIssuedTotal<3) {
            ++g20Window.armPermitIssuedTotal;
            g20Window.armPermitIssued=1;
            __atomic_store_n(&g20Window.armPermit,1U,
                __ATOMIC_RELAXED);
        }
        __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
        reinterpret_cast<void (*)(void *)>(
            x.wmArmUpdate)(x.fb);
        __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
        __atomic_store_n(&g20Window.armPermit,0U,
            __ATOMIC_RELAXED);
        for(unsigned s=0;s<2;++s)
            ledgerDelta[s]=__atomic_load_n(&g20Ledger.count[s],
                __ATOMIC_RELAXED)-ledgerBefore[s];
        queueAfterArm=
            Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    }
    // Wait for the queue to drain, then for the frame counter
    // to advance at least 2 past the drain point; one bounded
    // budget covers both phases. No locks held: MMIO and the
    // queue count only.
    {
        uint64_t startTicks=0,startNs=0;
        clock_get_uptime(&startTicks);
        absolutetime_to_nanoseconds(startTicks,&startNs);
        for(;;) {
            const uint32_t queue=
                Display13FBMemory::field<uint32_t>(x.path,0x35F0);
            const uint32_t frame=read(0x70040);
            if(!queue && !queueDrained) {
                queueDrained=true;frameT1=frame;
                g20Snapshot(base,x.cur);
                iirT1=x.cur.v[IIRIndex];
                diffT1=diffMask(x.t0,x.cur,
                    diffExemptMask()|markerExempt);
            }
            if(queueDrained &&
               frameAdvance(frameT1,frame)>=2) {
                frameT2=frame;break;
            }
            uint64_t nowTicks=0,nowNs=0;
            clock_get_uptime(&nowTicks);
            absolutetime_to_nanoseconds(nowTicks,&nowNs);
            waitUs=static_cast<uint32_t>((nowNs-startNs)/1000);
            if(waitUs>=WaitBudgetUs) {
                timeout=true;frameT2=frame;break;
            }
            IOSleep(1);
        }
        uint64_t endTicks=0,endNs=0;
        clock_get_uptime(&endTicks);
        absolutetime_to_nanoseconds(endTicks,&endNs);
        waitUs=static_cast<uint32_t>((endNs-startNs)/1000);
        if(!queueDrained) {
            g20Snapshot(base,x.cur);
            iirT1=x.cur.v[IIRIndex];
            diffT1=diffMask(x.t0,x.cur,
                diffExemptMask()|markerExempt);
            frameT1=frameT2;
        }
    }
    // Phase B: T2 snapshot and state verdicts under both locks.
    uint32_t queueFinal=UINT32_MAX;
    IORecursiveLockLock(x.mutex);
    IOLockLock(c.lock);
    g20Snapshot(base,x.cur);
    queueFinal=Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    pendingClear=!c.pipe[0].wmPending &&
        !c.pipe[0].wmProgramming && !c.pipe[0].wmCommitting &&
        !c.dbuf.updating && !c.dbuf.faulted &&
        !c.dbuf.pipe[0].pendingRaw;
    faultsClear=!g20FaultBitmap();
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(x.mutex);
    diffT2=diffMask(x.t0,x.cur,diffExemptMask()|markerExempt);
    if(round==1) {
        x.markerVisible=x.cur.v[MarkerIndex]==x.marker;
        readbackOk=readbackOk &&
            (x.markerVisible ||
             x.cur.v[MarkerIndex]==x.markerOriginal);
    }
    RoundInputs in;
    in.queued=queued;
    in.queueDrained=queueDrained && !queueFinal;
    in.timeout=timeout;
    in.frameAdvance=frameAdvance(frameT1,frameT2);
    in.windowAllowed=g20Window.allowedSeen;
    in.windowBlocked=g20Window.blocked;
    in.windowPcodeBlocked=g20Window.pcodeBlocked;
    in.windowPcodeTruncated=g20Window.pcodeStage!=0;
    in.ledgerDelta=ledgerDelta[0]+ledgerDelta[1];
    in.diff=diffT1|diffT2;
    in.pendingClear=pendingClear;
    in.faultsClear=faultsClear;
    in.underrunClear=!(underrunBits(x.cur)&~underrunBits(x.t0));
    in.dsbIdle=dsbIdle(x.cur);
    in.readbackOk=readbackOk;
    in.permitConsumed=g20Window.armPermitConsumed;
    fail=roundFailMask(in);
    if(!fail)x.roundPassMask|=1U<<round;
    rw[0]|=(uint64_t(!fail)<<8)|(uint64_t(fail)<<16);
    rw[1]=uint64_t(queueBefore)|(uint64_t(queueAfterArm)<<32);
    rw[2]=uint64_t(frameBefore)|(uint64_t(frameT1)<<32);
    rw[3]=uint64_t(frameT2)|(uint64_t(in.frameAdvance)<<32);
    rw[4]=uint64_t(waitUs)|(uint64_t(timeout)<<32);
    rw[5]=uint64_t(ledgerDelta[0])|(ledgerDelta[1]<<32);
    rw[6]=uint64_t(g20Window.allowedSeen) |
        (uint64_t(g20Window.blocked)<<32);
    rw[7]=diffT1;rw[8]=diffT2;
    rw[9]=uint64_t(readback0)|(uint64_t(readback1)<<32);
    rw[10]=uint64_t(x.cur.v[MarkerIndex]) |
        (uint64_t(x.cur.v[SurfaceIndex])<<32);
    rw[11]=uint64_t(iirT1)|(uint64_t(x.cur.v[IIRIndex])<<32);
    for(unsigned i=0;i<g20Window.recorded && i<16;++i) {
        const auto &record=g20Window.records[i];
        rw[12+2*i]=uint64_t(record.reg)|(uint64_t(record.value)<<32);
        rw[13+2*i]=uint64_t(record.caller) |
            (uint64_t(record.blocked)<<32);
    }
    g20PackSnapshot(&rw[28],x.cur);
    rw[55]=uint64_t(x.cur.frame)|(uint64_t(queueFinal)<<32);
    receipt[311+round]=uint64_t(g20Window.armPermitIssued) |
        (uint64_t(g20Window.armPermitConsumed)<<8) |
        (uint64_t(g20Window.nativeBypassed)<<16) |
        (uint64_t(g20Window.permitRejectMask)<<32);
    receipt[314]=g20Window.armPermitIssuedTotal;
    // Stage60d PCODE accounting (dropped writes, data inputs
    // for cross-round comparison); layout in kern_dsi_gate.hpp.
    uint64_t *pw=&receipt[320+8*round];
    pw[0]=uint64_t(g20Window.pcodeBlocked) |
        (uint64_t(g20Window.pcodeDataCount)<<32);
    for(unsigned i=0;i<8;i+=2)
        pw[1+i/2]=uint64_t(g20Window.pcodeData[i]) |
            (uint64_t(g20Window.pcodeData[i+1])<<32);
    return fail;
}
__attribute__((noinline)) void XE::dsiGateG20Writeback(
        IOService *that) {
    using namespace XELP::DSI::Gate;
    using namespace Display13WM::Writeback;
    if(!dsiGateDual() || dsiGateEffectiveLevel()!=2)return;
    if(__atomic_exchange_n(&dsiG20Done,1U,__ATOMIC_ACQ_REL))return;
    auto &c=display13FBPower;
    uint64_t *r=dsiG20Receipt;
    for(unsigned i=0;i<G20Words;++i)r[i]=0;
    r[0]=1;r[3]=UINT32_MAX;
    g20Window.armPermitIssuedTotal=0;
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    uint32_t verdict=G20NotRun,reason=G20None;
    uint32_t identity=0,roundsAttempted=0;
    auto &x=*reinterpret_cast<G20Context *>(dsiG20Context);
    for(unsigned i=0;i<72;++i)dsiG20Context[i]=0;
    const uint64_t underrunsBefore=g20Underruns();
    r[12]=underrunsBefore;
    r[4]=__atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED);
    r[5]=__atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED);
    auto finish=[&]() {
        r[1]=uint64_t(verdict)|(uint64_t(reason)<<8) |
            (uint64_t(dsiGateEffectiveLevel())<<16) |
            (uint64_t(dsiGateLevel)<<24) |
            (uint64_t(roundsAttempted)<<32) |
            (uint64_t(__builtin_popcount(x.roundPassMask))<<40) |
            (uint64_t(x.markerWritten)<<48) |
            (uint64_t(x.markerVisible)<<56);
        r[3]|=uint64_t(identity)<<32;
        r[6]=__atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED);
        r[7]=__atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED);
        r[13]=g20Underruns();
        if(c.lock) {
            IOLockLock(c.lock);
            r[14]|=uint64_t(g20FaultBitmap())<<32;
            IOLockUnlock(c.lock);
        }
        __atomic_store_n(&dsiG20Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    };
    if(!that || that!=c.controller ||
       that->getMetaClass()->getClassSize()<0x1C20) {
        verdict=G20IdentityFailed;reason=G20Controller;
        finish();return;
    }
    identity|=1U<<0;
    auto fb=__atomic_load_n(&c.pipe[0].memoryFramebuffer,
        __ATOMIC_ACQUIRE);
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90) {
        verdict=G20IdentityFailed;reason=G20Framebuffer;
        finish();return;
    }
    identity|=1U<<1;
    fb->retain();
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);
    if(!mutex || !c.lock) {
        verdict=G20IdentityFailed;reason=G20LockObject;
        fb->release();finish();return;
    }
    x.fb=fb;x.mutex=mutex;
    x.wmWrite32=adlnWMWrite32;
    x.wmPrepareTrigger=adlnWMPrepareTrigger;
    x.wmArmUpdate=adlnWMArmUpdate;
    bool t0Ok=false;
    uint32_t t0MaskSeen=0;
    unsigned t0Attempts=0;
    // Bounded same-boot retry only when every missing T0 bit
    // is transient (queue/DBUF/DSB/WM-busy); structural
    // failures stop at once. Each attempt mask is recorded.
    for(unsigned attempt=0;attempt<5;++attempt) {
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    do {
        if(Display13FBMemory::boundPipe(c.pipe,fb)!=0) {
            verdict=G20IdentityFailed;reason=G20BoundPipe;break;
        }
        identity|=1U<<2;
        auto path=Display13FBMemory::singlePath<OSObject *>(fb);
        if(!path || path->getMetaClass()->getClassSize()<0x3730) {
            verdict=G20IdentityFailed;reason=G20SinglePath;break;
        }
        identity|=1U<<3;x.path=path;
        const auto binding=adlnInspectPathBinding(fb,path,
            adlnPlatform,adlnOutputWiring,true);
        r[15]=uint64_t(static_cast<uint32_t>(binding.status)) |
            (uint64_t(binding.pipe&0xFF)<<16) |
            (uint64_t(binding.ddi&0xFF)<<24) |
            (uint64_t(binding.plane&0xFFFF)<<32) |
            (uint64_t(binding.framebuffer&0xFFFF)<<48);
        if(binding.status!=TGLFBBinding::Status::Complete ||
           binding.pipe!=0 || binding.ddi!=0) {
            verdict=G20IdentityFailed;reason=G20Binding;break;
        }
        identity|=1U<<4;
        if(!dsiGateStrictTarget(fb,path)) {
            verdict=G20IdentityFailed;reason=G20StrictTarget;break;
        }
        identity|=1U<<5;
        const bool mapValid=c.map &&
            c.map->getLength()==0x1000000 &&
            c.map->getVirtualAddress();
        const uint32_t queueCount=
            Display13FBMemory::field<uint32_t>(path,0x35F0);
        // Full 64-slot queue snapshot into the receipt, taken
        // before any append of ours.
        {
            const uint32_t *slots=reinterpret_cast<const uint32_t *>(
                reinterpret_cast<uint8_t *>(path)+0x32F0);
            for(unsigned i=0;i<192;i+=2)
                r[16+i/2]=uint64_t(slots[i]) |
                    (uint64_t(slots[i+1])<<32);
        }
        uint32_t wells=0;
        bool powered=false;
        if(mapValid) {
            const uintptr_t base=c.map->getVirtualAddress();
            wells=*reinterpret_cast<volatile uint32_t *>(
                base+0x45404);
            powered=Display13FBIRQ::powered(wells,0);
            if(powered)g20Snapshot(base,x.t0);
        }
        x.surface=x.t0.v[SurfaceIndex];
        x.wm0=x.t0.v[WM0Index];
        x.sagv=x.t0.v[SAGVIndex];
        x.markerOriginal=x.t0.v[MarkerIndex];
        x.marker=markerValue(x.markerOriginal);
        // Stage60b: every T0 sub-condition is evaluated and
        // recorded (receipt[308]); no early return hides the
        // later checks. Writer binding is the physical BAR
        // relation adlnWriterMappingBound proves; donor and
        // fork use independent maps, so their virtual
        // addresses legitimately differ (stage60 required VA
        // equality and could never pass).
        const bool wAccess=c.access!=nullptr;
        const bool wSize=wAccess &&
            static_cast<OSObject *>(c.access)->
                getMetaClass()->getClassSize()>=0x68;
        const bool wLen=wSize &&
            Display13FBMemory::field<uint32_t>(c.access,0x60)==
                0x1000000;
        const bool wSlot=wSize &&
            Display13FBMemory::field<void *>(c.access,0) &&
            Display13FBMemory::field<uintptr_t>(
                Display13FBMemory::field<void *>(c.access,0),0x130)==
                adlnWMWrite32;
        const bool wBound=adlnWriterMappingBound();
        const bool writerBound=mapValid && wAccess && wSize &&
            wLen && wSlot && wBound;
        T0Inputs in;
        in.identity=true;
        in.powered=powered;
        in.engine=c.engineEnabled;
        in.hooks=display13FBWatermarkHooksReady;
        in.mapValid=mapValid;
        in.writerBound=writerBound;
        in.armFunctions=adlnWMArmUpdate && adlnWMPrepareTrigger &&
            adlnWMWrite32 && orgDisplay13GMBusWrite;
        in.queueCount=queueCount;
        in.fbByte=Display13FBMemory::field<uint8_t>(fb,0x4A48);
        in.dbufUpdating=c.dbuf.updating!=0;
        in.dbufFaulted=c.dbuf.faulted;
        in.dbufPendingRaw=c.dbuf.pipe[0].pendingRaw;
        in.dsbIdle=powered && dsbIdle(x.t0);
        in.faults=g20FaultBitmap()!=0;
        in.wmPending=c.pipe[0].wmPending!=0;
        in.wmBusy=c.pipe[0].wmProgramming ||
            c.pipe[0].wmCommitting || c.pipe[0].destroyingPath;
        // Surface 0 is the firmware GOP base (GGTT offset 0,
        // seen since G17); programmed==live is the safety
        // substance (no pending flip), not non-zero.
        const bool sNotMax=x.surface!=UINT32_MAX;
        const bool sAligned=!(x.surface&4095);
        const bool sLiveEq=
            x.t0.v[snapshotIndex(0x701AC)]==x.surface;
        in.surfaceValid=powered && sNotMax && sAligned && sLiveEq;
        in.planeEnabled=powered &&
            (x.t0.v[snapshotIndex(0x70180)]&0x80000000)!=0;
        r[308]=uint64_t(mapValid)|(uint64_t(wAccess)<<1) |
            (uint64_t(wSize)<<2)|(uint64_t(wLen)<<3) |
            (uint64_t(wSlot)<<4)|(uint64_t(wBound)<<5) |
            (uint64_t(powered)<<8)|(uint64_t(sNotMax)<<9) |
            (uint64_t(sAligned)<<10)|(uint64_t(sLiveEq)<<11) |
            (uint64_t(in.planeEnabled)<<12);
        in.wm0Enabled=(x.wm0&Display13WM::Enabled)!=0;
        in.sagvEnabled=(x.sagv&Display13WM::Enabled)!=0;
        in.markerDisabled=!(x.markerOriginal&
            Display13WM::Enabled);
        const uint32_t mask=t0Mask(in);t0MaskSeen=mask;
        r[2]=mask;
        uint32_t firstMissing=UINT32_MAX;
        for(unsigned i=0;i<16;++i)
            if(!(mask&(1U<<i))) {firstMissing=i;break;}
        r[3]=firstMissing;
        r[8]=uint64_t(queueCount) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                fb,0x4A48))<<32) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                that,0x1B4C))<<40) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                that,0x1B0B))<<48);
            // fastPathCovered<<56 stays 0: FastWriteRegister32
            // is not intercepted (see ledger comment).
        r[9]=uint64_t(x.surface)|(uint64_t(x.wm0)<<32);
        r[10]=uint64_t(x.sagv)|(uint64_t(x.markerOriginal)<<32);
        r[11]=uint64_t(x.marker)|(uint64_t(wells)<<32);
        r[14]=g20FaultBitmap();
        g20PackSnapshot(&r[112],x.t0);
        r[139]=uint64_t(x.t0.frame)|(uint64_t(queueCount)<<32);
        t0Ok=mask==T0RequiredMask;
        if(!t0Ok) {verdict=G20T0Failed;reason=G20T0;}
    } while(false);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    ++t0Attempts;
    r[309]|=uint64_t(t0MaskSeen)<<(16*attempt);
    if(t0Ok || verdict==G20IdentityFailed ||
       !t0OnlyTransientMissing(t0MaskSeen))break;
    IOSleep(20);
    }
    r[310]=t0Attempts;
    if(t0Ok) {
        unsigned round=0;
        bool restoreAttempt=false;
        for(;;) {
            const uint32_t fail=g20Round(x,r,round,restoreAttempt);
            ++roundsAttempted;
            const Next next=nextAfter(round,!fail,
                x.markerWritten);
            if(next==Next::Continue) {++round;continue;}
            if(next==Next::Restore) {
                round=2;restoreAttempt=true;continue;
            }
            break;
        }
        const bool pass0=x.roundPassMask&1U;
        const bool pass1=x.roundPassMask&2U;
        const bool pass2=x.roundPassMask&4U;
        if(pass0 && pass1 && pass2)verdict=G20Complete;
        else if(!pass0)verdict=G20Round1Failed;
        else if(!pass1)
            verdict=!x.markerWritten ? G20Round2FailedNoMarker :
                pass2 ? G20Round2FailedRestored :
                G20Round2FailedRestoreFailed;
        else verdict=G20Round3Failed;
        if(verdict!=G20Complete)reason=G20Round;
    }
    fb->release();
    finish();
}

// G21/stage61b WM program + donor latch + restore. Runs once,
// pre-veto, after the G16-G19 capture, replacing the G20
// rounds (marker chain already proven). The canonical plan is
// programmed as a full 9-register set through adlnWMEnable
// inside one interception window whose allowed list is exactly
// {IPC enable if needed, WM 9, surface trigger}; PCODE
// command-8 groups stay intercepted/classified (60d). The arm
// permit lets the donor latch verify for real (61a inherited
// ClockFits); a ~1.1s observation window checks underrun/frame
// deltas; then the inherited 9 values + IPC are written back
// and armed under a second permit (tolerating this
// experiment's own watermarkFaulted) and the full primary +
// secondary snapshot diff must be identical to T0. CPU state
// the owner path touches (plane pending DDB/WM fields, stored
// plan/program/latch, watermarkClockHz, wmPending, DBUF state)
// is saved before and restored after: pre-veto, write what
// you restore. LevelCap, veto, Accepted and CDCLK untouched;
// any failure stops, restore runs at most once, and the veto
// proceeds exactly as before.
struct G21Context {
    IOService *fb;
    OSObject *path;
    OSObject *plane;
    IORecursiveLock *mutex;
    uint32_t surface {},ipcOriginal {},wantedIPC {};
    uint32_t inherited[9] {},expected[9] {};
    uint32_t planePendingOriginal {},trackedRaw {};
    uint32_t planeWMFields[18] {};
    Display13WM::Plan plan,savedPlan;
    Display13WM::Program savedProgram;
    Display13WM::Latch savedLatch;
    Display13DBUF::State savedDbuf;
    uint64_t savedWatermarkClockHz {};
    uint32_t savedWmPending {},savedWmSurface {};
    bool savedWm0Only {};
    uint32_t wells {},poweredMask {};
    Display13WM::Writeback::Snapshot t0,prog,rest;
    Display13WM::Writeback::SecondarySnapshot secT0,secProg,
        secRest;
    // Phase scratch in member storage, not on the boot stack
    // (CI boot_stack_limits: frame budget 2048 bytes).
    Display13WM::Writeback::AllowedWrite list[
        Display13WM::Writeback::WindowListMax] {};
    Display13WM::Program program;
    Display13WM::Latch latch;
    uint64_t ledgerBefore[2] {},ledgerDelta[2] {};
    uint64_t secDiff[2] {};
    Display13WM::Writeback::T0Inputs t0in;
};
static_assert(sizeof(G21Context)<=640*sizeof(uint64_t),
    "G21 context exceeds member storage");
static const uint32_t g21WMRegisters[9]={
    0x70240,0x70244,0x70248,0x7024C,0x70250,0x70254,
    0x70268,0x70258,0x7025C};
static void g21Secondary(uintptr_t base,uint32_t poweredMask,
        Display13WM::Writeback::SecondarySnapshot &snapshot) {
    using namespace Display13WM::Writeback;
    for(unsigned i=0;i<SecondaryCount;++i) {
        const unsigned pipe=i<44 ? 0 : 1+(i-44)/20;
        snapshot.v[i]=(poweredMask&(1U<<pipe)) ?
            *reinterpret_cast<volatile uint32_t *>(
                base+secondaryRegister(i)) : 0;
    }
}
static void g21PackSecondary(uint64_t *words,
        const Display13WM::Writeback::SecondarySnapshot &s) {
    using namespace Display13WM::Writeback;
    for(unsigned i=0;i<SecondaryCount;i+=2)
        words[i/2]=uint64_t(s.v[i]) |
            (uint64_t(i+1<SecondaryCount ? s.v[i+1] : 0)<<32);
}
static void g21Pack9(uint64_t *words,const uint32_t values[9]) {
    for(unsigned i=0;i<9;i+=2)
        words[i/2]=uint64_t(values[i]) |
            (uint64_t(i+1<9 ? values[i+1] : 0)<<32);
}
// Reset the shared interception window for one G21 phase.
static void g21WindowReset(
        const Display13WM::Writeback::AllowedWrite *list,
        unsigned count,uint32_t triggerValue,bool tolerate) {
    g20Window.allowedReg=0x7019C;
    g20Window.allowedValue=triggerValue;
    g20Window.allowedCount=count;
    for(unsigned i=0;i<count;++i) {
        g20Window.allowed[i].reg=list[i].reg;
        g20Window.allowed[i].value=list[i].value;
        g20Window.allowed[i].claimed=0;
    }
    g20Window.allowedSeen=0;g20Window.blocked=0;
    g20Window.recorded=0;g20Window.pcodeBlocked=0;
    g20Window.pcodeStage=0;g20Window.pcodeDataCount=0;
    for(auto &v:g20Window.pcodeData)v=0;
    __atomic_store_n(&g20Window.thread,
        reinterpret_cast<uintptr_t>(current_thread()),
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.programPermit,0U,
        __ATOMIC_RELAXED);
    g20Window.armPermitIssued=0;g20Window.armPermitConsumed=0;
    g20Window.programPermitIssued=0;
    g20Window.programPermitConsumed=0;
    g20Window.permitRejectMask=0;g20Window.nativeBypassed=0;
    g20Window.tolerateWatermarkFault=tolerate ? 1 : 0;
    __atomic_store_n(&g20Window.dbufPermitPrimary,0U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitCursor,0U,
        __ATOMIC_RELAXED);
    g20Window.dbufPermitIssued=0;g20Window.dbufPermitConsumed=0;
    g20Window.dbufPrimaryConsumed=0;
    g20Window.dbufCursorConsumed=0;
    g20Window.dbufPlane=0;
    __atomic_store_n(&g20Window.backingPermit,0U,
        __ATOMIC_RELAXED);
    g20Window.backingPermitIssued=0;
    g20Window.backingPermitConsumed=0;
    g20Window.backingFb=0;
}
static void g21WindowReceipt(uint64_t *r,unsigned base,
        unsigned recordBase,unsigned maxRecords=16) {
    r[base]=uint64_t(g20Window.allowedSeen) |
        (uint64_t(g20Window.blocked)<<32);
    r[base+1]=uint64_t(g20Window.pcodeBlocked) |
        (uint64_t(g20Window.pcodeDataCount)<<32);
    for(unsigned i=0;i<8;i+=2)
        r[base+2+i/2]=uint64_t(g20Window.pcodeData[i]) |
            (uint64_t(g20Window.pcodeData[i+1])<<32);
    for(unsigned i=0;i<g20Window.recorded &&
            i<maxRecords &&
            i<arrsize(g20Window.records);++i) {
        const auto &record=g20Window.records[i];
        r[recordBase+2*i]=uint64_t(record.reg) |
            (uint64_t(record.value)<<32);
        r[recordBase+2*i+1]=uint64_t(record.caller) |
            (uint64_t(record.blocked)<<32);
    }
}
__attribute__((noinline)) void XE::dsiGateG21WMProgram(
        IOService *that) {
    using namespace XELP::DSI::Gate;
    using namespace Display13WM::Writeback;
    if(!dsiGateDual() || dsiGateEffectiveLevel()!=2)return;
    if(__atomic_exchange_n(&dsiG21Done,1U,__ATOMIC_ACQ_REL))return;
    auto &c=display13FBPower;
    uint64_t *r=dsiG21Receipt;
    for(unsigned i=0;i<G21Words;++i)r[i]=0;
    r[0]=1;r[3]=UINT32_MAX;
    g20Window.armPermitIssuedTotal=0;
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.programPermit,0U,
        __ATOMIC_RELAXED);
    uint32_t verdict=G21NotRun,reason=G21None;
    uint32_t identity=0;
    bool programAttempted=false,restoreAttempted=false;
    auto &x=*reinterpret_cast<G21Context *>(dsiG21Context);
    for(unsigned i=0;i<640;++i)dsiG21Context[i]=0;
    const uint64_t underrunsBefore=g20Underruns();
    r[11]=underrunsBefore;
    r[4]=__atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED);
    r[5]=__atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED);
    auto finish=[&]() {
        r[1]=uint64_t(verdict)|(uint64_t(reason)<<8) |
            (uint64_t(dsiGateEffectiveLevel())<<16) |
            (uint64_t(dsiGateLevel)<<24) |
            (uint64_t(programAttempted)<<32) |
            (uint64_t(restoreAttempted)<<40);
        r[3]|=uint64_t(identity)<<32;
        r[6]=__atomic_load_n(&g20Ledger.count[0],
            __ATOMIC_RELAXED);
        r[7]=__atomic_load_n(&g20Ledger.count[1],
            __ATOMIC_RELAXED);
        r[12]=g20Underruns();
        if(c.lock) {
            IOLockLock(c.lock);
            r[14]=g20FaultBitmap();
            IOLockUnlock(c.lock);
        }
        __atomic_store_n(&dsiG21Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    };
    if(!that || that!=c.controller ||
       that->getMetaClass()->getClassSize()<0x1C20) {
        verdict=G21IdentityFailed;reason=G21Controller;
        finish();return;
    }
    identity|=1U<<0;
    auto fb=__atomic_load_n(&c.pipe[0].memoryFramebuffer,
        __ATOMIC_ACQUIRE);
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90) {
        verdict=G21IdentityFailed;reason=G21Framebuffer;
        finish();return;
    }
    identity|=1U<<1;
    fb->retain();
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);
    if(!mutex || !c.lock) {
        verdict=G21IdentityFailed;reason=G21LockObject;
        fb->release();finish();return;
    }
    x.fb=fb;x.mutex=mutex;
    const uint32_t controllerIPC=
        Display13FBMemory::field<uint8_t>(that,0x1B4C);
    const uint32_t wm0OnlyByte=
        Display13FBMemory::field<uint8_t>(that,0x1B0B);
    bool t0Ok=false;
    uint32_t t0MaskSeen=0;
    unsigned t0Attempts=0;
    for(unsigned attempt=0;attempt<5;++attempt) {
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    do {
        if(Display13FBMemory::boundPipe(c.pipe,fb)!=0) {
            verdict=G21IdentityFailed;reason=G21BoundPipe;break;
        }
        identity|=1U<<2;
        auto path=Display13FBMemory::singlePath<OSObject *>(fb);
        if(!path || path->getMetaClass()->getClassSize()<0x3730) {
            verdict=G21IdentityFailed;reason=G21SinglePath;break;
        }
        identity|=1U<<3;x.path=path;
        const auto binding=adlnInspectPathBinding(fb,path,
            adlnPlatform,adlnOutputWiring,true);
        r[15]=uint64_t(static_cast<uint32_t>(binding.status)) |
            (uint64_t(binding.pipe&0xFF)<<16) |
            (uint64_t(binding.ddi&0xFF)<<24) |
            (uint64_t(binding.plane&0xFFFF)<<32) |
            (uint64_t(binding.framebuffer&0xFFFF)<<48);
        if(binding.status!=TGLFBBinding::Status::Complete ||
           binding.pipe!=0 || binding.ddi!=0) {
            verdict=G21IdentityFailed;reason=G21Binding;break;
        }
        identity|=1U<<4;
        if(!dsiGateStrictTarget(fb,path)) {
            verdict=G21IdentityFailed;reason=G21StrictTarget;break;
        }
        identity|=1U<<5;
        const bool mapValid=c.map &&
            c.map->getLength()==0x1000000 &&
            c.map->getVirtualAddress();
        const uintptr_t base=mapValid ?
            c.map->getVirtualAddress() : 0;
        auto read=[&](uint32_t reg) {
            return base ? *reinterpret_cast<volatile uint32_t *>(
                base+reg) : UINT32_MAX;
        };
        const uint32_t queueCount=
            Display13FBMemory::field<uint32_t>(path,0x35F0);
        uint32_t wells=0;
        bool powered=false;
        if(mapValid) {
            wells=read(0x45404);
            powered=Display13FBIRQ::powered(wells,0);
            x.poweredMask=0;
            for(unsigned p=0;p<3;++p)
                if(Display13FBIRQ::powered(wells,p))
                    x.poweredMask|=1U<<p;
            if(powered) {
                g20Snapshot(base,x.t0);
                g21Secondary(base,x.poweredMask,x.secT0);
            }
        }
        x.wells=wells;
        x.surface=x.t0.v[SurfaceIndex];
        x.ipcOriginal=x.t0.v[IPCIndex];
        x.wantedIPC=x.ipcOriginal|(controllerIPC ? 8U : 0U);
        for(unsigned i=0;i<9;++i)
            x.inherited[i]=x.t0.v[snapshotIndex(
                g21WMRegisters[i])];
        // Plane object and setup inputs (adlnWMSetup reads
        // plane+0x100 ctl, +0x10C pending DDB, +0x11C size).
        auto plane=Display13FBMemory::field<OSObject *>(
            path,0x32C8);
        const bool planeObject=plane &&
            plane->getMetaClass()->getClassSize()>=0x1C8 &&
            Display13FBMemory::field<IOService *>(plane,0x68)==fb &&
            Display13FBMemory::field<OSObject *>(plane,0x70)==path;
        if(planeObject)x.plane=plane;
        const uint32_t planeSize=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x11C) : 0;
        const uint32_t width=(planeSize&0x1FFF)+1;
        const uint32_t height=((planeSize>>16)&0x1FFF)+1;
        const uint32_t ctl=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x100) : 0;
        x.planePendingOriginal=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x10C) : 0;
        const auto &alloc=c.dbuf.pipe[0];
        x.trackedRaw=Display13DBUF::hardwareRaw(c.dbuf,0,
            alloc.primary);
        const uint32_t cursorRaw=Display13DBUF::hardwareRaw(
            c.dbuf,0,alloc.cursor);
        const auto range=Display13DBUF::hardwareRange(c.dbuf,0,
            x.trackedRaw);
        const uint32_t allocation=
            Display13DBUF::valid(range) ?
            range.end-range.start : 0;
        const bool allocationOk=powered &&
            x.trackedRaw!=UINT32_MAX &&
            x.trackedRaw==x.t0.v[snapshotIndex(0x7027C)] &&
            cursorRaw!=UINT32_MAX &&
            cursorRaw==x.t0.v[snapshotIndex(0x7017C)] &&
            allocation &&
            !(Display13DBUF::slices(range) &
              ~Display13DBUF::allowed(c.dbuf,0)) &&
            !Display13DBUF::overlap(range,alloc.cursor);
        const bool latencyOk=
            c.latency.status==Display13WM::Status::Complete;
        const uint64_t pixelHz=
            uint64_t(dsiProfile.mode.clockKHz)*1000;
        const uint32_t htotal=dsiProfile.wmHtotal();
        const bool ipcPlan=(x.ipcOriginal&8) || controllerIPC;
        const bool yTiled=((ctl>>10)&7)==4;
        x.plan=Display13WM::plan(width,htotal,pixelHz,
            allocation,c.latency,ipcPlan,yTiled,height);
        const bool canonicalOk=x.plan.status==
                Display13WM::Status::Complete &&
            x.plan.normal[0].enable && x.plan.sagv.enable &&
            x.plan.transition.enable && !wm0OnlyByte;
        if(canonicalOk) {
            for(unsigned i=0;i<6;++i)
                x.expected[i]=x.plan.normal[i].encoded();
            x.expected[6]=x.plan.transition.encoded();
            x.expected[7]=x.plan.sagv.encoded();
            x.expected[8]=x.plan.sagvTransition.encoded();
        }
        const uint32_t hwSize=x.t0.v[snapshotIndex(0x70190)];
        const bool planInputsOk=planeObject && powered &&
            Display13WM::supportedRGBControl(ctl) &&
            width==((hwSize&0x1FFF)+1) &&
            height==(((hwSize>>16)&0x1FFF)+1) &&
            yTiled==(((x.t0.v[snapshotIndex(0x70180)]>>10)&7)==4) &&
            display13FBWatermarkHooksReady && c.dbuf.begun &&
            Display13DBUF::stableForWatermarks(c.dbuf,0);
        // Retire zero-write precheck: power() writes slice
        // request registers directly through the map, outside
        // the window/ledger, so retire must be provably
        // write-free before any program write.
        uint32_t unretiredAfter=0;
        for(unsigned p=1;p<3;++p)
            unretiredAfter|=c.dbuf.pipe[p].unretired;
        const uint32_t consumersAfter=
            Display13DBUF::tracked(c.dbuf) |
            (c.dbuf.updating ? unretiredAfter : 0);
        const uint32_t wanted=consumersAfter|unretiredAfter|
            c.dbuf.initialRequests;
        uint32_t sliceRequestBits=0;
        bool retireOk=powered && c.dbuf.begun &&
            (c.dbuf.selected&1U) && !c.dbuf.updating &&
            !c.dbuf.faulted &&
            read(0x4438C)==c.dbuf.mbus &&
            (wells&3)==3;
        for(unsigned i=0;i<4;++i) {
            const uint32_t value=x.t0.v[snapshotIndex(
                Display13DBUF::regs[i])];
            if(value&Display13DBUF::Request)
                sliceRequestBits|=1U<<i;
            const bool enable=(wanted>>i)&1U;
            const bool request=
                (value&Display13DBUF::Request)!=0;
            const bool on=(value&Display13DBUF::On)!=0;
            if(value==UINT32_MAX || on!=enable ||
               (enable && !request) ||
               (!enable && (c.dbuf.owned&(1U<<i))))
                retireOk=false;
        }
        r[67]=uint64_t(wanted)|(uint64_t(consumersAfter)<<8) |
            (uint64_t(unretiredAfter)<<16) |
            (uint64_t(c.dbuf.initialRequests)<<24) |
            (uint64_t(c.dbuf.owned)<<32) |
            (uint64_t(c.dbuf.requested)<<40) |
            (uint64_t(c.dbuf.powered)<<48);
        r[68]=sliceRequestBits;
        // Latch inputs proven read-only since G18/G19; recheck
        // the load-bearing ones so latch cannot fault on a
        // stale assumption.
        auto scaler=Display13FBMemory::field<OSObject *>(
            path,0x32C0);
        const bool scalerOk=scaler &&
            scaler->getMetaClass()->getClassSize()>=0x58;
        bool otherPlanesOff=powered;
        for(unsigned i=0;i<4;++i)
            if(x.secT0.v[i*11]&Display13WM::Enabled)
                otherPlanesOff=false;
        Display13FBClockIO clockIO {c.map};
        const uint64_t nativeHz=mapValid ?
            Display13Clock::read(clockIO,
                display13ClockVariant()).nativeHz() : 0;
        const bool inheritedClockOk=nativeHz &&
            (dsiG15Trace[79]&2ULL) &&
            dsiG15Trace[53]==nativeHz && !underrunsBefore;
        const uint32_t timingReg=c.transcoders.timing(0);
        const uint32_t ht=powered ? read(timingReg) : 0;
        const uint32_t vt=powered ? read(timingReg+0xC) : 0;
        // DSI transcoder conf lives at transcoders.control(0)
        // (0x7B008), not snapshot 0x70008 (normal PIPECONF,
        // correctly 0 on the DSI route; stage61b T0 false-fail).
        const uint32_t pipeConf=powered ?
            read(c.transcoders.control(0)) : 0;
        const bool cursorOff=
            !(x.t0.v[snapshotIndex(0x70080)]&63);
        const bool linetimeOk=
            x.t0.v[snapshotIndex(0x45270)]==
                Display13WM::pipeLineTime(htotal,pixelHz);
        const bool timingOk=
            ((ht>>16)&0x3FFF)+1==1440 &&
            (ht&0x3FFF)+1==width/2 &&
            ((vt>>16)&0x3FFF)+1>=height;
        const bool confOk=
            (pipeConf&0xC0000000U)==0xC0000000U;
        const bool latchInputsOk=powered && scalerOk &&
            cursorOff && otherPlanesOff && inheritedClockOk &&
            linetimeOk && timingOk && confOk;
        const bool secondaryOk=powered &&
            (x.poweredMask&1U) && otherPlanesOff;
        // Writer binding sub-conditions, as G20 stage60b.
        const bool wAccess=c.access!=nullptr;
        const bool wSize=wAccess &&
            static_cast<OSObject *>(c.access)->
                getMetaClass()->getClassSize()>=0x68;
        const bool wLen=wSize &&
            Display13FBMemory::field<uint32_t>(c.access,0x60)==
                0x1000000;
        const bool wSlot=wSize &&
            Display13FBMemory::field<void *>(c.access,0) &&
            Display13FBMemory::field<uintptr_t>(
                Display13FBMemory::field<void *>(c.access,0),0x130)==
                adlnWMWrite32;
        const bool wBound=adlnWriterMappingBound();
        auto &in=x.t0in;in={};
        in.identity=true;
        in.powered=powered;
        in.engine=c.engineEnabled;
        in.hooks=display13FBWatermarkHooksReady;
        in.mapValid=mapValid;
        in.writerBound=mapValid && wAccess && wSize && wLen &&
            wSlot && wBound;
        in.armFunctions=adlnWMArmUpdate && adlnWMPrepareTrigger &&
            adlnWMWrite32 && orgDisplay13GMBusWrite;
        in.queueCount=queueCount;
        in.fbByte=Display13FBMemory::field<uint8_t>(fb,0x4A48);
        in.dbufUpdating=c.dbuf.updating!=0;
        in.dbufFaulted=c.dbuf.faulted;
        in.dbufPendingRaw=c.dbuf.pipe[0].pendingRaw;
        in.dsbIdle=powered && dsbIdle(x.t0);
        in.faults=g20FaultBitmap()!=0;
        in.wmPending=c.pipe[0].wmPending!=0;
        in.wmBusy=c.pipe[0].wmProgramming ||
            c.pipe[0].wmCommitting || c.pipe[0].destroyingPath;
        const bool sNotMax=x.surface!=UINT32_MAX;
        const bool sAligned=!(x.surface&4095);
        const bool sLiveEq=
            x.t0.v[snapshotIndex(0x701AC)]==x.surface;
        in.surfaceValid=powered && sNotMax && sAligned && sLiveEq;
        in.planeEnabled=powered &&
            (x.t0.v[snapshotIndex(0x70180)]&
             Display13WM::Enabled)!=0;
        in.wm0Enabled=(x.inherited[0]&
            Display13WM::Enabled)!=0;
        in.sagvEnabled=(x.inherited[7]&
            Display13WM::Enabled)!=0;
        in.markerDisabled=!(x.inherited[5]&
            Display13WM::Enabled);
        uint32_t mask=t0Mask(in);
        if(planInputsOk)mask|=G21T0PlanInputs;
        if(retireOk)mask|=G21T0RetireZeroWrite;
        if(secondaryOk)mask|=G21T0Secondary;
        if(planeObject)mask|=G21T0PlaneObject;
        if(latencyOk)mask|=G21T0Latency;
        if(allocationOk)mask|=G21T0Allocation;
        if(canonicalOk)mask|=G21T0Canonical;
        if(latchInputsOk)mask|=G21T0LatchInputs;
        t0MaskSeen=mask;
        r[2]=mask;
        uint32_t firstMissing=UINT32_MAX;
        for(unsigned i=0;i<24;++i)
            if(!(mask&(1U<<i))) {firstMissing=i;break;}
        r[3]=firstMissing;
        r[8]=uint64_t(queueCount) |
            (uint64_t(in.fbByte)<<32) |
            (uint64_t(controllerIPC)<<40) |
            (uint64_t(wm0OnlyByte)<<48);
        r[9]=uint64_t(x.surface) |
            (uint64_t(x.ipcOriginal)<<32);
        r[10]=uint64_t(wells)|(uint64_t(x.poweredMask)<<32);
        r[13]=g20FaultBitmap();
        r[26]=uint64_t(static_cast<uint32_t>(x.plan.status)) |
            (uint64_t(width)<<32);
        r[27]=uint64_t(height)|(uint64_t(htotal)<<32);
        r[28]=pixelHz;
        r[29]=uint64_t(allocation)|(uint64_t(ctl)<<32);
        r[69]=uint64_t(x.planePendingOriginal) |
            (uint64_t(x.trackedRaw)<<32);
        r[70]=c.pipe[0].wmPending;
        r[73]=uint64_t(mapValid)|(uint64_t(wAccess)<<1) |
            (uint64_t(wSize)<<2)|(uint64_t(wLen)<<3) |
            (uint64_t(wSlot)<<4)|(uint64_t(wBound)<<5) |
            (uint64_t(powered)<<8)|(uint64_t(sNotMax)<<9) |
            (uint64_t(sAligned)<<10)|(uint64_t(sLiveEq)<<11) |
            (uint64_t(in.planeEnabled)<<12) |
            (uint64_t(planeObject)<<16) |
            (uint64_t(canonicalOk)<<17) |
            (uint64_t(retireOk)<<18) |
            (uint64_t(secondaryOk)<<19) |
            (uint64_t(latencyOk)<<20) |
            (uint64_t(allocationOk)<<21) |
            (uint64_t(latchInputsOk)<<22) |
            (uint64_t(scalerOk)<<23) |
            (uint64_t(inheritedClockOk)<<24) |
            (uint64_t(otherPlanesOff)<<25) |
            (uint64_t(cursorOff)<<26) |
            (uint64_t(linetimeOk)<<27) |
            (uint64_t(timingOk)<<28) |
            (uint64_t(confOk)<<29);
        g21Pack9(&r[16],x.inherited);
        g21Pack9(&r[21],x.expected);
        g20PackSnapshot(&r[G21SnapshotBase],x.t0);
        g21PackSecondary(&r[G21SecondaryBase],x.secT0);
        t0Ok=mask==G21T0RequiredMask;
        if(!t0Ok) {verdict=G21T0Failed;reason=G21T0;}
    } while(false);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    ++t0Attempts;
    if(attempt<4)r[74]|=uint64_t(t0MaskSeen)<<(16*attempt);
    const uint32_t missing=G21T0RequiredMask&~t0MaskSeen;
    if(t0Ok || verdict==G21IdentityFailed || !missing ||
       (missing&~T0TransientMask))break;
    IOSleep(20);
    }
    r[75]=t0Attempts;
    if(!t0Ok) {fb->release();finish();return;}
    const uintptr_t base=c.map->getVirtualAddress();
    auto read=[&](uint32_t reg) {
        return *reinterpret_cast<volatile uint32_t *>(base+reg);
    };
    // Save CPU state and fill the plane pending DDB with the
    // tracked raw (setup/program consume it; pre-veto donor
    // never ran WMSetup so it still holds 0). Restored after.
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    x.savedPlan=c.pipe[0].wm[0];
    x.savedProgram=c.pipe[0].wmProgram[0];
    x.savedLatch=c.pipe[0].wmLatch;
    x.savedDbuf=c.dbuf;
    x.savedWatermarkClockHz=c.pipe[0].watermarkClockHz;
    x.savedWmPending=c.pipe[0].wmPending;
    x.savedWmSurface=c.pipe[0].wmSurface[0];
    x.savedWm0Only=c.pipe[0].wm0Only[0];
    for(unsigned i=0;i<18;++i)
        x.planeWMFields[i]=Display13FBMemory::field<uint32_t>(
            x.plane,0x15C+4*i);
    *reinterpret_cast<uint32_t *>(
        reinterpret_cast<uint8_t *>(x.plane)+0x10C)=x.trackedRaw;
    const uint32_t queueBeforeProgram=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    // Program window: exact allowed list, both permits.
    unsigned count=0;
    if(x.ipcOriginal!=x.wantedIPC)
        x.list[count++]={0x45004,x.wantedIPC};
    for(unsigned i=0;i<9;++i)
        x.list[count++]={g21WMRegisters[i],x.expected[i]};
    x.list[count++]={0x7019C,x.surface};
    const unsigned programCount=count;
    g21WindowReset(x.list,count,x.surface,false);
    x.ledgerBefore[0]=__atomic_load_n(&g20Ledger.count[0],
        __ATOMIC_RELAXED);
    x.ledgerBefore[1]=__atomic_load_n(&g20Ledger.count[1],
        __ATOMIC_RELAXED);
    g20Window.programPermitIssued=1;
    __atomic_store_n(&g20Window.programPermit,1U,
        __ATOMIC_RELAXED);
    if(g20Window.armPermitIssuedTotal<3) {
        ++g20Window.armPermitIssuedTotal;
        g20Window.armPermitIssued=1;
        __atomic_store_n(&g20Window.armPermit,1U,
            __ATOMIC_RELAXED);
    }
    programAttempted=true;
    __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
    adlnWMEnable(x.plane,true,false);
    __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.programPermit,0U,
        __ATOMIC_RELAXED);
    for(unsigned s=0;s<2;++s)
        x.ledgerDelta[s]=__atomic_load_n(&g20Ledger.count[s],
            __ATOMIC_RELAXED)-x.ledgerBefore[s];
    const bool programPcodeTruncated=g20Window.pcodeStage!=0;
    g21WindowReceipt(r,43,G21WindowBase);
    r[55]=uint64_t(x.ledgerDelta[0])|(x.ledgerDelta[1]<<32);
    r[57]=uint64_t(g20Window.programPermitIssued) |
        (uint64_t(g20Window.programPermitConsumed)<<8) |
        (uint64_t(g20Window.armPermitIssued)<<16) |
        (uint64_t(g20Window.armPermitConsumed)<<24) |
        (uint64_t(g20Window.permitRejectMask)<<32);
    // After-program state and snapshots.
    uint32_t queueAfterProgram=UINT32_MAX,wmPendingAfter=0;
    uint32_t faultAfterProgram=0;
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    x.program=c.pipe[0].wmProgram[0];
    x.latch=c.pipe[0].wmLatch;
    wmPendingAfter=c.pipe[0].wmPending;
    faultAfterProgram=g20FaultBitmap();
    r[71]=c.pipe[0].watermarkClockHz;
    queueAfterProgram=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    g20Snapshot(base,x.prog);
    g21Secondary(base,x.poweredMask,x.secProg);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    r[30]=uint64_t(static_cast<uint32_t>(x.program.status)) |
        (uint64_t(x.program.writes)<<8) |
        (uint64_t(x.program.readbacks)<<16) |
        (uint64_t(queueAfterProgram==0)<<24) |
        (uint64_t(queueAfterProgram)<<32);
    r[31]=uint64_t(x.program.lastReg) |
        (uint64_t(x.program.expected)<<32);
    r[32]=uint64_t(x.program.observed) |
        (uint64_t(x.surface)<<32);
    r[33]=uint64_t(static_cast<uint32_t>(x.latch.status)) |
        (uint64_t(static_cast<uint32_t>(x.latch.check))<<8) |
        (uint64_t(x.latch.clockDonorFits)<<16) |
        (uint64_t(x.latch.clockInherited)<<24) |
        (uint64_t(x.latch.clockFitsPass)<<32);
    r[34]=uint64_t(x.latch.frameBefore) |
        (uint64_t(x.latch.frameAfter)<<32);
    r[35]=uint64_t(x.latch.waitUs)|(uint64_t(x.latch.budgetUs)<<32);
    r[36]=uint64_t(x.latch.lastReg)|(uint64_t(x.latch.expected)<<32);
    r[37]=uint64_t(x.latch.observed) |
        (uint64_t(x.latch.pipeControl)<<32);
    r[38]=uint64_t(x.latch.planeControl) |
        (uint64_t(x.latch.cursorControl)<<32);
    r[39]=x.latch.clockHz;
    r[59]=uint64_t(queueBeforeProgram) |
        (uint64_t(queueAfterProgram)<<32);
    r[13]|=uint64_t(faultAfterProgram)<<32;
    r[70]|=(uint64_t(wmPendingAfter)<<8);
    g20PackSnapshot(&r[G21SnapshotBase+27],x.prog);
    g21PackSecondary(&r[G21SecondaryBase+42],x.secProg);
    const uint64_t progDiff=diffMask(x.t0,x.prog);
    secondaryDiffMask(x.secT0,x.secProg,x.secDiff);
    r[61]=progDiff;r[63]=x.secDiff[0];r[64]=x.secDiff[1];
    uint64_t allowedDiff=1ULL<<IPCIndex;
    for(unsigned i=0;i<9;++i)
        allowedDiff|=1ULL<<snapshotIndex(g21WMRegisters[i]);
    const bool programOk=
        x.program.status==Display13WM::Status::Complete &&
        x.program.writes==9 && x.program.readbacks==9 &&
        x.latch.status==Display13WM::Status::Complete &&
        x.latch.clockFitsPass && x.latch.clockInherited &&
        !queueAfterProgram &&
        g20Window.allowedSeen==programCount &&
        !g20Window.blocked && !programPcodeTruncated &&
        x.ledgerDelta[0]+x.ledgerDelta[1]==programCount &&
        g20Window.programPermitConsumed==1 &&
        g20Window.armPermitConsumed==1 &&
        !(progDiff&~allowedDiff) &&
        !x.secDiff[0] && !x.secDiff[1] &&
        !wmPendingAfter && !faultAfterProgram;
    // Observation window: canonical WM live at the inherited
    // clock. Underrun growth revokes the inheritance premise.
    bool observeOk=false,observeRan=false;
    if(programOk) {
        observeRan=true;
        const uint32_t frameStart=read(0x70040);
        const uint32_t iirStart=read(0x44408);
        const uint64_t underStart=g20Underruns();
        uint64_t vblankStart=UINT64_MAX;
        if(display13FBIRQ.lock) {
            const auto saved=IOSimpleLockLockDisableInterrupt(
                display13FBIRQ.lock);
            vblankStart=display13FBIRQ.state.vblanks[0];
            IOSimpleLockUnlockEnableInterrupt(
                display13FBIRQ.lock,saved);
        }
        uint64_t startTicks=0,startNs=0;
        clock_get_uptime(&startTicks);
        absolutetime_to_nanoseconds(startTicks,&startNs);
        uint32_t waitUs=0;
        while(waitUs<1100000) {
            IOSleep(10);
            uint64_t nowTicks=0,nowNs=0;
            clock_get_uptime(&nowTicks);
            absolutetime_to_nanoseconds(nowTicks,&nowNs);
            waitUs=static_cast<uint32_t>((nowNs-startNs)/1000);
        }
        const uint32_t frameEnd=read(0x70040);
        const uint32_t iirEnd=read(0x44408);
        const uint64_t underEnd=g20Underruns();
        uint64_t vblankEnd=UINT64_MAX;
        if(display13FBIRQ.lock) {
            const auto saved=IOSimpleLockLockDisableInterrupt(
                display13FBIRQ.lock);
            vblankEnd=display13FBIRQ.state.vblanks[0];
            IOSimpleLockUnlockEnableInterrupt(
                display13FBIRQ.lock,saved);
        }
        const uint32_t frameDelta=
            frameAdvance(frameStart,frameEnd);
        const uint64_t underDelta=
            underStart==UINT64_MAX || underEnd==UINT64_MAX ?
            UINT64_MAX : underEnd-underStart;
        r[40]=uint64_t(frameDelta) |
            ((underDelta>UINT32_MAX ? uint64_t(UINT32_MAX) :
              underDelta)<<32);
        r[41]=uint64_t(waitUs)|(uint64_t(iirStart)<<32);
        r[42]=uint64_t(iirEnd)|(uint64_t(frameEnd)<<32);
        r[78]=vblankStart==UINT64_MAX ||
                vblankEnd==UINT64_MAX ?
            UINT64_MAX : vblankEnd-vblankStart;
        observeOk=!underDelta && frameDelta>=30 &&
            !(iirEnd&UnderrunMask&~iirStart);
    }
    // Restore once if any program write may have landed.
    bool restoreOk=false;
    const bool writesLanded=g20Window.allowedSeen ||
        x.program.writes || x.prog.v[IPCIndex]!=x.ipcOriginal;
    if(writesLanded) {
        restoreAttempted=true;
        uint32_t queueBeforeRestore=UINT32_MAX;
        IORecursiveLockLock(mutex);
        IOLockLock(c.lock);
        queueBeforeRestore=
            Display13FBMemory::field<uint32_t>(x.path,0x35F0);
        IOLockUnlock(c.lock);
        IORecursiveLockUnlock(mutex);
        r[60]=queueBeforeRestore;
        if(!queueBeforeRestore) {
            unsigned rcount=0;
            for(unsigned i=0;i<9;++i)
                x.list[rcount++]={g21WMRegisters[i],
                    x.inherited[i]};
            x.list[rcount++]={0x45004,x.ipcOriginal};
            x.list[rcount++]={0x7019C,x.surface};
            g21WindowReset(x.list,rcount,x.surface,true);
            x.ledgerBefore[0]=__atomic_load_n(
                &g20Ledger.count[0],__ATOMIC_RELAXED);
            x.ledgerBefore[1]=__atomic_load_n(
                &g20Ledger.count[1],__ATOMIC_RELAXED);
            __atomic_store_n(&g20Window.active,1U,
                __ATOMIC_RELEASE);
            uint32_t readbackMask=0;
            IORecursiveLockLock(mutex);
            IOLockLock(c.lock);
            for(unsigned i=0;i<9;++i) {
                reinterpret_cast<void (*)(void *,uint64_t,
                    uint32_t)>(adlnWMWrite32)(c.access,
                    g21WMRegisters[i],x.inherited[i]);
                if(read(g21WMRegisters[i])==x.inherited[i])
                    readbackMask|=1U<<i;
            }
            reinterpret_cast<void (*)(void *,uint64_t,uint32_t)>(
                adlnWMWrite32)(c.access,0x45004,x.ipcOriginal);
            if(read(0x45004)==x.ipcOriginal)
                readbackMask|=1U<<9;
            IOLockUnlock(c.lock);
            // Queue the trigger under the FB mutex (owner
            // released), verify the packet, then arm.
            reinterpret_cast<void (*)(void *,uint32_t,uint32_t,
                uint32_t)>(adlnWMPrepareTrigger)(
                    x.path,0x7019C,x.surface,0x13);
            const bool queued=
                Display13FBMemory::field<uint32_t>(
                    x.path,0x35F0)==1 &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F0)==0x7019C &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F4)==x.surface &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F8)==0x13;
            IORecursiveLockUnlock(mutex);
            if(queued && g20Window.armPermitIssuedTotal<3) {
                ++g20Window.armPermitIssuedTotal;
                g20Window.armPermitIssued=1;
                __atomic_store_n(&g20Window.armPermit,1U,
                    __ATOMIC_RELAXED);
            }
            if(queued)
                reinterpret_cast<void (*)(void *)>(
                    adlnWMArmUpdate)(fb);
            __atomic_store_n(&g20Window.active,0U,
                __ATOMIC_RELEASE);
            __atomic_store_n(&g20Window.armPermit,0U,
                __ATOMIC_RELAXED);
            for(unsigned s=0;s<2;++s)
                x.ledgerDelta[s]=__atomic_load_n(
                    &g20Ledger.count[s],__ATOMIC_RELAXED)-
                    x.ledgerBefore[s];
            const bool restorePcodeTruncated=
                g20Window.pcodeStage!=0;
            g21WindowReceipt(r,49,G21WindowBase+32);
            r[56]=uint64_t(x.ledgerDelta[0]) |
                (x.ledgerDelta[1]<<32);
            r[58]=uint64_t(g20Window.armPermitIssued)<<16 |
                (uint64_t(g20Window.armPermitConsumed)<<24) |
                (uint64_t(g20Window.permitRejectMask)<<32);
            r[76]=readbackMask;
            r[77]=uint64_t(programCount) |
                (uint64_t(rcount)<<32);
            // Wait queue drain + frame advance >=2, bounded.
            bool drained=false,timeout=false;
            uint32_t frameT1=0,frameT2=0,waitUs=0;
            uint64_t startTicks=0,startNs=0;
            clock_get_uptime(&startTicks);
            absolutetime_to_nanoseconds(startTicks,&startNs);
            for(;;) {
                const uint32_t queue=
                    Display13FBMemory::field<uint32_t>(
                        x.path,0x35F0);
                const uint32_t frame=read(0x70040);
                if(!queue && !drained) {
                    drained=true;frameT1=frame;
                }
                if(drained && frameAdvance(frameT1,frame)>=2) {
                    frameT2=frame;break;
                }
                uint64_t nowTicks=0,nowNs=0;
                clock_get_uptime(&nowTicks);
                absolutetime_to_nanoseconds(nowTicks,&nowNs);
                waitUs=static_cast<uint32_t>(
                    (nowNs-startNs)/1000);
                if(waitUs>=WaitBudgetUs) {
                    timeout=true;frameT2=frame;break;
                }
                IOSleep(1);
            }
            uint32_t queueAfterRestore=UINT32_MAX;
            IORecursiveLockLock(mutex);
            IOLockLock(c.lock);
            g20Snapshot(base,x.rest);
            g21Secondary(base,x.poweredMask,x.secRest);
            queueAfterRestore=
                Display13FBMemory::field<uint32_t>(
                    x.path,0x35F0);
            IOLockUnlock(c.lock);
            IORecursiveLockUnlock(mutex);
            r[60]|=uint64_t(queueAfterRestore)<<32;
            g20PackSnapshot(&r[G21SnapshotBase+54],x.rest);
            g21PackSecondary(&r[G21SecondaryBase+84],x.secRest);
            const uint64_t restDiff=diffMask(x.t0,x.rest);
            secondaryDiffMask(x.secT0,x.secRest,x.secDiff);
            r[62]=restDiff;
            r[65]=x.secDiff[0];r[66]=x.secDiff[1];
            uint32_t sliceAfter=0;
            for(unsigned i=0;i<4;++i)
                if(x.rest.v[snapshotIndex(
                        Display13DBUF::regs[i])] &
                    Display13DBUF::Request)
                    sliceAfter|=1U<<i;
            r[68]|=uint64_t(sliceAfter)<<32;
            restoreOk=queued && drained && !timeout &&
                !queueAfterRestore &&
                frameAdvance(frameT1,frameT2)>=2 &&
                readbackMask==0x3FF &&
                g20Window.allowedSeen==rcount &&
                !g20Window.blocked &&
                !restorePcodeTruncated &&
                x.ledgerDelta[0]+x.ledgerDelta[1]==rcount &&
                g20Window.armPermitConsumed==1 &&
                !restDiff && !x.secDiff[0] && !x.secDiff[1] &&
                dsbIdle(x.rest) &&
                !(underrunBits(x.rest)&~underrunBits(x.t0));
        }
    } else {
        // No write landed (permit/gate refused before any
        // program write): hardware still holds inherited
        // state; snapshot it as the restore evidence.
        IORecursiveLockLock(mutex);
        IOLockLock(c.lock);
        g20Snapshot(base,x.rest);
        g21Secondary(base,x.poweredMask,x.secRest);
        IOLockUnlock(c.lock);
        IORecursiveLockUnlock(mutex);
        g20PackSnapshot(&r[G21SnapshotBase+54],x.rest);
        g21PackSecondary(&r[G21SecondaryBase+84],x.secRest);
        const uint64_t restDiff=diffMask(x.t0,x.rest);
        secondaryDiffMask(x.secT0,x.secRest,x.secDiff);
        r[62]=restDiff;r[65]=x.secDiff[0];r[66]=x.secDiff[1];
        restoreOk=!restDiff && !x.secDiff[0] &&
            !x.secDiff[1];
    }
    // Restore CPU state the owner path touched. A latched
    // watermarkFaulted from this experiment stays (veto
    // poisons it next anyway); everything else returns to
    // its pre-experiment value.
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    *reinterpret_cast<uint32_t *>(
        reinterpret_cast<uint8_t *>(x.plane)+0x10C)=
        x.planePendingOriginal;
    for(unsigned i=0;i<18;++i)
        *reinterpret_cast<uint32_t *>(
            reinterpret_cast<uint8_t *>(x.plane)+0x15C+4*i)=
            x.planeWMFields[i];
    c.pipe[0].wm[0]=x.savedPlan;
    c.pipe[0].wmProgram[0]=x.savedProgram;
    c.pipe[0].wmLatch=x.savedLatch;
    c.pipe[0].watermarkClockHz=x.savedWatermarkClockHz;
    c.pipe[0].wmPending=x.savedWmPending;
    c.pipe[0].wmSurface[0]=x.savedWmSurface;
    c.pipe[0].wm0Only[0]=x.savedWm0Only;
    c.dbuf=x.savedDbuf;
    r[70]|=(uint64_t(c.pipe[0].wmPending)<<16) |
        (uint64_t(c.pipe[0].wmProgramming)<<24) |
        (uint64_t(c.pipe[0].wmCommitting)<<32);
    r[72]=c.pipe[0].watermarkClockHz;
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    if(programOk && observeOk && restoreOk) {
        verdict=G21Complete;reason=G21None;
    } else if(!programOk) {
        verdict=restoreOk ? G21ProgramFailedRestored :
            G21ProgramFailedRestoreFailed;
        reason=x.program.status!=
                Display13WM::Status::Complete ? G21Program :
            x.latch.status!=Display13WM::Status::Complete ?
                G21Latch : G21Window;
    } else if(observeRan && !observeOk) {
        verdict=restoreOk ? G21ObserveFailedRestored :
            G21ObserveFailedRestoreFailed;
        reason=G21Observe;
    } else {
        verdict=G21RestoreFailed;reason=G21Restore;
    }
    fb->release();
    finish();
}

// G22/stage62 DBUF layout true write + WM reprogram + latch
// + restore. Runs once, pre-veto, after the G16-G19 capture,
// replacing the G21 program this round (WM program/latch
// proven in 61b). Primary DDB [0,2048)->[40,2048) through
// the donor org (wait=false, timed) and cursor DDB
// empty->[0,40) through the cursor wrap, each under its own
// single-use DBUFWrite permit inside one interception window
// (allowed list DDBx2 + IPC? + WM 9 + trigger = 13; PCODE
// command-8 groups stay intercepted/classified), then
// adlnWMEnable reprograms WM at allocation 2008 and arms
// under the 61b permits so the donor latch verifies the new
// DDB pair (61a inherited ClockFits). The intermediate state
// (new DDB + old WM allocation 2048) is never armed or
// frame-waited; cursor WM is not programmed (cursor inactive,
// 40 blocks are a reservation only). A ~1.1s observation
// checks underrun/frame deltas; restore writes the inherited
// DDB pair directly (cursor cleared first, then primary, one
// burst with WM 9 + IPC, no arm/frame wait between) and arms
// under a second permit tolerating this experiment's own
// watermarkFaulted, with the full primary + secondary diff
// identical to T0. CPU state (plane pending DDB/WM fields,
// stored plans/programs/latch, watermarkClockHz, wmPending,
// DBUF state) is saved before and restored after; a latched
// watermarkFaulted stays. LevelCap, veto, Accepted and CDCLK
// untouched; any failure stops, restore runs at most once,
// and the veto proceeds exactly as before.
struct G22Context {
    IOService *fb;
    OSObject *path;
    OSObject *plane;
    IORecursiveLock *mutex;
    uint32_t surface {},ipcOriginal {},wantedIPC {};
    uint32_t inherited[9] {},expected[9] {};
    uint32_t planePendingOriginal {},trackedRaw {};
    uint32_t inheritedPrimaryRaw {},inheritedCursorRaw {};
    uint32_t planeWMFields[18] {};
    Display13WM::Plan plan,savedPlan,savedCursorPlan;
    Display13WM::Program savedProgram,savedCursorProgram;
    Display13WM::Latch savedLatch;
    Display13DBUF::State savedDbuf;
    uint64_t savedWatermarkClockHz {};
    uint32_t savedWmPending {},savedWmSurface {};
    uint32_t savedWmSurface1 {};
    bool savedWm0Only {},savedWm0Only1 {};
    uint32_t wells {},poweredMask {};
    uint32_t sliceRegs[4] {};
    uint32_t layoutStatus {},layoutPrimaryStart {};
    uint32_t layoutPrimaryEnd {},layoutCursorStart {};
    uint32_t layoutCursorEnd {};
    uint32_t plannedStatus {},plannedPrimaryStart {};
    uint32_t plannedPrimaryEnd {},plannedCursorStart {};
    uint32_t plannedCursorEnd {};
    bool layoutActive {};
    uint32_t wantedPrimary {},wantedCursor {},wantedRetire {};
    bool primaryStepOk {},cursorStepOk {};
    uint32_t primaryDurationUs {},cursorDurationUs {};
    uint32_t planePendingAfterPrimary {};
    uint32_t planePendingAfterCursor {};
    Display13WM::Writeback::Snapshot t0,prog,rest;
    Display13WM::Writeback::SecondarySnapshot secT0,secProg,
        secRest;
    // Phase scratch in member storage, not on the boot stack
    // (CI boot_stack_limits: frame budget 2048 bytes).
    Display13WM::Writeback::AllowedWrite list[
        Display13WM::Writeback::WindowListMax] {};
    Display13WM::Program program;
    Display13WM::Latch latch;
    uint64_t ledgerBefore[2] {},ledgerDelta[2] {};
    uint64_t secDiff[2] {};
    Display13WM::Writeback::T0Inputs t0in;
};
static_assert(sizeof(G22Context)<=640*sizeof(uint64_t),
    "G22 context exceeds member storage");
static uint64_t g22DbufStateWord(
        const Display13DBUF::State &d) {
    return uint64_t(d.begun)|(uint64_t(d.faulted)<<8) |
        (uint64_t(d.updating&0xFF)<<16) |
        (uint64_t(d.selected&0xFF)<<24) |
        (uint64_t(d.capacity&0xFF)<<32) |
        (uint64_t(d.joined)<<40) |
        (uint64_t(d.consumers&0xFF)<<48) |
        (uint64_t(d.unretired&0xFF)<<56);
}
// Read-only layout queries for the G22 T0, in their own frame
// (boot stack budget). singlePipeLayout/plannedLayout must
// both name primary [40,2048) + cursor [0,40).
__attribute__((noinline)) static void g22CaptureLayouts(
        uintptr_t base,bool readable,
        const Display13DBUF::State &dbuf,G22Context &x) {
    struct LayoutIO {
        uintptr_t base;
        uint32_t read(uint32_t reg) const {
            return base ? *reinterpret_cast<
                volatile uint32_t *>(base+reg) : UINT32_MAX;
        }
    } layoutIO {base};
    const auto layout=readable ?
        Display13DBUF::singlePipeLayout(layoutIO,dbuf) :
        Display13DBUF::Layout {};
    x.layoutStatus=static_cast<uint32_t>(layout.status);
    x.layoutActive=layout.active;
    x.layoutPrimaryStart=layout.primary.start;
    x.layoutPrimaryEnd=layout.primary.end;
    x.layoutCursorStart=layout.cursor.start;
    x.layoutCursorEnd=layout.cursor.end;
    const auto planned=Display13DBUF::plannedLayout(
        dbuf.capacity ? dbuf.capacity : dbuf.selected,0);
    x.plannedStatus=static_cast<uint32_t>(planned.status);
    x.plannedPrimaryStart=planned.primary.start;
    x.plannedPrimaryEnd=planned.primary.end;
    x.plannedCursorStart=planned.cursor.start;
    x.plannedCursorEnd=planned.cursor.end;
}
__attribute__((noinline)) void XE::dsiGateG22DBUF(
        IOService *that) {
    using namespace XELP::DSI::Gate;
    using namespace Display13WM::Writeback;
    if(!dsiGateDual() || dsiGateEffectiveLevel()!=2)return;
    if(__atomic_exchange_n(&dsiG22Done,1U,__ATOMIC_ACQ_REL))return;
    auto &c=display13FBPower;
    uint64_t *r=dsiG22Receipt;
    for(unsigned i=0;i<G22Words;++i)r[i]=0;
    r[0]=1;r[3]=UINT32_MAX;
    g20Window.armPermitIssuedTotal=0;
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.programPermit,0U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitPrimary,0U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitCursor,0U,
        __ATOMIC_RELAXED);
    uint32_t verdict=G22NotRun,reason=G22None;
    uint32_t identity=0;
    bool programAttempted=false,restoreAttempted=false;
    auto &x=*reinterpret_cast<G22Context *>(dsiG22Context);
    for(unsigned i=0;i<640;++i)dsiG22Context[i]=0;
    const uint64_t underrunsBefore=g20Underruns();
    r[11]=underrunsBefore;
    r[4]=__atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED);
    r[5]=__atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED);
    auto finish=[&]() {
        r[1]=uint64_t(verdict)|(uint64_t(reason)<<8) |
            (uint64_t(dsiGateEffectiveLevel())<<16) |
            (uint64_t(dsiGateLevel)<<24) |
            (uint64_t(programAttempted)<<32) |
            (uint64_t(restoreAttempted)<<40);
        r[3]|=uint64_t(identity)<<32;
        r[6]=__atomic_load_n(&g20Ledger.count[0],
            __ATOMIC_RELAXED);
        r[7]=__atomic_load_n(&g20Ledger.count[1],
            __ATOMIC_RELAXED);
        r[12]=g20Underruns();
        if(c.lock) {
            IOLockLock(c.lock);
            r[14]=g20FaultBitmap();
            IOLockUnlock(c.lock);
        }
        __atomic_store_n(&dsiG22Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    };
    if(!that || that!=c.controller ||
       that->getMetaClass()->getClassSize()<0x1C20) {
        verdict=G22IdentityFailed;reason=G22Controller;
        finish();return;
    }
    identity|=1U<<0;
    auto fb=__atomic_load_n(&c.pipe[0].memoryFramebuffer,
        __ATOMIC_ACQUIRE);
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90) {
        verdict=G22IdentityFailed;reason=G22Framebuffer;
        finish();return;
    }
    identity|=1U<<1;
    fb->retain();
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);
    if(!mutex || !c.lock) {
        verdict=G22IdentityFailed;reason=G22LockObject;
        fb->release();finish();return;
    }
    x.fb=fb;x.mutex=mutex;
    const uint32_t controllerIPC=
        Display13FBMemory::field<uint8_t>(that,0x1B4C);
    const uint32_t wm0OnlyByte=
        Display13FBMemory::field<uint8_t>(that,0x1B0B);
    bool t0Ok=false;
    uint32_t t0MaskSeen=0;
    unsigned t0Attempts=0;
    for(unsigned attempt=0;attempt<5;++attempt) {
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    do {
        if(Display13FBMemory::boundPipe(c.pipe,fb)!=0) {
            verdict=G22IdentityFailed;reason=G22BoundPipe;break;
        }
        identity|=1U<<2;
        auto path=Display13FBMemory::singlePath<OSObject *>(fb);
        if(!path || path->getMetaClass()->getClassSize()<0x3730) {
            verdict=G22IdentityFailed;reason=G22SinglePath;break;
        }
        identity|=1U<<3;x.path=path;
        const auto binding=adlnInspectPathBinding(fb,path,
            adlnPlatform,adlnOutputWiring,true);
        r[15]=uint64_t(static_cast<uint32_t>(binding.status)) |
            (uint64_t(binding.pipe&0xFF)<<16) |
            (uint64_t(binding.ddi&0xFF)<<24) |
            (uint64_t(binding.plane&0xFFFF)<<32) |
            (uint64_t(binding.framebuffer&0xFFFF)<<48);
        if(binding.status!=TGLFBBinding::Status::Complete ||
           binding.pipe!=0 || binding.ddi!=0) {
            verdict=G22IdentityFailed;reason=G22Binding;break;
        }
        identity|=1U<<4;
        if(!dsiGateStrictTarget(fb,path)) {
            verdict=G22IdentityFailed;reason=G22StrictTarget;break;
        }
        identity|=1U<<5;
        const bool mapValid=c.map &&
            c.map->getLength()==0x1000000 &&
            c.map->getVirtualAddress();
        const uintptr_t base=mapValid ?
            c.map->getVirtualAddress() : 0;
        auto read=[&](uint32_t reg) {
            return base ? *reinterpret_cast<volatile uint32_t *>(
                base+reg) : UINT32_MAX;
        };
        const uint32_t queueCount=
            Display13FBMemory::field<uint32_t>(path,0x35F0);
        uint32_t wells=0;
        bool powered=false;
        if(mapValid) {
            wells=read(0x45404);
            powered=Display13FBIRQ::powered(wells,0);
            x.poweredMask=0;
            for(unsigned p=0;p<3;++p)
                if(Display13FBIRQ::powered(wells,p))
                    x.poweredMask|=1U<<p;
            if(powered) {
                g20Snapshot(base,x.t0);
                g21Secondary(base,x.poweredMask,x.secT0);
            }
        }
        x.wells=wells;
        x.surface=x.t0.v[SurfaceIndex];
        x.ipcOriginal=x.t0.v[IPCIndex];
        x.wantedIPC=x.ipcOriginal|(controllerIPC ? 8U : 0U);
        for(unsigned i=0;i<9;++i)
            x.inherited[i]=x.t0.v[snapshotIndex(
                g21WMRegisters[i])];
        // Plane object and setup inputs (adlnWMSetup reads
        // plane+0x100 ctl, +0x10C pending DDB, +0x11C size).
        auto plane=Display13FBMemory::field<OSObject *>(
            path,0x32C8);
        const bool planeObject=plane &&
            plane->getMetaClass()->getClassSize()>=0x1C8 &&
            Display13FBMemory::field<IOService *>(plane,0x68)==fb &&
            Display13FBMemory::field<OSObject *>(plane,0x70)==path;
        if(planeObject)x.plane=plane;
        const uint32_t planeSize=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x11C) : 0;
        const uint32_t width=(planeSize&0x1FFF)+1;
        const uint32_t height=((planeSize>>16)&0x1FFF)+1;
        const uint32_t ctl=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x100) : 0;
        x.planePendingOriginal=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x10C) : 0;
        const auto &alloc=c.dbuf.pipe[0];
        x.trackedRaw=Display13DBUF::hardwareRaw(c.dbuf,0,
            alloc.primary);
        const uint32_t cursorRaw=Display13DBUF::hardwareRaw(
            c.dbuf,0,alloc.cursor);
        const auto range=Display13DBUF::hardwareRange(c.dbuf,0,
            x.trackedRaw);
        const uint32_t allocation=
            Display13DBUF::valid(range) ?
            range.end-range.start : 0;
        const bool allocationOk=powered &&
            x.trackedRaw!=UINT32_MAX &&
            x.trackedRaw==x.t0.v[snapshotIndex(0x7027C)] &&
            cursorRaw!=UINT32_MAX &&
            cursorRaw==x.t0.v[snapshotIndex(0x7017C)] &&
            allocation &&
            !(Display13DBUF::slices(range) &
              ~Display13DBUF::allowed(c.dbuf,0)) &&
            !Display13DBUF::overlap(range,alloc.cursor);
        const bool latencyOk=
            c.latency.status==Display13WM::Status::Complete;
        const uint64_t pixelHz=
            uint64_t(dsiProfile.mode.clockKHz)*1000;
        const uint32_t htotal=dsiProfile.wmHtotal();
        const bool ipcPlan=(x.ipcOriginal&8) || controllerIPC;
        const bool yTiled=((ctl>>10)&7)==4;
        // 62: the WM plan is recomputed at the new allocation
        // 2008 ([40,2048)); adlnWMSetup derives the same plan
        // from the plane pending DDB the org writes.
        x.plan=Display13WM::plan(width,htotal,pixelHz,
            2008,c.latency,ipcPlan,yTiled,height);
        const bool canonicalOk=x.plan.status==
                Display13WM::Status::Complete &&
            x.plan.allocation==2008 &&
            x.plan.normal[0].enable && x.plan.sagv.enable &&
            x.plan.transition.enable && !wm0OnlyByte;
        if(canonicalOk) {
            for(unsigned i=0;i<6;++i)
                x.expected[i]=x.plan.normal[i].encoded();
            x.expected[6]=x.plan.transition.encoded();
            x.expected[7]=x.plan.sagv.encoded();
            x.expected[8]=x.plan.sagvTransition.encoded();
        }
        const uint32_t hwSize=x.t0.v[snapshotIndex(0x70190)];
        const bool planInputsOk=planeObject && powered &&
            Display13WM::supportedRGBControl(ctl) &&
            width==((hwSize&0x1FFF)+1) &&
            height==(((hwSize>>16)&0x1FFF)+1) &&
            yTiled==(((x.t0.v[snapshotIndex(0x70180)]>>10)&7)==4) &&
            display13FBWatermarkHooksReady && c.dbuf.begun &&
            Display13DBUF::stableForWatermarks(c.dbuf,0);
        // Retire zero-write precheck: power() writes slice
        // request registers directly through the map, outside
        // the window/ledger, so retire must be provably
        // write-free before any program write.
        uint32_t unretiredAfter=0;
        for(unsigned p=1;p<3;++p)
            unretiredAfter|=c.dbuf.pipe[p].unretired;
        const uint32_t consumersAfter=
            Display13DBUF::tracked(c.dbuf) |
            (c.dbuf.updating ? unretiredAfter : 0);
        const uint32_t wanted=consumersAfter|unretiredAfter|
            c.dbuf.initialRequests;
        uint32_t sliceRequestBits=0;
        bool retireOk=powered && c.dbuf.begun &&
            (c.dbuf.selected&1U) && !c.dbuf.updating &&
            !c.dbuf.faulted &&
            read(0x4438C)==c.dbuf.mbus &&
            (wells&3)==3;
        for(unsigned i=0;i<4;++i) {
            const uint32_t value=x.t0.v[snapshotIndex(
                Display13DBUF::regs[i])];
            if(value&Display13DBUF::Request)
                sliceRequestBits|=1U<<i;
            const bool enable=(wanted>>i)&1U;
            const bool request=
                (value&Display13DBUF::Request)!=0;
            const bool on=(value&Display13DBUF::On)!=0;
            if(value==UINT32_MAX || on!=enable ||
               (enable && !request) ||
               (!enable && (c.dbuf.owned&(1U<<i))))
                retireOk=false;
        }
        r[67]=uint64_t(wanted)|(uint64_t(consumersAfter)<<8) |
            (uint64_t(unretiredAfter)<<16) |
            (uint64_t(c.dbuf.initialRequests)<<24) |
            (uint64_t(c.dbuf.owned)<<32) |
            (uint64_t(c.dbuf.requested)<<40) |
            (uint64_t(c.dbuf.powered)<<48);
        r[68]=sliceRequestBits;
        // Latch inputs proven read-only since G18/G19; recheck
        // the load-bearing ones so latch cannot fault on a
        // stale assumption.
        auto scaler=Display13FBMemory::field<OSObject *>(
            path,0x32C0);
        const bool scalerOk=scaler &&
            scaler->getMetaClass()->getClassSize()>=0x58;
        bool otherPlanesOff=powered;
        for(unsigned i=0;i<4;++i)
            if(x.secT0.v[i*11]&Display13WM::Enabled)
                otherPlanesOff=false;
        Display13FBClockIO clockIO {c.map};
        const uint64_t nativeHz=mapValid ?
            Display13Clock::read(clockIO,
                display13ClockVariant()).nativeHz() : 0;
        const bool inheritedClockOk=nativeHz &&
            (dsiG15Trace[79]&2ULL) &&
            dsiG15Trace[53]==nativeHz && !underrunsBefore;
        const uint32_t timingReg=c.transcoders.timing(0);
        const uint32_t ht=powered ? read(timingReg) : 0;
        const uint32_t vt=powered ? read(timingReg+0xC) : 0;
        // DSI transcoder conf lives at transcoders.control(0)
        // (0x7B008), not snapshot 0x70008 (normal PIPECONF,
        // correctly 0 on the DSI route; stage61b T0 false-fail).
        const uint32_t pipeConf=powered ?
            read(c.transcoders.control(0)) : 0;
        const bool cursorOff=
            !(x.t0.v[snapshotIndex(0x70080)]&63);
        const bool linetimeOk=
            x.t0.v[snapshotIndex(0x45270)]==
                Display13WM::pipeLineTime(htotal,pixelHz);
        const bool timingOk=
            ((ht>>16)&0x3FFF)+1==1440 &&
            (ht&0x3FFF)+1==width/2 &&
            ((vt>>16)&0x3FFF)+1>=height;
        const bool confOk=
            (pipeConf&0xC0000000U)==0xC0000000U;
        const bool latchInputsOk=powered && scalerOk &&
            cursorOff && otherPlanesOff && inheritedClockOk &&
            linetimeOk && timingOk && confOk;
        const bool secondaryOk=powered &&
            (x.poweredMask&1U) && otherPlanesOff;
        // Writer binding sub-conditions, as G20 stage60b.
        const bool wAccess=c.access!=nullptr;
        const bool wSize=wAccess &&
            static_cast<OSObject *>(c.access)->
                getMetaClass()->getClassSize()>=0x68;
        const bool wLen=wSize &&
            Display13FBMemory::field<uint32_t>(c.access,0x60)==
                0x1000000;
        const bool wSlot=wSize &&
            Display13FBMemory::field<void *>(c.access,0) &&
            Display13FBMemory::field<uintptr_t>(
                Display13FBMemory::field<void *>(c.access,0),0x130)==
                adlnWMWrite32;
        const bool wBound=adlnWriterMappingBound();
        // 62 DBUF T0 additions: every admission condition of
        // wrapAlderLakeNPrimaryDBUF, wrapDisplay13CursorDBUF
        // and adlnWMEnable is prechecked here; any missing bit
        // stops with zero writes. Layout queries are read-only.
        x.inheritedPrimaryRaw=
            x.t0.v[snapshotIndex(0x7027C)];
        x.inheritedCursorRaw=x.t0.v[snapshotIndex(0x7017C)];
        for(unsigned i=0;i<4;++i)
            x.sliceRegs[i]=x.t0.v[snapshotIndex(
                Display13DBUF::regs[i])];
        g22CaptureLayouts(base,powered && mapValid,c.dbuf,x);
        const bool dbufStateOk=c.dbuf.begun &&
            !c.dbuf.faulted && !c.dbuf.updating &&
            c.dbuf.selected==1 &&
            (!c.dbuf.capacity || c.dbuf.capacity==7) &&
            !c.dbuf.joined && !c.dbuf.restorePending &&
            !alloc.pendingRaw && !alloc.pendingCursor &&
            !alloc.heldPrimary.end && !alloc.heldCursor.end &&
            c.dbuf.consumers==3 && !(c.dbuf.unretired&~3U);
        const bool inheritedLayoutOk=powered &&
            alloc.primary.start==0 && alloc.primary.end==2048 &&
            !alloc.cursor.end && allocation==2048 &&
            x.inheritedPrimaryRaw==G22InheritedPrimaryDDBRaw &&
            !x.inheritedCursorRaw &&
            x.trackedRaw==G22InheritedPrimaryDDBRaw &&
            !cursorRaw;
        const bool plannedLayoutOk=
            x.layoutStatus==static_cast<uint32_t>(
                Display13DBUF::Status::Complete) &&
            x.layoutActive &&
            x.layoutPrimaryStart==40 &&
            x.layoutPrimaryEnd==2048 &&
            !x.layoutCursorStart && x.layoutCursorEnd==40 &&
            x.plannedStatus==static_cast<uint32_t>(
                Display13DBUF::Status::Complete) &&
            x.plannedPrimaryStart==40 &&
            x.plannedPrimaryEnd==2048 &&
            !x.plannedCursorStart && x.plannedCursorEnd==40;
        const bool dbufHooksOk=display13FBDBUFHooksReady &&
            display13FBWatermarkHooksReady && c.engineEnabled;
        x.wantedPrimary=c.dbuf.consumers|c.dbuf.unretired|
            Display13DBUF::slices({40,2048});
        x.wantedCursor=c.dbuf.consumers|c.dbuf.unretired|
            Display13DBUF::slices({0,40});
        x.wantedRetire=consumersAfter|unretiredAfter;
        const bool powerOk=retireOk &&
            Display13DBUF::powerWriteFree(x.wantedPrimary,
                c.dbuf.initialRequests,c.dbuf.owned,
                x.sliceRegs) &&
            Display13DBUF::powerWriteFree(x.wantedCursor,
                c.dbuf.initialRequests,c.dbuf.owned,
                x.sliceRegs) &&
            Display13DBUF::powerWriteFree(x.wantedRetire,
                c.dbuf.initialRequests,c.dbuf.owned,
                x.sliceRegs);
        const bool cursorAdmissionOk=planeObject && cursorOff &&
            !Display13FBMemory::field<uint8_t>(fb,0x4A48) &&
            wAccess && wSize && wLen && wSlot && wBound &&
            c.map && c.access && !g20FaultBitmap() &&
            !c.pipe[0].wmProgramming &&
            !c.pipe[0].wmCommitting &&
            !c.pipe[0].destroyingPath &&
            x.t0.v[snapshotIndex(0x70080)]!=UINT32_MAX;
        const bool primaryAdmissionOk=planeObject &&
            orgAlderLakeNPrimaryDBUF &&
            display13FBDBUFHooksReady && c.engineEnabled &&
            !g20FaultBitmap() &&
            !c.pipe[0].wmProgramming &&
            !c.pipe[0].wmCommitting &&
            !c.pipe[0].destroyingPath;
        const bool restorePlanOk=inheritedLayoutOk &&
            WindowListMax>=13 && G22RestoreWriteCount==13;
        auto &in=x.t0in;in={};
        in.identity=true;
        in.powered=powered;
        in.engine=c.engineEnabled;
        in.hooks=display13FBWatermarkHooksReady;
        in.mapValid=mapValid;
        in.writerBound=mapValid && wAccess && wSize && wLen &&
            wSlot && wBound;
        in.armFunctions=adlnWMArmUpdate && adlnWMPrepareTrigger &&
            adlnWMWrite32 && orgDisplay13GMBusWrite;
        in.queueCount=queueCount;
        in.fbByte=Display13FBMemory::field<uint8_t>(fb,0x4A48);
        in.dbufUpdating=c.dbuf.updating!=0;
        in.dbufFaulted=c.dbuf.faulted;
        in.dbufPendingRaw=c.dbuf.pipe[0].pendingRaw;
        in.dsbIdle=powered && dsbIdle(x.t0);
        in.faults=g20FaultBitmap()!=0;
        in.wmPending=c.pipe[0].wmPending!=0;
        in.wmBusy=c.pipe[0].wmProgramming ||
            c.pipe[0].wmCommitting || c.pipe[0].destroyingPath;
        const bool sNotMax=x.surface!=UINT32_MAX;
        const bool sAligned=!(x.surface&4095);
        const bool sLiveEq=
            x.t0.v[snapshotIndex(0x701AC)]==x.surface;
        in.surfaceValid=powered && sNotMax && sAligned && sLiveEq;
        in.planeEnabled=powered &&
            (x.t0.v[snapshotIndex(0x70180)]&
             Display13WM::Enabled)!=0;
        in.wm0Enabled=(x.inherited[0]&
            Display13WM::Enabled)!=0;
        in.sagvEnabled=(x.inherited[7]&
            Display13WM::Enabled)!=0;
        in.markerDisabled=!(x.inherited[5]&
            Display13WM::Enabled);
        uint32_t mask=t0Mask(in);
        if(planInputsOk)mask|=G21T0PlanInputs;
        if(retireOk)mask|=G21T0RetireZeroWrite;
        if(secondaryOk)mask|=G21T0Secondary;
        if(planeObject)mask|=G21T0PlaneObject;
        if(latencyOk)mask|=G21T0Latency;
        if(allocationOk)mask|=G21T0Allocation;
        if(canonicalOk)mask|=G21T0Canonical;
        if(latchInputsOk)mask|=G21T0LatchInputs;
        if(dbufStateOk)mask|=G22T0DBUFState;
        if(inheritedLayoutOk)mask|=G22T0InheritedLayout;
        if(plannedLayoutOk)mask|=G22T0PlannedLayout;
        if(dbufHooksOk)mask|=G22T0DBUFHooks;
        if(powerOk)mask|=G22T0PowerZeroWrite;
        if(cursorAdmissionOk)mask|=G22T0CursorAdmission;
        if(primaryAdmissionOk)mask|=G22T0PrimaryAdmission;
        if(restorePlanOk)mask|=G22T0RestorePlan;
        t0MaskSeen=mask;
        r[2]=mask;
        uint32_t firstMissing=UINT32_MAX;
        for(unsigned i=0;i<32;++i)
            if(!(mask&(1U<<i))) {firstMissing=i;break;}
        r[3]=firstMissing;
        r[8]=uint64_t(queueCount) |
            (uint64_t(in.fbByte)<<32) |
            (uint64_t(controllerIPC)<<40) |
            (uint64_t(wm0OnlyByte)<<48);
        r[9]=uint64_t(x.surface) |
            (uint64_t(x.ipcOriginal)<<32);
        r[10]=uint64_t(wells)|(uint64_t(x.poweredMask)<<32);
        r[13]=g20FaultBitmap();
        r[26]=uint64_t(static_cast<uint32_t>(x.plan.status)) |
            (uint64_t(width)<<32);
        r[27]=uint64_t(height)|(uint64_t(htotal)<<32);
        r[28]=pixelHz;
        r[29]=uint64_t(2008)|(uint64_t(ctl)<<32);
        r[80]=uint64_t(x.inheritedPrimaryRaw) |
            (uint64_t(x.inheritedCursorRaw)<<32);
        r[81]=uint64_t(G22PrimaryDDBRaw) |
            (uint64_t(G22CursorDDBRaw)<<32);
        r[87]=g22DbufStateWord(c.dbuf);
        r[91]=uint64_t(x.layoutStatus) |
            (uint64_t(x.layoutActive)<<8) |
            (uint64_t(x.layoutPrimaryStart)<<16) |
            (uint64_t(x.layoutPrimaryEnd)<<32) |
            (uint64_t(x.layoutCursorStart)<<48);
        r[92]=uint64_t(x.plannedStatus) |
            (uint64_t(x.plannedPrimaryStart)<<16) |
            (uint64_t(x.plannedPrimaryEnd)<<32) |
            (uint64_t(x.plannedCursorStart)<<48);
        r[93]=uint64_t(x.wantedPrimary&0xFF) |
            (uint64_t(x.wantedCursor&0xFF)<<8) |
            (uint64_t(x.wantedRetire&0xFF)<<16) |
            (uint64_t(c.dbuf.initialRequests&0xFF)<<24) |
            (uint64_t(c.dbuf.owned&0xFF)<<32) |
            (uint64_t(c.dbuf.requested&0xFF)<<40) |
            (uint64_t(c.dbuf.powered&0xFF)<<48);
        r[94]=uint64_t(display13FBDBUFHooksReady) |
            (uint64_t(display13FBWatermarkHooksReady)<<8) |
            (uint64_t(c.engineEnabled)<<16) |
            (uint64_t(c.dbuf.restorePending&0xFF)<<24) |
            (uint64_t(orgAlderLakeNPrimaryDBUF!=0)<<32);
        r[95]=uint64_t(allocation)|(uint64_t(ctl)<<32);
        r[69]=uint64_t(x.planePendingOriginal) |
            (uint64_t(x.trackedRaw)<<32);
        r[70]=c.pipe[0].wmPending;
        r[73]=uint64_t(mapValid)|(uint64_t(wAccess)<<1) |
            (uint64_t(wSize)<<2)|(uint64_t(wLen)<<3) |
            (uint64_t(wSlot)<<4)|(uint64_t(wBound)<<5) |
            (uint64_t(powered)<<8)|(uint64_t(sNotMax)<<9) |
            (uint64_t(sAligned)<<10)|(uint64_t(sLiveEq)<<11) |
            (uint64_t(in.planeEnabled)<<12) |
            (uint64_t(planeObject)<<16) |
            (uint64_t(canonicalOk)<<17) |
            (uint64_t(retireOk)<<18) |
            (uint64_t(secondaryOk)<<19) |
            (uint64_t(latencyOk)<<20) |
            (uint64_t(allocationOk)<<21) |
            (uint64_t(latchInputsOk)<<22) |
            (uint64_t(scalerOk)<<23) |
            (uint64_t(inheritedClockOk)<<24) |
            (uint64_t(otherPlanesOff)<<25) |
            (uint64_t(cursorOff)<<26) |
            (uint64_t(linetimeOk)<<27) |
            (uint64_t(timingOk)<<28) |
            (uint64_t(confOk)<<29) |
            (uint64_t(dbufStateOk)<<32) |
            (uint64_t(inheritedLayoutOk)<<33) |
            (uint64_t(plannedLayoutOk)<<34) |
            (uint64_t(dbufHooksOk)<<35) |
            (uint64_t(powerOk)<<36) |
            (uint64_t(cursorAdmissionOk)<<37) |
            (uint64_t(primaryAdmissionOk)<<38) |
            (uint64_t(restorePlanOk)<<39);
        g21Pack9(&r[16],x.inherited);
        g21Pack9(&r[21],x.expected);
        g20PackSnapshot(&r[G22SnapshotBase],x.t0);
        g21PackSecondary(&r[G22SecondaryBase],x.secT0);
        t0Ok=mask==G22T0RequiredMask;
        if(!t0Ok) {verdict=G22T0Failed;reason=G22T0;}
    } while(false);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    ++t0Attempts;
    if(attempt<4)r[74]|=uint64_t(t0MaskSeen)<<(16*attempt);
    const uint32_t missing=G22T0RequiredMask&~t0MaskSeen;
    if(t0Ok || verdict==G22IdentityFailed || !missing ||
       (missing&~(T0TransientMask|G22T0DBUFState)))break;
    IOSleep(20);
    }
    r[75]=t0Attempts;
    if(!t0Ok) {fb->release();finish();return;}
    const uintptr_t base=c.map->getVirtualAddress();
    auto read=[&](uint32_t reg) {
        return *reinterpret_cast<volatile uint32_t *>(base+reg);
    };
    // Save CPU state. Unlike 61b the plane pending DDB is
    // NOT prefilled: the donor org writes the new raw there
    // (wrapAlderLakeNPrimaryDBUF verifies it), and
    // adlnWMSetup then derives allocation 2008 from it.
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    x.savedPlan=c.pipe[0].wm[0];
    x.savedProgram=c.pipe[0].wmProgram[0];
    x.savedLatch=c.pipe[0].wmLatch;
    x.savedDbuf=c.dbuf;
    x.savedWatermarkClockHz=c.pipe[0].watermarkClockHz;
    x.savedWmPending=c.pipe[0].wmPending;
    x.savedWmSurface=c.pipe[0].wmSurface[0];
    x.savedWm0Only=c.pipe[0].wm0Only[0];
    x.savedCursorPlan=c.pipe[0].wm[1];
    x.savedCursorProgram=c.pipe[0].wmProgram[1];
    x.savedWmSurface1=c.pipe[0].wmSurface[1];
    x.savedWm0Only1=c.pipe[0].wm0Only[1];
    for(unsigned i=0;i<18;++i)
        x.planeWMFields[i]=Display13FBMemory::field<uint32_t>(
            x.plane,0x15C+4*i);
    const uint32_t queueBeforeProgram=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    // Program window: exact allowed list (DDB primary, DDB
    // cursor, IPC if needed, WM 9, trigger = 13 expected),
    // DBUF permits x2 + program/arm permits.
    unsigned count=0;
    x.list[count++]={0x7027C,G22PrimaryDDBRaw};
    x.list[count++]={0x7017C,G22CursorDDBRaw};
    if(x.ipcOriginal!=x.wantedIPC)
        x.list[count++]={0x45004,x.wantedIPC};
    for(unsigned i=0;i<9;++i)
        x.list[count++]={g21WMRegisters[i],x.expected[i]};
    x.list[count++]={0x7019C,x.surface};
    const unsigned programCount=count;
    g21WindowReset(x.list,count,x.surface,false);
    x.ledgerBefore[0]=__atomic_load_n(&g20Ledger.count[0],
        __ATOMIC_RELAXED);
    x.ledgerBefore[1]=__atomic_load_n(&g20Ledger.count[1],
        __ATOMIC_RELAXED);
    g20Window.programPermitIssued=1;
    __atomic_store_n(&g20Window.programPermit,1U,
        __ATOMIC_RELAXED);
    g20Window.dbufPlane=
        reinterpret_cast<uintptr_t>(x.plane);
    g20Window.dbufPermitIssued=2;
    __atomic_store_n(&g20Window.dbufPermitPrimary,1U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitCursor,1U,
        __ATOMIC_RELAXED);
    if(g20Window.armPermitIssuedTotal<3) {
        ++g20Window.armPermitIssuedTotal;
        g20Window.armPermitIssued=1;
        __atomic_store_n(&g20Window.armPermit,1U,
            __ATOMIC_RELAXED);
    }
    programAttempted=true;
    __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
    // DBUF relayout first, WM reprogram immediately after:
    // the intermediate state (new DDB + old WM allocation
    // 2048) is never armed or frame-waited. A failed step
    // stops the sequence; restore below runs once if any
    // write landed. The org may sleep waiting for vblank
    // (wait=false still bounds it); durations are receipted.
    {
        auto nowUs=[]() {
            uint64_t ticks=0,ns=0;
            clock_get_uptime(&ticks);
            absolutetime_to_nanoseconds(ticks,&ns);
            return ns/1000;
        };
        const uint64_t t0=nowUs();
        wrapAlderLakeNPrimaryDBUF(x.plane,40,2047,false);
        x.primaryDurationUs=
            static_cast<uint32_t>(nowUs()-t0);
        IORecursiveLockLock(mutex);
        IOLockLock(c.lock);
        r[82]=uint64_t(read(0x7027C)) |
            (uint64_t(read(0x7017C))<<32);
        x.planePendingAfterPrimary=
            Display13FBMemory::field<uint32_t>(x.plane,0x10C);
        x.primaryStepOk=!c.dbuf.faulted && !c.dbuf.updating &&
            !g20FaultBitmap() &&
            read(0x7027C)==G22PrimaryDDBRaw &&
            read(0x7017C)==x.inheritedCursorRaw &&
            x.planePendingAfterPrimary==G22PrimaryDDBRaw &&
            c.dbuf.pipe[0].primary.start==40 &&
            c.dbuf.pipe[0].primary.end==2048 &&
            !c.dbuf.pipe[0].cursor.end;
        IOLockUnlock(c.lock);
        IORecursiveLockUnlock(mutex);
        if(x.primaryStepOk) {
            const uint64_t t1=nowUs();
            wrapDisplay13CursorDBUF(x.plane);
            x.cursorDurationUs=
                static_cast<uint32_t>(nowUs()-t1);
            IORecursiveLockLock(mutex);
            IOLockLock(c.lock);
            r[83]=uint64_t(read(0x7027C)) |
                (uint64_t(read(0x7017C))<<32);
            x.planePendingAfterCursor=
                Display13FBMemory::field<uint32_t>(
                    x.plane,0x10C);
            x.cursorStepOk=!c.dbuf.faulted &&
                !c.dbuf.updating && !g20FaultBitmap() &&
                read(0x7027C)==G22PrimaryDDBRaw &&
                read(0x7017C)==G22CursorDDBRaw &&
                c.dbuf.pipe[0].primary.start==40 &&
                c.dbuf.pipe[0].primary.end==2048 &&
                !c.dbuf.pipe[0].cursor.start &&
                c.dbuf.pipe[0].cursor.end==40;
            IOLockUnlock(c.lock);
            IORecursiveLockUnlock(mutex);
        }
        r[86]=uint64_t(x.primaryDurationUs) |
            (uint64_t(x.cursorDurationUs)<<32);
        r[90]=uint64_t(x.planePendingAfterPrimary) |
            (uint64_t(x.planePendingAfterCursor)<<32);
    }
    if(x.primaryStepOk && x.cursorStepOk)
        adlnWMEnable(x.plane,true,false);
    __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
    __atomic_store_n(&g20Window.armPermit,0U,__ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.programPermit,0U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitPrimary,0U,
        __ATOMIC_RELAXED);
    __atomic_store_n(&g20Window.dbufPermitCursor,0U,
        __ATOMIC_RELAXED);
    for(unsigned s=0;s<2;++s)
        x.ledgerDelta[s]=__atomic_load_n(&g20Ledger.count[s],
            __ATOMIC_RELAXED)-x.ledgerBefore[s];
    r[77]=programCount;
    const bool programPcodeTruncated=g20Window.pcodeStage!=0;
    g21WindowReceipt(r,43,G22WindowBase,32);
    r[55]=uint64_t(x.ledgerDelta[0])|(x.ledgerDelta[1]<<32);
    r[79]=uint64_t(g20Window.dbufPermitIssued) |
        (uint64_t(g20Window.dbufPermitConsumed)<<8) |
        (uint64_t(g20Window.dbufPrimaryConsumed)<<16) |
        (uint64_t(g20Window.dbufCursorConsumed)<<24) |
        (uint64_t(g20Window.permitRejectMask)<<32);
    r[57]=uint64_t(g20Window.programPermitIssued) |
        (uint64_t(g20Window.programPermitConsumed)<<8) |
        (uint64_t(g20Window.armPermitIssued)<<16) |
        (uint64_t(g20Window.armPermitConsumed)<<24) |
        (uint64_t(g20Window.permitRejectMask)<<32);
    // After-program state and snapshots.
    uint32_t queueAfterProgram=UINT32_MAX,wmPendingAfter=0;
    uint32_t faultAfterProgram=0;
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    x.program=c.pipe[0].wmProgram[0];
    x.latch=c.pipe[0].wmLatch;
    wmPendingAfter=c.pipe[0].wmPending;
    faultAfterProgram=g20FaultBitmap();
    r[71]=c.pipe[0].watermarkClockHz;
    queueAfterProgram=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    g20Snapshot(base,x.prog);
    g21Secondary(base,x.poweredMask,x.secProg);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    r[30]=uint64_t(static_cast<uint32_t>(x.program.status)) |
        (uint64_t(x.program.writes)<<8) |
        (uint64_t(x.program.readbacks)<<16) |
        (uint64_t(queueAfterProgram==0)<<24) |
        (uint64_t(queueAfterProgram)<<32);
    r[31]=uint64_t(x.program.lastReg) |
        (uint64_t(x.program.expected)<<32);
    r[32]=uint64_t(x.program.observed) |
        (uint64_t(x.surface)<<32);
    r[33]=uint64_t(static_cast<uint32_t>(x.latch.status)) |
        (uint64_t(static_cast<uint32_t>(x.latch.check))<<8) |
        (uint64_t(x.latch.clockDonorFits)<<16) |
        (uint64_t(x.latch.clockInherited)<<24) |
        (uint64_t(x.latch.clockFitsPass)<<32);
    r[34]=uint64_t(x.latch.frameBefore) |
        (uint64_t(x.latch.frameAfter)<<32);
    r[35]=uint64_t(x.latch.waitUs)|(uint64_t(x.latch.budgetUs)<<32);
    r[36]=uint64_t(x.latch.lastReg)|(uint64_t(x.latch.expected)<<32);
    r[37]=uint64_t(x.latch.observed) |
        (uint64_t(x.latch.pipeControl)<<32);
    r[38]=uint64_t(x.latch.planeControl) |
        (uint64_t(x.latch.cursorControl)<<32);
    r[39]=x.latch.clockHz;
    r[59]=uint64_t(queueBeforeProgram) |
        (uint64_t(queueAfterProgram)<<32);
    r[13]|=uint64_t(faultAfterProgram)<<32;
    r[70]|=(uint64_t(wmPendingAfter)<<8);
    g20PackSnapshot(&r[G22SnapshotBase+27],x.prog);
    g21PackSecondary(&r[G22SecondaryBase+42],x.secProg);
    const uint64_t progDiff=diffMask(x.t0,x.prog);
    secondaryDiffMask(x.secT0,x.secProg,x.secDiff);
    r[61]=progDiff;r[63]=x.secDiff[0];r[64]=x.secDiff[1];
    r[84]=uint64_t(x.prog.v[snapshotIndex(0x7027C)]) |
        (uint64_t(x.prog.v[snapshotIndex(0x7017C)])<<32);
    {
        IOLockLock(c.lock);
        r[88]=g22DbufStateWord(c.dbuf);
        IOLockUnlock(c.lock);
    }
    uint64_t allowedDiff=(1ULL<<IPCIndex) |
        (1ULL<<snapshotIndex(0x7027C)) |
        (1ULL<<snapshotIndex(0x7017C));
    for(unsigned i=0;i<9;++i)
        allowedDiff|=1ULL<<snapshotIndex(g21WMRegisters[i]);
    const bool programOk=x.primaryStepOk && x.cursorStepOk &&
        g20Window.dbufPrimaryConsumed==1 &&
        g20Window.dbufCursorConsumed==1 &&
        x.prog.v[snapshotIndex(0x7027C)]==G22PrimaryDDBRaw &&
        x.prog.v[snapshotIndex(0x7017C)]==G22CursorDDBRaw &&
        x.program.status==Display13WM::Status::Complete &&
        x.program.writes==9 && x.program.readbacks==9 &&
        x.latch.status==Display13WM::Status::Complete &&
        x.latch.clockFitsPass && x.latch.clockInherited &&
        !queueAfterProgram &&
        g20Window.allowedSeen==programCount &&
        !g20Window.blocked && !programPcodeTruncated &&
        x.ledgerDelta[0]+x.ledgerDelta[1]==programCount &&
        g20Window.programPermitConsumed==1 &&
        g20Window.armPermitConsumed==1 &&
        !(progDiff&~allowedDiff) &&
        !x.secDiff[0] && !x.secDiff[1] &&
        !wmPendingAfter && !faultAfterProgram;
    // Observation window: canonical WM live at the inherited
    // clock. Underrun growth revokes the inheritance premise.
    bool observeOk=false,observeRan=false;
    if(programOk) {
        observeRan=true;
        const uint32_t frameStart=read(0x70040);
        const uint32_t iirStart=read(0x44408);
        const uint64_t underStart=g20Underruns();
        uint64_t vblankStart=UINT64_MAX;
        if(display13FBIRQ.lock) {
            const auto saved=IOSimpleLockLockDisableInterrupt(
                display13FBIRQ.lock);
            vblankStart=display13FBIRQ.state.vblanks[0];
            IOSimpleLockUnlockEnableInterrupt(
                display13FBIRQ.lock,saved);
        }
        uint64_t startTicks=0,startNs=0;
        clock_get_uptime(&startTicks);
        absolutetime_to_nanoseconds(startTicks,&startNs);
        uint32_t waitUs=0;
        while(waitUs<1100000) {
            IOSleep(10);
            uint64_t nowTicks=0,nowNs=0;
            clock_get_uptime(&nowTicks);
            absolutetime_to_nanoseconds(nowTicks,&nowNs);
            waitUs=static_cast<uint32_t>((nowNs-startNs)/1000);
        }
        const uint32_t frameEnd=read(0x70040);
        const uint32_t iirEnd=read(0x44408);
        const uint64_t underEnd=g20Underruns();
        uint64_t vblankEnd=UINT64_MAX;
        if(display13FBIRQ.lock) {
            const auto saved=IOSimpleLockLockDisableInterrupt(
                display13FBIRQ.lock);
            vblankEnd=display13FBIRQ.state.vblanks[0];
            IOSimpleLockUnlockEnableInterrupt(
                display13FBIRQ.lock,saved);
        }
        const uint32_t frameDelta=
            frameAdvance(frameStart,frameEnd);
        const uint64_t underDelta=
            underStart==UINT64_MAX || underEnd==UINT64_MAX ?
            UINT64_MAX : underEnd-underStart;
        r[40]=uint64_t(frameDelta) |
            ((underDelta>UINT32_MAX ? uint64_t(UINT32_MAX) :
              underDelta)<<32);
        r[41]=uint64_t(waitUs)|(uint64_t(iirStart)<<32);
        r[42]=uint64_t(iirEnd)|(uint64_t(frameEnd)<<32);
        r[78]=vblankStart==UINT64_MAX ||
                vblankEnd==UINT64_MAX ?
            UINT64_MAX : vblankEnd-vblankStart;
        observeOk=!underDelta && frameDelta>=30 &&
            !(iirEnd&UnderrunMask&~iirStart);
    }
    // Restore once if any program write may have landed.
    bool restoreOk=false;
    const bool writesLanded=g20Window.allowedSeen ||
        x.program.writes || x.prog.v[IPCIndex]!=x.ipcOriginal ||
        x.prog.v[snapshotIndex(0x7027C)]!=
            x.inheritedPrimaryRaw ||
        x.prog.v[snapshotIndex(0x7017C)]!=
            x.inheritedCursorRaw;
    if(writesLanded) {
        restoreAttempted=true;
        uint32_t queueBeforeRestore=UINT32_MAX;
        IORecursiveLockLock(mutex);
        IOLockLock(c.lock);
        queueBeforeRestore=
            Display13FBMemory::field<uint32_t>(x.path,0x35F0);
        IOLockUnlock(c.lock);
        IORecursiveLockUnlock(mutex);
        r[60]=queueBeforeRestore;
        if(!queueBeforeRestore) {
            unsigned rcount=0;
            x.list[rcount++]={0x7017C,x.inheritedCursorRaw};
            x.list[rcount++]={0x7027C,x.inheritedPrimaryRaw};
            for(unsigned i=0;i<9;++i)
                x.list[rcount++]={g21WMRegisters[i],
                    x.inherited[i]};
            x.list[rcount++]={0x45004,x.ipcOriginal};
            x.list[rcount++]={0x7019C,x.surface};
            g21WindowReset(x.list,rcount,x.surface,true);
            x.ledgerBefore[0]=__atomic_load_n(
                &g20Ledger.count[0],__ATOMIC_RELAXED);
            x.ledgerBefore[1]=__atomic_load_n(
                &g20Ledger.count[1],__ATOMIC_RELAXED);
            __atomic_store_n(&g20Window.active,1U,
                __ATOMIC_RELEASE);
            uint32_t readbackMask=0;
            IORecursiveLockLock(mutex);
            IOLockLock(c.lock);
            // Direct DDB restore, cursor cleared first then
            // primary, one burst with WM/IPC and no arm or
            // frame wait between (g22RestoreRegister order):
            // no intermediate overlapping layout is latched.
            reinterpret_cast<void (*)(void *,uint64_t,
                uint32_t)>(adlnWMWrite32)(c.access,0x7017C,
                x.inheritedCursorRaw);
            if(read(0x7017C)==x.inheritedCursorRaw)
                readbackMask|=1U<<0;
            reinterpret_cast<void (*)(void *,uint64_t,
                uint32_t)>(adlnWMWrite32)(c.access,0x7027C,
                x.inheritedPrimaryRaw);
            if(read(0x7027C)==x.inheritedPrimaryRaw)
                readbackMask|=1U<<1;
            for(unsigned i=0;i<9;++i) {
                reinterpret_cast<void (*)(void *,uint64_t,
                    uint32_t)>(adlnWMWrite32)(c.access,
                    g21WMRegisters[i],x.inherited[i]);
                if(read(g21WMRegisters[i])==x.inherited[i])
                    readbackMask|=1U<<(2+i);
            }
            reinterpret_cast<void (*)(void *,uint64_t,uint32_t)>(
                adlnWMWrite32)(c.access,0x45004,x.ipcOriginal);
            if(read(0x45004)==x.ipcOriginal)
                readbackMask|=1U<<11;
            IOLockUnlock(c.lock);
            // Queue the trigger under the FB mutex (owner
            // released), verify the packet, then arm.
            reinterpret_cast<void (*)(void *,uint32_t,uint32_t,
                uint32_t)>(adlnWMPrepareTrigger)(
                    x.path,0x7019C,x.surface,0x13);
            const bool queued=
                Display13FBMemory::field<uint32_t>(
                    x.path,0x35F0)==1 &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F0)==0x7019C &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F4)==x.surface &&
                Display13FBMemory::field<uint32_t>(
                    x.path,0x32F8)==0x13;
            IORecursiveLockUnlock(mutex);
            if(queued && g20Window.armPermitIssuedTotal<3) {
                ++g20Window.armPermitIssuedTotal;
                g20Window.armPermitIssued=1;
                __atomic_store_n(&g20Window.armPermit,1U,
                    __ATOMIC_RELAXED);
            }
            if(queued)
                reinterpret_cast<void (*)(void *)>(
                    adlnWMArmUpdate)(fb);
            __atomic_store_n(&g20Window.active,0U,
                __ATOMIC_RELEASE);
            __atomic_store_n(&g20Window.armPermit,0U,
                __ATOMIC_RELAXED);
            for(unsigned s=0;s<2;++s)
                x.ledgerDelta[s]=__atomic_load_n(
                    &g20Ledger.count[s],__ATOMIC_RELAXED)-
                    x.ledgerBefore[s];
            const bool restorePcodeTruncated=
                g20Window.pcodeStage!=0;
            g21WindowReceipt(r,49,G22WindowBase+64,32);
            r[56]=uint64_t(x.ledgerDelta[0]) |
                (x.ledgerDelta[1]<<32);
            r[58]=uint64_t(g20Window.armPermitIssued)<<16 |
                (uint64_t(g20Window.armPermitConsumed)<<24) |
                (uint64_t(g20Window.permitRejectMask)<<32);
            r[76]=readbackMask;
            r[77]=uint64_t(programCount) |
                (uint64_t(rcount)<<32);
            // Wait queue drain + frame advance >=2, bounded.
            bool drained=false,timeout=false;
            uint32_t frameT1=0,frameT2=0,waitUs=0;
            uint64_t startTicks=0,startNs=0;
            clock_get_uptime(&startTicks);
            absolutetime_to_nanoseconds(startTicks,&startNs);
            for(;;) {
                const uint32_t queue=
                    Display13FBMemory::field<uint32_t>(
                        x.path,0x35F0);
                const uint32_t frame=read(0x70040);
                if(!queue && !drained) {
                    drained=true;frameT1=frame;
                }
                if(drained && frameAdvance(frameT1,frame)>=2) {
                    frameT2=frame;break;
                }
                uint64_t nowTicks=0,nowNs=0;
                clock_get_uptime(&nowTicks);
                absolutetime_to_nanoseconds(nowTicks,&nowNs);
                waitUs=static_cast<uint32_t>(
                    (nowNs-startNs)/1000);
                if(waitUs>=WaitBudgetUs) {
                    timeout=true;frameT2=frame;break;
                }
                IOSleep(1);
            }
            uint32_t queueAfterRestore=UINT32_MAX;
            IORecursiveLockLock(mutex);
            IOLockLock(c.lock);
            g20Snapshot(base,x.rest);
            g21Secondary(base,x.poweredMask,x.secRest);
            queueAfterRestore=
                Display13FBMemory::field<uint32_t>(
                    x.path,0x35F0);
            IOLockUnlock(c.lock);
            IORecursiveLockUnlock(mutex);
            r[60]|=uint64_t(queueAfterRestore)<<32;
            g20PackSnapshot(&r[G22SnapshotBase+54],x.rest);
            g21PackSecondary(&r[G22SecondaryBase+84],x.secRest);
            const uint64_t restDiff=diffMask(x.t0,x.rest);
            secondaryDiffMask(x.secT0,x.secRest,x.secDiff);
            r[62]=restDiff;
            r[65]=x.secDiff[0];r[66]=x.secDiff[1];
            r[85]=uint64_t(x.rest.v[snapshotIndex(0x7027C)]) |
                (uint64_t(x.rest.v[snapshotIndex(0x7017C)])<<32);
            {
                IOLockLock(c.lock);
                r[89]=g22DbufStateWord(c.dbuf);
                IOLockUnlock(c.lock);
            }
            uint32_t sliceAfter=0;
            for(unsigned i=0;i<4;++i)
                if(x.rest.v[snapshotIndex(
                        Display13DBUF::regs[i])] &
                    Display13DBUF::Request)
                    sliceAfter|=1U<<i;
            r[68]|=uint64_t(sliceAfter)<<32;
            restoreOk=queued && drained && !timeout &&
                !queueAfterRestore &&
                frameAdvance(frameT1,frameT2)>=2 &&
                readbackMask==0xFFF &&
                g20Window.allowedSeen==rcount &&
                !g20Window.blocked &&
                !restorePcodeTruncated &&
                x.ledgerDelta[0]+x.ledgerDelta[1]==rcount &&
                g20Window.armPermitConsumed==1 &&
                !restDiff && !x.secDiff[0] && !x.secDiff[1] &&
                dsbIdle(x.rest) &&
                !(underrunBits(x.rest)&~underrunBits(x.t0));
        }
    } else {
        // No write landed (permit/gate refused before any
        // program write): hardware still holds inherited
        // state; snapshot it as the restore evidence.
        IORecursiveLockLock(mutex);
        IOLockLock(c.lock);
        g20Snapshot(base,x.rest);
        g21Secondary(base,x.poweredMask,x.secRest);
        IOLockUnlock(c.lock);
        IORecursiveLockUnlock(mutex);
        g20PackSnapshot(&r[G22SnapshotBase+54],x.rest);
        g21PackSecondary(&r[G22SecondaryBase+84],x.secRest);
        const uint64_t restDiff=diffMask(x.t0,x.rest);
        secondaryDiffMask(x.secT0,x.secRest,x.secDiff);
        r[62]=restDiff;r[65]=x.secDiff[0];r[66]=x.secDiff[1];
        restoreOk=!restDiff && !x.secDiff[0] &&
            !x.secDiff[1];
    }
    // Restore CPU state the owner path touched. A latched
    // watermarkFaulted from this experiment stays (veto
    // poisons it next anyway); everything else returns to
    // its pre-experiment value.
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    *reinterpret_cast<uint32_t *>(
        reinterpret_cast<uint8_t *>(x.plane)+0x10C)=
        x.planePendingOriginal;
    for(unsigned i=0;i<18;++i)
        *reinterpret_cast<uint32_t *>(
            reinterpret_cast<uint8_t *>(x.plane)+0x15C+4*i)=
            x.planeWMFields[i];
    c.pipe[0].wm[0]=x.savedPlan;
    c.pipe[0].wmProgram[0]=x.savedProgram;
    c.pipe[0].wmLatch=x.savedLatch;
    c.pipe[0].watermarkClockHz=x.savedWatermarkClockHz;
    c.pipe[0].wmPending=x.savedWmPending;
    c.pipe[0].wmSurface[0]=x.savedWmSurface;
    c.pipe[0].wm0Only[0]=x.savedWm0Only;
    c.pipe[0].wm[1]=x.savedCursorPlan;
    c.pipe[0].wmProgram[1]=x.savedCursorProgram;
    c.pipe[0].wmSurface[1]=x.savedWmSurface1;
    c.pipe[0].wm0Only[1]=x.savedWm0Only1;
    c.dbuf=x.savedDbuf;
    r[70]|=(uint64_t(c.pipe[0].wmPending)<<16) |
        (uint64_t(c.pipe[0].wmProgramming)<<24) |
        (uint64_t(c.pipe[0].wmCommitting)<<32);
    r[72]=c.pipe[0].watermarkClockHz;
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    if(programOk && observeOk && restoreOk) {
        verdict=G22Complete;reason=G22None;
    } else if(!programOk) {
        verdict=restoreOk ? G22ProgramFailedRestored :
            G22ProgramFailedRestoreFailed;
        reason=!x.primaryStepOk || !x.cursorStepOk ? G22DBUF :
            x.program.status!=
                Display13WM::Status::Complete ? G22Program :
            x.latch.status!=Display13WM::Status::Complete ?
                G22Latch : G22Window;
    } else if(observeRan && !observeOk) {
        verdict=restoreOk ? G22ObserveFailedRestored :
            G22ObserveFailedRestoreFailed;
        reason=G22Observe;
    } else {
        verdict=G22RestoreFailed;reason=G22Restore;
    }
    fb->release();
    finish();
}

// G23b/stage63a2 fork-owned backing allocate/pattern/discard.
// Runs once, pre-veto, after the G16-G19 capture and before
// the veto poisons state, replacing the G22 program this
// round. Stage63a proved the donor allocscanmem owner does
// not exist pre-veto (registration blocked by the veto mask
// and, independently, providerSame=0), so this rung uses the
// owner-independent auxiliary/SysMem mechanism instead: an
// IOBufferMemoryDescriptor installed as GGTT PTEs into a
// segment of the fixed SysMem slot-1 window, registered in
// the fork GGTT allocation table before the first PTE write
// (the SysMem allocator and shared-reservation publication
// consult the table, so a segment held across stage 64
// cannot collide with donor allocation), pattern-filled and
// read back, then discarded to the scratch page,
// unregistered, and recyclability verified. No surface
// switch (63b), no publication, zero display MMIO: both
// phases run inside empty-list interception windows, ledger
// deltas must stay zero, and the full primary + secondary
// snapshot diff against T0 must be identical. Read-only
// collection (provider identity, register/veto sequence,
// writer source, transaction counts) rides in receipt words
// [432..511]; register/veto words overlay at flush time.
// LevelCap, veto, Accepted and CDCLK untouched; any failure
// stops, discard runs at most once if a segment is held, and
// the veto proceeds exactly as before.
struct G23OwnBacking {
    IOBufferMemoryDescriptor *buffer {};
    uint64_t *pages {};
    uint32_t generation {},pteWritten {},pteVerified {};
    uint32_t firstBadPage {UINT32_MAX},mismatches {};
    uint64_t checksum {},firstPhysical {},lastPhysical {};
    bool registered {},patternVerified {},mustRetain {};
};
struct G23Context {
    IOService *fb;
    OSObject *path;
    OSObject *plane;
    IORecursiveLock *mutex;
    uint32_t surface {},ipcOriginal {};
    uint32_t wells {},poweredMask {};
    uint32_t inheritedPrimaryRaw {},inheritedCursorRaw {};
    uint32_t planePending {},trackedRaw {};
    Display13WM::Writeback::Snapshot t0,alloc,disc;
    Display13WM::Writeback::Snapshot sw,swRest;
    Display13WM::Writeback::SecondarySnapshot secT0,secAlloc,
        secDisc;
    // Phase scratch in member storage, not on the boot stack
    // (CI boot_stack_limits: frame budget 2048 bytes).
    Display13WM::Writeback::AllowedWrite list[
        Display13WM::Writeback::WindowListMax] {};
    uint64_t ledgerBefore[2] {},ledgerDelta[2] {};
    uint64_t secDiff[2] {};
    uint64_t segmentBase {},windowBase {},windowBytes {};
    uint64_t fixedPoolEnd {},scratchPTE {};
    uint32_t nativePrefix {},plannedPrefix {};
    uint32_t tileMode {},fbIndex {};
    XELP::DSI::OwnBacking::Geometry geometry;
    G23OwnBacking own;
    uint32_t discardWritten {},discardVerified {};
    uint32_t activeAfterAlloc {};
};
static_assert(sizeof(G23Context)<=640*sizeof(uint64_t),
    "G23 context exceeds member storage");

// Allocate + PTE-install + pattern. Caller holds the FB
// mutex; c.lock is taken only for table registration, never
// across descriptor allocation or PTE writes (the segment is
// not scanned out and no consumer points at it).
static bool g23OwnAlloc(IOService *controller,
                        G23Context &x) {
    auto &o=x.own;
    auto &c=display13FBPower;
    const uint64_t bytes=x.geometry.bytes;
    IOLockLock(c.lock);
    o.generation=dsiOwnGGTTTable.registerSegment(
        x.segmentBase,bytes,0x6332);
    o.registered=o.generation!=0;
    x.activeAfterAlloc=dsiOwnGGTTTable.activeCount();
    IOLockUnlock(c.lock);
    if(!o.registered)return false;
    o.buffer=IOBufferMemoryDescriptor::withOptions(
        kIODirectionInOut|kIOMemoryMapperNone,bytes,4096);
    o.pages=static_cast<uint64_t *>(
        IOMalloc(size_t(x.geometry.pages)*sizeof(uint64_t)));
    if(!o.buffer || !o.pages || !o.buffer->getBytesNoCopy() ||
       o.buffer->getLength()!=bytes)return false;
    // Preflight every physical page before the first PTE.
    for(uint32_t i=0;i<x.geometry.pages;++i) {
        IOByteCount span=0;
        const auto physical=o.buffer->getPhysicalSegment(
            uint64_t(i)*4096,&span,kIOMemoryMapperNone);
        if(!Display13FBGTT::physicalRange(physical,span,4096)) {
            o.firstBadPage=i;return false;
        }
        o.pages[i]=physical;
    }
    o.firstPhysical=o.pages[0];
    o.lastPhysical=o.pages[x.geometry.pages-1];
    // Pattern fill + flush + readback (as stage63a initialize).
    const auto address=reinterpret_cast<uintptr_t>(
        o.buffer->getBytesNoCopy());
    auto words=reinterpret_cast<volatile uint64_t *>(address);
    const uint64_t count=bytes/8;
    for(uint64_t i=0;i<count;++i)
        words[i]=XELP::DSI::NativeBacking::patternWord(i*8);
    for(uint64_t offset=0;offset<bytes;offset+=64)
        asm volatile("clflush (%0)"::
            "r"(address+offset):"memory");
    asm volatile("mfence":::"memory");
    uint64_t checksum=0;uint32_t mismatches=0;
    for(uint64_t i=0;i<count;++i) {
        const uint64_t value=words[i];
        checksum+=value;
        if(value!=XELP::DSI::NativeBacking::patternWord(i*8) &&
           mismatches<UINT32_MAX)++mismatches;
    }
    o.checksum=checksum;o.mismatches=mismatches;
    o.patternVerified=!mismatches &&
        checksum==XELP::DSI::NativeBacking::
            patternChecksum(bytes);
    if(!o.patternVerified)return false;
    // Install PTEs through the fork GTT map (auxiliary/SysMem
    // mechanism); each write is read back. A possibly
    // delivered PTE pins the backing until discard proves
    // every entry targets the scratch page.
    Display13FBGTTIO io {display13FBGTT.map};
    for(uint32_t i=0;i<x.geometry.pages;++i) {
        const auto reg=static_cast<uint32_t>(
            0x800000+((x.segmentBase+uint64_t(i)*4096)>>9));
        const auto expected=Display13FBGTT::pte(o.pages[i],0);
        o.mustRetain=true;
        io.writePTE(reg,expected);++o.pteWritten;
        if(io.readPTE(reg)!=expected) {
            o.firstBadPage=i;return false;
        }
        ++o.pteVerified;
    }
    (void)controller;
    return o.pteVerified==x.geometry.pages;
}

// Discard: every PTE back to the scratch page (verified),
// then unregister and prove the segment recyclable. The
// buffer is released only after scratch proof; on failure it
// stays pinned and the table entry stays active.
static bool g23OwnDiscard(G23Context &x,uint64_t *r) {
    auto &o=x.own;
    auto &c=display13FBPower;
    if(!o.registered)return false;
    Display13FBGTTIO io {display13FBGTT.map};
    bool scratchOk=true;
    if(o.mustRetain) {
        for(uint32_t i=0;i<x.geometry.pages;++i) {
            const auto reg=static_cast<uint32_t>(0x800000+
                ((x.segmentBase+uint64_t(i)*4096)>>9));
            io.writePTE(reg,x.scratchPTE);
            ++x.discardWritten;
            if(io.readPTE(reg)!=x.scratchPTE) {
                scratchOk=false;break;
            }
            ++x.discardVerified;
        }
        scratchOk=scratchOk &&
            x.discardVerified==x.geometry.pages;
    }
    bool unregistered=false,canRegister=false,tableEmpty=false;
    if(scratchOk) {
        IOLockLock(c.lock);
        unregistered=dsiOwnGGTTTable.unregisterSegment(
            o.generation,x.segmentBase,x.geometry.bytes);
        canRegister=unregistered &&
            dsiOwnGGTTTable.canRegister(x.segmentBase,
                x.geometry.bytes);
        tableEmpty=dsiOwnGGTTTable.activeCount()==0;
        IOLockUnlock(c.lock);
    }
    r[460]=uint64_t(unregistered) |
        (uint64_t(canRegister)<<1) |
        (uint64_t(tableEmpty)<<2) |
        (uint64_t(scratchOk)<<3);
    if(scratchOk && unregistered) {
        o.registered=false;o.mustRetain=false;
        OSSafeReleaseNULL(o.buffer);
        if(o.pages) {
            IOFree(o.pages,
                size_t(x.geometry.pages)*sizeof(uint64_t));
            o.pages=nullptr;
        }
        return canRegister;
    }
    return false;
}

__attribute__((noinline)) void XE::dsiGateG23Backing(
        IOService *that) {
    using namespace XELP::DSI::Gate;
    using namespace Display13WM::Writeback;
    if(!dsiGateDual() || dsiGateEffectiveLevel()!=2)return;
    if(__atomic_exchange_n(&dsiG23Done,1U,__ATOMIC_ACQ_REL))return;
    auto &c=display13FBPower;
    uint64_t *r=dsiG23Receipt;
    for(unsigned i=0;i<G23Words;++i)r[i]=0;
    r[0]=G23Version;r[3]=UINT32_MAX;
    r[469]=g23CollectNextSeq();
    __atomic_store_n(&g20Window.backingPermit,0U,
        __ATOMIC_RELAXED);
    uint32_t verdict=G23NotRun,reason=G23None;
    uint32_t identity=0;
    bool allocAttempted=false,discardAttempted=false;
    auto &x=*reinterpret_cast<G23Context *>(dsiG23Context);
    for(unsigned i=0;i<640;++i)dsiG23Context[i]=0;
    const uint64_t underrunsBefore=g20Underruns();
    r[11]=underrunsBefore;
    r[4]=__atomic_load_n(&g20Ledger.count[0],__ATOMIC_RELAXED);
    r[5]=__atomic_load_n(&g20Ledger.count[1],__ATOMIC_RELAXED);
    auto nowUs=[]() {
        uint64_t ticks=0,ns=0;
        clock_get_uptime(&ticks);
        absolutetime_to_nanoseconds(ticks,&ns);
        return ns/1000;
    };
    const uint64_t totalStart=nowUs();
    auto finish=[&]() {
        r[1]=uint64_t(verdict)|(uint64_t(reason)<<8) |
            (uint64_t(dsiGateEffectiveLevel())<<16) |
            (uint64_t(dsiGateLevel)<<24) |
            (uint64_t(allocAttempted)<<32) |
            (uint64_t(discardAttempted)<<40);
        r[3]|=uint64_t(identity)<<32;
        r[6]=__atomic_load_n(&g20Ledger.count[0],
            __ATOMIC_RELAXED);
        r[7]=__atomic_load_n(&g20Ledger.count[1],
            __ATOMIC_RELAXED);
        r[12]=g20Underruns();
        r[42]=underrunsBefore==UINT64_MAX ||
                r[12]==UINT64_MAX ? UINT64_MAX :
            r[12]-underrunsBefore;
        r[85]=nowUs()-totalStart;
        if(c.lock) {
            IOLockLock(c.lock);
            r[14]=g20FaultBitmap();
            r[72]=c.pipe[0].watermarkClockHz;
            IOLockUnlock(c.lock);
        }
        __atomic_store_n(&dsiG23Valid,1U,__ATOMIC_RELEASE);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    };
    if(!that || that!=c.controller ||
       that->getMetaClass()->getClassSize()<0x1C20) {
        verdict=G23IdentityFailed;reason=G23Controller;
        finish();return;
    }
    identity|=1U<<0;
    auto fb=__atomic_load_n(&c.pipe[0].memoryFramebuffer,
        __ATOMIC_ACQUIRE);
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90) {
        verdict=G23IdentityFailed;reason=G23Framebuffer;
        finish();return;
    }
    identity|=1U<<1;
    fb->retain();
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);
    if(!mutex || !c.lock) {
        verdict=G23IdentityFailed;reason=G23LockObject;
        fb->release();finish();return;
    }
    x.fb=fb;x.mutex=mutex;
    const uint32_t controllerIPC=
        Display13FBMemory::field<uint8_t>(that,0x1B4C);
    const uint32_t wm0OnlyByte=
        Display13FBMemory::field<uint8_t>(that,0x1B0B);
    bool t0Ok=false;
    uint32_t t0MaskSeen=0;
    unsigned t0Attempts=0;
    for(unsigned attempt=0;attempt<5;++attempt) {
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    do {
        if(Display13FBMemory::boundPipe(c.pipe,fb)!=0) {
            verdict=G23IdentityFailed;reason=G23BoundPipe;break;
        }
        identity|=1U<<2;
        auto path=Display13FBMemory::singlePath<OSObject *>(fb);
        if(!path || path->getMetaClass()->getClassSize()<0x3730) {
            verdict=G23IdentityFailed;reason=G23SinglePath;break;
        }
        identity|=1U<<3;x.path=path;
        const auto binding=adlnInspectPathBinding(fb,path,
            adlnPlatform,adlnOutputWiring,true);
        r[15]=uint64_t(static_cast<uint32_t>(binding.status)) |
            (uint64_t(binding.pipe&0xFF)<<16) |
            (uint64_t(binding.ddi&0xFF)<<24) |
            (uint64_t(binding.plane&0xFFFF)<<32) |
            (uint64_t(binding.framebuffer&0xFFFF)<<48);
        if(binding.status!=TGLFBBinding::Status::Complete ||
           binding.pipe!=0 || binding.ddi!=0) {
            verdict=G23IdentityFailed;reason=G23Binding;break;
        }
        identity|=1U<<4;
        if(!dsiGateStrictTarget(fb,path)) {
            verdict=G23IdentityFailed;reason=G23StrictTarget;break;
        }
        identity|=1U<<5;
        const bool mapValid=c.map &&
            c.map->getLength()==0x1000000 &&
            c.map->getVirtualAddress();
        const uintptr_t base=mapValid ?
            c.map->getVirtualAddress() : 0;
        auto read=[&](uint32_t reg) {
            return base ? *reinterpret_cast<volatile uint32_t *>(
                base+reg) : UINT32_MAX;
        };
        const uint32_t queueCount=
            Display13FBMemory::field<uint32_t>(path,0x35F0);
        uint32_t wells=0;
        bool powered=false;
        if(mapValid) {
            wells=read(0x45404);
            powered=Display13FBIRQ::powered(wells,0);
            x.poweredMask=0;
            for(unsigned p=0;p<3;++p)
                if(Display13FBIRQ::powered(wells,p))
                    x.poweredMask|=1U<<p;
            if(powered) {
                g20Snapshot(base,x.t0);
                g21Secondary(base,x.poweredMask,x.secT0);
            }
        }
        x.wells=wells;
        x.surface=x.t0.v[SurfaceIndex];
        x.ipcOriginal=x.t0.v[IPCIndex];
        x.inheritedPrimaryRaw=x.t0.v[snapshotIndex(0x7027C)];
        x.inheritedCursorRaw=x.t0.v[snapshotIndex(0x7017C)];
        auto plane=Display13FBMemory::field<OSObject *>(
            path,0x32C8);
        const bool planeObject=plane &&
            plane->getMetaClass()->getClassSize()>=0x1C8 &&
            Display13FBMemory::field<IOService *>(plane,0x68)==fb &&
            Display13FBMemory::field<OSObject *>(plane,0x70)==path;
        if(planeObject)x.plane=plane;
        x.planePending=planeObject ?
            Display13FBMemory::field<uint32_t>(plane,0x10C) : 0;
        const auto &alloc=c.dbuf.pipe[0];
        x.trackedRaw=Display13DBUF::hardwareRaw(c.dbuf,0,
            alloc.primary);
        const uint32_t cursorRaw=Display13DBUF::hardwareRaw(
            c.dbuf,0,alloc.cursor);
        // Fork-owned backing admission. The donor owner is
        // collected as evidence only; nothing below requires
        // it (it cannot exist pre-veto).
        auto owner=reinterpret_cast<IOService *>(
            display13FBExpectedOwner(that));
        const uint32_t donorTileMode=owner ?
            Display13FBMemory::field<uint32_t>(owner,0x1470) : 0;
        const uint32_t donorReserve=owner ?
            Display13FBMemory::field<uint32_t>(owner,0x13C0) : 0;
        x.tileMode=3;
        x.fbIndex=Display13FBMemory::field<uint32_t>(fb,0x1DC);
        x.geometry=dsiProfile.valid() ?
            XELP::DSI::OwnBacking::geometry(
                dsiProfile.mode.width,dsiProfile.mode.height,3) :
            XELP::DSI::OwnBacking::Geometry {};
        const bool requestOk=x.geometry.valid;
        const uint64_t expectedBytes=x.geometry.bytes;
        const bool geometryOk=requestOk &&
            x.geometry.columns==80 && x.geometry.rows==50 &&
            x.geometry.pitch==10240 &&
            expectedBytes==16384000 &&
            x.geometry.pages==4000;
        const auto layout=Display13FBMemory::poolLayout(that,
            that->getMetaClass()->getClassSize(),0x10000000);
        const auto plan=Display13FBMemory::sharedReservation(
            layout,0x10000000,adlnFixedSysMemEnabled);
        x.windowBase=layout.valid ? layout.slots[1].base : 0;
        x.windowBytes=layout.valid ? layout.slots[1].bytes : 0;
        x.fixedPoolEnd=layout.valid ? layout.fixedPoolEnd : 0;
        x.nativePrefix=layout.valid ? layout.nativePrefix : 0;
        x.plannedPrefix=plan.valid ? plan.reservedPrefix : 0;
        x.segmentBase=x.windowBase;
        const bool segmentOk=layout.valid && plan.valid &&
            adlnFixedSysMemEnabled &&
            XELP::DSI::OwnBacking::segmentAdmissible(
                x.segmentBase,expectedBytes,x.windowBase,
                x.windowBytes,x.fixedPoolEnd,0x10000000) &&
            dsiOwnGGTTTable.canRegister(x.segmentBase,
                expectedBytes);
        const bool reserveOk=segmentOk &&
            x.segmentBase+expectedBytes<=x.plannedPrefix;
        const auto pool=Display13FBMemory::pool(that);
        const auto slot1=layout.valid ? layout.slots[1] :
            Display13FBMemory::Pool {};
        const bool sysMemOk=adlnSysMemOwner(that,pool);
        const bool slotOk=
            Display13FBMemory::allocatedSlot(that,fb)==0;
        const bool inspectOk=
            display13FBInspectMemory(fb,true,0,false).status==
                Display13FBMemory::Status::Complete;
        const bool slot1Empty=layout.valid &&
            Display13FBSysMem::window(layout,1) &&
            !slot1.state && !slot1.descriptor &&
            !adlnSysMemClaim(that,1) &&
            !display13FBSysMem.slot[1].buffer;
        const bool poolOk=pool.state==1 && !pool.descriptor &&
            pool.bytes && !(pool.bytes&4095) && slot1Empty;
        // Scratch page for discard (same source as SysMem
        // remove): descriptor at controller+0xCB8, physical
        // at +0xCC8, raw CPU pointer at +0xCC0.
        auto scratch=OSDynamicCast(IOBufferMemoryDescriptor,
            Display13FBMemory::field<OSObject *>(that,0xCB8));
        uint64_t scratchPTE=0;
        bool scratchOk=scratch && scratch->getLength()>=4096 &&
            reinterpret_cast<uintptr_t>(
                scratch->getBytesNoCopy())==
                Display13FBMemory::field<uintptr_t>(that,0xCC0);
        if(scratchOk) {
            IOByteCount span=0;
            const auto physical=scratch->getPhysicalSegment(
                0,&span,kIOMemoryMapperNone);
            scratchPTE=Display13FBGTT::pte(physical,0);
            scratchOk=span>=4096 &&
                physical==Display13FBMemory::field<uint64_t>(
                    that,0xCC8) &&
                Display13FBSysMem::scratch(scratchPTE);
        }
        x.scratchPTE=scratchOk ? scratchPTE : 0;
        const bool gttOk=display13FBGTTHooksReady &&
            display13FBGTT.controller==that &&
            display13FBGTT.initialized &&
            !display13FBGTT.faulted &&
            !display13FBSysMem.faulted && display13FBGTT.map &&
            display13FBGTT.map->getLength()==0x1000000 &&
            display13FBGTT.map->getVirtualAddress();
        const bool pendingEmpty=
            !__atomic_load_n(&dsiPendingBacking.framebuffer,
                __ATOMIC_ACQUIRE) &&
            !dsiPendingBacking.armed &&
            !dsiPendingBacking.allocating &&
            !dsiPendingBacking.freeing &&
            dsiOwnGGTTTable.activeCount()==0;
        const bool dbufStateOk=c.dbuf.begun &&
            !c.dbuf.faulted && !c.dbuf.updating &&
            c.dbuf.selected==1;
        const bool inheritedLayoutOk=powered &&
            alloc.primary.start==0 && alloc.primary.end==2048 &&
            !alloc.cursor.end &&
            x.inheritedPrimaryRaw==x.trackedRaw &&
            !x.inheritedCursorRaw && !cursorRaw;
        const bool wAccess=c.access!=nullptr;
        const bool wSize=wAccess &&
            static_cast<OSObject *>(c.access)->
                getMetaClass()->getClassSize()>=0x68;
        const bool wLen=wSize &&
            Display13FBMemory::field<uint32_t>(c.access,0x60)==
                0x1000000;
        const bool wSlot=wSize &&
            Display13FBMemory::field<void *>(c.access,0) &&
            Display13FBMemory::field<uintptr_t>(
                Display13FBMemory::field<void *>(c.access,0),
                0x130)==adlnWMWrite32;
        const bool writerBound=mapValid && wAccess && wSize &&
            wLen && wSlot && adlnWriterMappingBound();
        const bool surfaceLive=powered &&
            x.surface!=UINT32_MAX && !(x.surface&4095) &&
            x.t0.v[snapshotIndex(0x701AC)]==x.surface &&
            (x.t0.v[snapshotIndex(0x70180)]&
             Display13WM::Enabled)!=0;
        // Writer admission: no foreign writer. Writers equal
        // to this thread's own nesting (experiment entered
        // from inside a transaction body) are admitted and
        // recorded as such; a foreign/leaked writer fails.
        const uint32_t writersTotal=c.dsiNativeWriters;
        const uint32_t ownDepth=dsiWriterOwnDepthLocked();
        const auto writerCase=
            XELP::DSI::OwnBacking::writerCase(writersTotal,
                ownDepth);
        const bool writersOk=
            XELP::DSI::OwnBacking::writerAdmitted(
                writersTotal,ownDepth);
        uint32_t mask=0;
        if(identity==0x3F)mask|=G23T0Identity;
        if(powered)mask|=G23T0Powered;
        if(mapValid)mask|=G23T0MapValid;
        if(!queueCount)mask|=G23T0QueueEmpty;
        if(!g20FaultBitmap())mask|=G23T0NoFaults;
        if(surfaceLive)mask|=G23T0SurfaceLive;
        if(gttOk && scratchOk)mask|=G23T0BackingHooks;
        if(requestOk)mask|=G23T0ProfileRequest;
        if(geometryOk)mask|=G23T0TileMode3;
        if(segmentOk)mask|=G23T0OwnerBinding;
        if(reserveOk)mask|=G23T0Reserve;
        if(sysMemOk)mask|=G23T0SysMemOwner;
        if(slotOk)mask|=G23T0AllocatedSlot0;
        if(inspectOk)mask|=G23T0InspectMemory;
        if(pendingEmpty)mask|=G23T0PendingEmpty;
        if(writersOk)mask|=G23T0NativeWritersZero;
        if(dsiResourcesReady)mask|=G23T0ResourcesReady;
        if(!dsiStopAttempted)mask|=G23T0StopNotAttempted;
        if(dsiModeTarget(fb))mask|=G23T0ModeTarget;
        if(dbufStateOk)mask|=G23T0DBUFState;
        if(inheritedLayoutOk)mask|=G23T0InheritedLayout;
        if(planeObject)mask|=G23T0PlaneObject;
        if(writerBound)mask|=G23T0WriterBound;
        if(!Display13FBMemory::field<uintptr_t>(fb,0x4348))
            mask|=G23T0FBBackingNull;
        if(poolOk)mask|=G23T0PoolState;
        if(scratchOk && segmentOk)
            mask|=G23T0DiscardAdmission;
        if(geometryOk)mask|=G23T0RequestGeometry;
        if(dsiCacheHooksReady)mask|=G23T0CacheHooks;
        if(c.engineEnabled)mask|=G23T0EngineEnabled;
        if(powered && dsbIdle(x.t0))mask|=G23T0DSBIdle;
        if(!underrunsBefore)mask|=G23T0UnderrunsZero;
        if(!__atomic_load_n(&g20Window.active,
                __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&g20Window.backingPermit,
                __ATOMIC_RELAXED))
            mask|=G23T0WindowReady;
        t0MaskSeen=mask;
        r[2]=mask;
        uint32_t firstMissing=UINT32_MAX;
        for(unsigned i=0;i<32;++i)
            if(!(mask&(1U<<i))) {firstMissing=i;break;}
        r[3]=firstMissing;
        r[8]=uint64_t(queueCount) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                fb,0x4A48))<<32) |
            (uint64_t(controllerIPC)<<40) |
            (uint64_t(wm0OnlyByte)<<48);
        r[9]=uint64_t(x.surface) |
            (uint64_t(x.ipcOriginal)<<32);
        r[10]=uint64_t(wells)|(uint64_t(x.poweredMask)<<32);
        r[13]=g20FaultBitmap();
        r[16]=uint64_t(x.geometry.columns) |
            (uint64_t(x.geometry.rows)<<32);
        r[17]=uint64_t(1);
        r[18]=x.segmentBase;
        r[19]=uint64_t(x.fbIndex)|(uint64_t(x.tileMode)<<32);
        r[20]=expectedBytes;
        r[31]=XELP::DSI::NativeBacking::PatternBase;
        r[36]=uint64_t(gttOk) |
            (uint64_t(scratchOk)<<1) |
            (uint64_t(segmentOk)<<2) |
            (uint64_t(reserveOk)<<3) |
            (uint64_t(sysMemOk)<<4) |
            (uint64_t(slotOk)<<5) |
            (uint64_t(inspectOk)<<6) |
            (uint64_t(poolOk)<<7) |
            (uint64_t(slot1Empty)<<8) |
            (uint64_t(owner!=nullptr)<<9);
        r[68]=uint64_t(slot1.state) |
            (uint64_t(slot1.descriptor!=0)<<8) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                that,0xDF4))<<16) |
            (uint64_t(Display13FBMemory::field<uint8_t>(
                that,0xDF5))<<24) |
            (uint64_t(Display13FBMemory::field<uint32_t>(
                that,0xDF0))<<32);
        r[69]=uint64_t(x.planePending) |
            (uint64_t(x.trackedRaw)<<32);
        r[70]=c.pipe[0].wmPending;
        r[73]=uint64_t(mapValid)|(uint64_t(wAccess)<<1) |
            (uint64_t(wSize)<<2)|(uint64_t(wLen)<<3) |
            (uint64_t(wSlot)<<4) |
            (uint64_t(adlnWriterMappingBound())<<5) |
            (uint64_t(powered)<<8) |
            (uint64_t(surfaceLive)<<9) |
            (uint64_t(planeObject)<<10) |
            (uint64_t(segmentOk)<<11) |
            (uint64_t(reserveOk)<<12) |
            (uint64_t(sysMemOk)<<13) |
            (uint64_t(slotOk)<<14) |
            (uint64_t(inspectOk)<<15) |
            (uint64_t(pendingEmpty)<<16) |
            (uint64_t(dbufStateOk)<<17) |
            (uint64_t(inheritedLayoutOk)<<18) |
            (uint64_t(poolOk)<<19) |
            (uint64_t(geometryOk)<<20) |
            (uint64_t(requestOk)<<21);
        r[80]=uint64_t(x.inheritedPrimaryRaw) |
            (uint64_t(x.inheritedCursorRaw)<<32);
        r[83]=uint64_t(x.geometry.pages) |
            (uint64_t(x.geometry.pitch)<<32);
        r[84]=uint64_t(!Display13FBMemory::field<uintptr_t>(
                fb,0x4348)) |
            (uint64_t(Display13FBMemory::allocatedSlot(
                that,fb)&0xFF)<<8) |
            (uint64_t(pool.state&0xFF)<<16);
        r[87]=g22DbufStateWord(c.dbuf);
        r[90]=uint64_t(donorReserve) |
            (uint64_t(donorTileMode)<<32);
        r[91]=uint64_t(owner!=nullptr);
        r[92]=uint64_t(sysMemOk) |
            (uint64_t(poolOk)<<1) | (uint64_t(slotOk)<<2);
        r[93]=uint64_t(gttOk) |
            (uint64_t(display13FBWatermarkHooksReady)<<8) |
            (uint64_t(c.engineEnabled)<<16) |
            (uint64_t(scratchOk)<<24) |
            (uint64_t(adlnFixedSysMemEnabled)<<32);
        r[94]=uint64_t(dsiResourcesReady) |
            (uint64_t(dsiStopAttempted)<<8) |
            (uint64_t(writersTotal&0xFF)<<16) |
            (uint64_t(dsiModeTarget(fb))<<24) |
            (uint64_t(dsiModeCoherent(fb))<<32);
        r[95]=uint64_t(2048) |
            (uint64_t(x.t0.v[snapshotIndex(0x70180)])<<32);
        // Collection: writer source + transaction counts.
        const auto &wt=dsiWriterTrack;
        r[444]=uint64_t(writersTotal&0xFF) |
            (uint64_t(ownDepth&0xFF)<<8) |
            (uint64_t((writersTotal>ownDepth ?
                writersTotal-ownDepth : 0)&0xFF)<<16) |
            (uint64_t(wt.active[0]&0xFF)<<24) |
            (uint64_t(wt.active[1]&0xFF)<<32) |
            (uint64_t(wt.active[2]&0xFF)<<40) |
            (uint64_t(wt.active[3]&0xFF)<<48);
        r[445]=uint64_t(wt.entered[0]) |
            (uint64_t(wt.entered[1])<<16) |
            (uint64_t(wt.entered[2])<<32) |
            (uint64_t(wt.entered[3])<<48);
        r[446]=uint64_t(wt.exited[0]) |
            (uint64_t(wt.exited[1])<<16) |
            (uint64_t(wt.exited[2])<<32) |
            (uint64_t(wt.exited[3])<<48);
        r[447]=__atomic_load_n(&dsiGateCounters[8],
            __ATOMIC_RELAXED);
        r[448]=__atomic_load_n(&dsiGateCounters[9],
            __ATOMIC_RELAXED);
        r[449]=uint64_t(static_cast<uint32_t>(writerCase)) |
            (uint64_t(wt.lastKind&0xFF)<<8) |
            (uint64_t(ownDepth!=0)<<16);
        r[450]=wt.lastCaller;
        r[451]=x.segmentBase;
        r[452]=expectedBytes |
            (uint64_t(x.geometry.pages)<<32);
        r[453]=x.windowBase;
        r[454]=x.windowBytes|(x.fixedPoolEnd<<32);
        r[455]=uint64_t(x.nativePrefix) |
            (uint64_t(x.plannedPrefix)<<32);
        r[461]=x.scratchPTE;
        r[464]=XELP::DSI::NativeBacking::patternChecksum(
            expectedBytes);
        r[465]=uint64_t(owner!=nullptr) |
            (uint64_t(donorTileMode&0xFF)<<8) |
            (uint64_t(donorReserve)<<32);
        r[466]=uint64_t(slot1.state) |
            (uint64_t(slot1.base)<<32);
        r[467]=uint64_t(sysMemOk) |
            (uint64_t(adlnFixedSysMemEnabled)<<8) |
            (uint64_t(adlnSysMemClaim(that,1)!=nullptr)<<16);
        g20PackSnapshot(&r[G23SnapshotBase],x.t0);
        g21PackSecondary(&r[G23SecondaryBase],x.secT0);
        t0Ok=mask==G23T0RequiredMask;
        if(!t0Ok) {verdict=G23T0Failed;reason=G23T0;}
    } while(false);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    ++t0Attempts;
    if(attempt<4)r[74]|=uint64_t(t0MaskSeen)<<(16*attempt);
    const uint32_t missing=G23T0RequiredMask&~t0MaskSeen;
    const uint32_t transient=G23T0QueueEmpty|G23T0NoFaults|
        G23T0PendingEmpty|G23T0NativeWritersZero|
        G23T0DBUFState|G23T0WindowReady;
    if(t0Ok || verdict==G23IdentityFailed || !missing ||
       (missing&~transient))break;
    IOSleep(20);
    }
    r[75]=t0Attempts;
    if(!t0Ok) {fb->release();finish();return;}
    const uintptr_t base=c.map->getVirtualAddress();
    // Alloc window: empty allowed list. The FB mutex is held
    // across alloc+discard; c.lock is never held across
    // descriptor allocation or PTE installation.
    IORecursiveLockLock(mutex);
    const uint32_t queueBefore=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    g21WindowReset(x.list,0,x.surface,false);
    x.ledgerBefore[0]=__atomic_load_n(&g20Ledger.count[0],
        __ATOMIC_RELAXED);
    x.ledgerBefore[1]=__atomic_load_n(&g20Ledger.count[1],
        __ATOMIC_RELAXED);
    g20Window.backingFb=reinterpret_cast<uintptr_t>(fb);
    g20Window.backingPermitIssued=1;
    g20Window.backingPermitConsumed=1;
    allocAttempted=true;
    __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
    const uint64_t allocStart=nowUs();
    const bool prepared=g23OwnAlloc(that,x);
    const uint64_t allocDuration=nowUs()-allocStart;
    __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
    for(unsigned s=0;s<2;++s)
        x.ledgerDelta[s]=__atomic_load_n(&g20Ledger.count[s],
            __ATOMIC_RELAXED)-x.ledgerBefore[s];
    r[32]=allocDuration;
    r[55]=uint64_t(x.ledgerDelta[0])|(x.ledgerDelta[1]<<32);
    r[57]=uint64_t(g20Window.backingPermitIssued) |
        (uint64_t(g20Window.backingPermitConsumed)<<8) |
        (uint64_t(g20Window.permitRejectMask)<<32);
    r[79]=r[57];
    const bool allocPcodeTruncated=g20Window.pcodeStage!=0;
    g21WindowReceipt(r,43,G23WindowBase,32);
    const bool allocWindowOk=!g20Window.allowedSeen &&
        !g20Window.blocked && !allocPcodeTruncated &&
        !x.ledgerDelta[0] && !x.ledgerDelta[1];
    // After-alloc state and snapshots.
    auto &o=x.own;
    const bool pending=o.registered;
    uint32_t queueAfterAlloc=UINT32_MAX;
    IOLockLock(c.lock);
    queueAfterAlloc=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    r[13]|=uint64_t(g20FaultBitmap())<<32;
    r[71]=c.pipe[0].watermarkClockHz;
    r[88]=g22DbufStateWord(c.dbuf);
    g20Snapshot(base,x.alloc);
    g21Secondary(base,x.poweredMask,x.secAlloc);
    IOLockUnlock(c.lock);
    r[59]=uint64_t(queueBefore) |
        (uint64_t(queueAfterAlloc)<<32);
    r[81]=uint64_t(x.alloc.v[snapshotIndex(0x7027C)]) |
        (uint64_t(x.alloc.v[snapshotIndex(0x7017C)])<<32);
    r[40]=uint64_t(x.t0.frame) |
        (uint64_t(x.alloc.frame)<<32);
    if(pending) {
        r[21]=uint64_t(1)|(uint64_t(1)<<32);
        r[22]=uint64_t(x.geometry.pitch)<<32;
        r[23]=x.segmentBase;
        r[24]=x.geometry.bytes |
            (uint64_t(x.geometry.columns)<<32);
        r[25]=uint64_t(prepared ? 1 : 0) |
            (uint64_t(o.pteVerified)<<32);
        r[26]=x.geometry.bytes;
        r[27]=x.segmentBase;
        r[28]=uint64_t(x.geometry.pitch)|(uint64_t(1)<<32);
        r[29]=o.checksum;
        r[30]=o.mismatches;
        r[34]=prepared ? 0 : 1;
        r[37]=uint64_t(o.registered) |
            (uint64_t(o.patternVerified)<<1) |
            (uint64_t(o.pteVerified==x.geometry.pages)<<2) |
            (uint64_t(o.mustRetain)<<3);
        r[38]=o.buffer ? o.buffer->getLength() : 0;
        r[39]=r[38];
        r[456]=uint64_t(o.generation) |
            (uint64_t(x.activeAfterAlloc)<<32);
        r[457]=uint64_t(o.pteWritten) |
            (uint64_t(o.pteVerified)<<32);
        r[458]=uint64_t(o.firstBadPage);
        r[462]=o.firstPhysical;
        r[463]=o.lastPhysical;
    }
    const uint64_t allocDiff=diffMask(x.t0,x.alloc);
    secondaryDiffMask(x.secT0,x.secAlloc,x.secDiff);
    r[61]=allocDiff;r[63]=x.secDiff[0];r[64]=x.secDiff[1];
    r[35]=uint64_t(prepared ? 6 : 5) |
        (uint64_t(pending)<<8) |
        (uint64_t(o.patternVerified)<<16) |
        (uint64_t(o.patternVerified)<<48);
    const bool allocOk=prepared && pending &&
        o.patternVerified && allocWindowOk && !allocDiff &&
        !x.secDiff[0] && !x.secDiff[1] && !queueAfterAlloc;
    // Stage63b switch: SURF to the own segment, observe two
    // frames, switch back to the GOP surface. Direct fork
    // MMIO (counted below); empty-list window + ledger prove
    // no donor write rides along. WM/DDB/geometry unchanged
    // (allocation still [0,2048)), so SURF is the only
    // variable. Restore runs once even if observe fails.
    bool switchAttempted=false,switchOk=false,switchRestored=false;
    if(allocOk) {
        switchAttempted=true;
        const uint32_t segSurf=uint32_t(x.segmentBase);
        auto surfReg=reinterpret_cast<volatile uint32_t *>(
            base+0x7019C);
        auto liveReg=reinterpret_cast<volatile uint32_t *>(
            base+0x701AC);
        auto frameReg=reinterpret_cast<volatile uint32_t *>(
            base+0x70040);
        g21WindowReset(x.list,0,x.surface,false);
        x.ledgerBefore[0]=__atomic_load_n(&g20Ledger.count[0],
            __ATOMIC_RELAXED);
        x.ledgerBefore[1]=__atomic_load_n(&g20Ledger.count[1],
            __ATOMIC_RELAXED);
        __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
        const uint32_t frameBefore=*frameReg;
        const uint64_t swStart=nowUs();
        *surfReg=segSurf;
        const uint32_t surfRead=*surfReg;
        uint32_t frameSw=frameBefore;
        for(unsigned i=0;i<100;++i) {
            frameSw=*frameReg;
            if(frameAdvance(frameBefore,frameSw)>=2)break;
            IOSleep(1);
        }
        const uint32_t liveSw=*liveReg;
        const uint64_t swDur=nowUs()-swStart;
        const uint64_t underSw=g20Underruns();
        IOLockLock(c.lock);
        g20Snapshot(base,x.sw);
        IOLockUnlock(c.lock);
        const uint64_t restStart=nowUs();
        *surfReg=x.surface;
        const uint32_t surfRest=*surfReg;
        uint32_t frameRest=frameSw;
        for(unsigned i=0;i<100;++i) {
            frameRest=*frameReg;
            if(frameAdvance(frameSw,frameRest)>=2)break;
            IOSleep(1);
        }
        const uint32_t liveRest=*liveReg;
        const uint64_t restDur=nowUs()-restStart;
        const uint64_t underRest=g20Underruns();
        __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
        IOLockLock(c.lock);
        g20Snapshot(base,x.swRest);
        IOLockUnlock(c.lock);
        for(unsigned s=0;s<2;++s)
            x.ledgerDelta[s]=__atomic_load_n(
                &g20Ledger.count[s],__ATOMIC_RELAXED)-
                x.ledgerBefore[s];
        const uint64_t swDiff=diffMask(x.t0,x.sw);
        const uint64_t restDiff=diffMask(x.t0,x.swRest);
        const uint64_t expectDiff=
            (1ULL<<snapshotIndex(0x7019C)) |
            (1ULL<<snapshotIndex(0x701AC));
        const uint32_t swDelta=frameAdvance(frameBefore,frameSw);
        const uint32_t restDelta=frameAdvance(frameSw,frameRest);
        switchOk=surfRead==segSurf && liveSw==segSurf &&
            swDelta>=2 && !(swDiff&~expectDiff) &&
            !g20Window.allowedSeen && !g20Window.blocked &&
            g20Window.pcodeStage==0 &&
            !x.ledgerDelta[0] && !x.ledgerDelta[1] &&
            underSw==underrunsBefore;
        switchRestored=surfRest==x.surface &&
            liveRest==x.surface && restDelta>=2 && !restDiff &&
            underRest==underrunsBefore;
        r[472]=uint64_t(1)|(uint64_t(switchOk)<<8) |
            (uint64_t(switchRestored)<<16)|(uint64_t(2)<<24);
        r[473]=uint64_t(segSurf)|(uint64_t(x.surface)<<32);
        r[474]=uint64_t(surfRead)|(uint64_t(liveSw)<<32);
        r[475]=uint64_t(surfRest)|(uint64_t(liveRest)<<32);
        r[476]=uint64_t(frameBefore)|(uint64_t(frameSw)<<32);
        r[477]=uint64_t(frameRest)|(uint64_t(swDelta)<<32);
        r[478]=uint64_t(restDelta) |
            (uint64_t(x.t0.v[snapshotIndex(0x70188)])<<32);
        r[479]=swDiff;r[480]=restDiff;
        r[481]=swDur|(restDur<<32);
        r[482]=uint64_t(g20Window.allowedSeen) |
            (uint64_t(g20Window.blocked)<<32);
        r[483]=uint64_t(x.ledgerDelta[0]) |
            (x.ledgerDelta[1]<<32);
        r[484]=uint64_t(x.t0.v[snapshotIndex(0x70180)]) |
            (uint64_t(x.t0.v[snapshotIndex(0x70190)])<<32);
        r[485]=uint64_t(uint32_t(underSw)) |
            (uint64_t(uint32_t(underRest))<<32);
    }
    // Discard once if a segment is held, in its own
    // empty-list window.
    bool discardOk=false;
    if(pending) {
        discardAttempted=true;
        g21WindowReset(x.list,0,x.surface,false);
        g20Window.backingFb=reinterpret_cast<uintptr_t>(fb);
        g20Window.backingPermitIssued=1;
        g20Window.backingPermitConsumed=1;
        x.ledgerBefore[0]=__atomic_load_n(&g20Ledger.count[0],
            __ATOMIC_RELAXED);
        x.ledgerBefore[1]=__atomic_load_n(&g20Ledger.count[1],
            __ATOMIC_RELAXED);
        __atomic_store_n(&g20Window.active,1U,__ATOMIC_RELEASE);
        const uint64_t discardStart=nowUs();
        discardOk=g23OwnDiscard(x,r);
        const uint64_t discardDuration=nowUs()-discardStart;
        __atomic_store_n(&g20Window.active,0U,__ATOMIC_RELEASE);
        for(unsigned s=0;s<2;++s)
            x.ledgerDelta[s]=__atomic_load_n(
                &g20Ledger.count[s],__ATOMIC_RELAXED)-
                x.ledgerBefore[s];
        r[33]=discardDuration;
        r[56]=uint64_t(x.ledgerDelta[0]) |
            (x.ledgerDelta[1]<<32);
        r[58]=uint64_t(g20Window.backingPermitIssued) |
            (uint64_t(g20Window.backingPermitConsumed)<<8) |
            (uint64_t(g20Window.permitRejectMask)<<32);
        const bool discardPcodeTruncated=
            g20Window.pcodeStage!=0;
        g21WindowReceipt(r,49,G23WindowBase+64,32);
        discardOk=discardOk && !g20Window.allowedSeen &&
            !g20Window.blocked && !discardPcodeTruncated &&
            !x.ledgerDelta[0] && !x.ledgerDelta[1];
        r[34]|=uint64_t(discardOk ? 0 : 1)<<32;
        r[458]|=uint64_t(x.discardVerified)<<32;
        r[459]=uint64_t(x.discardWritten) |
            (uint64_t(x.discardVerified)<<32);
    }
    const bool pendingAfter=o.registered;
    // Bounded frame-advance proof that GOP scanout stayed
    // alive across alloc+discard.
    uint32_t frameEnd=x.alloc.frame;
    for(unsigned i=0;i<100;++i) {
        frameEnd=*reinterpret_cast<volatile uint32_t *>(
            base+0x70040);
        if(frameAdvance(x.t0.frame,frameEnd)>=2)break;
        IOSleep(1);
    }
    const uint32_t frameDelta=frameAdvance(x.t0.frame,frameEnd);
    IOLockLock(c.lock);
    const uint32_t queueAfterDiscard=
        Display13FBMemory::field<uint32_t>(x.path,0x35F0);
    r[89]=g22DbufStateWord(c.dbuf);
    r[67]=x.segmentBase;
    g20Snapshot(base,x.disc);
    g21Secondary(base,x.poweredMask,x.secDisc);
    IOLockUnlock(c.lock);
    IORecursiveLockUnlock(mutex);
    r[41]=uint64_t(frameEnd)|(uint64_t(frameDelta)<<32);
    r[60]=uint64_t(queueAfterDiscard) |
        (uint64_t(pendingAfter)<<32);
    r[78]=frameDelta;
    r[82]=uint64_t(x.disc.v[snapshotIndex(0x7027C)]) |
        (uint64_t(x.disc.v[snapshotIndex(0x7017C)])<<32);
    r[35]|=(uint64_t(discardOk)<<24) |
        (uint64_t(discardOk)<<32) |
        (uint64_t(pendingAfter)<<40);
    r[76]=uint64_t(prepared) |
        (uint64_t(pending)<<1) |
        (uint64_t(allocOk)<<2) |
        (uint64_t(discardOk)<<3) |
        (uint64_t(!pendingAfter)<<4) |
        (uint64_t(frameDelta>=2)<<5);
    r[77]=0;
    r[86]=uint64_t(r[32])|(r[33]<<32);
    g20PackSnapshot(&r[G23SnapshotBase+27],x.alloc);
    g21PackSecondary(&r[G23SecondaryBase+42],x.secAlloc);
    g20PackSnapshot(&r[G23SnapshotBase+54],x.disc);
    g21PackSecondary(&r[G23SecondaryBase+84],x.secDisc);
    const uint64_t discardDiff=diffMask(x.t0,x.disc);
    secondaryDiffMask(x.secT0,x.secDisc,x.secDiff);
    r[62]=discardDiff;r[65]=x.secDiff[0];r[66]=x.secDiff[1];
    const bool observeOk=frameDelta>=2 && !discardDiff &&
        !x.secDiff[0] && !x.secDiff[1] && !queueAfterDiscard;
    if(allocOk && switchOk && switchRestored && discardOk &&
       observeOk && !pendingAfter) {
        verdict=G23Complete;reason=G23None;
    } else if(allocOk && (!switchOk || !switchRestored)) {
        verdict=switchRestored && discardOk ?
            G23SwitchFailedRestored :
            G23SwitchFailedRestoreFailed;
        reason=switchOk ? G23SwitchRestore : G23Switch;
    } else if(!allocOk) {
        verdict=!pending || discardOk ?
            G23AllocFailedDiscarded :
            G23AllocFailedDiscardFailed;
        reason=!allocWindowOk ? G23Window :
            o.pteWritten && o.pteVerified!=x.geometry.pages ?
                G23Validate :
            pending && !o.patternVerified ? G23Pattern :
            G23Alloc;
    } else if(!discardOk || pendingAfter) {
        verdict=G23DiscardFailed;reason=G23Discard;
    } else {
        verdict=G23ObserveFailedDiscarded;reason=G23Observe;
    }
    fb->release();
    finish();
}

// G13 accepted veto (effective level<4, dual-link only; always in
// G14): accepted=true is the irreversible point with no 15MB
// fallback, so below L4 it is forced false. Snapshot the pre-veto
// conditions first, disable IRQ if it was enabled, then latch the
// memory/clock/watermark/DBUF faults so every donor cleanup hook
// becomes a no-op and the GOP scanout survives (the G10 poisoned
// state, deliberate). Flags are set directly, not via adlnFault, so
// a real first fault keeps its FirstResourceFault record. G14 also
// records what the controller-global veto poisons (admittedPipes,
// peer-online mask, pre-disable IRQ bank snapshot).
void XE::applyDSIGateAccepted(IOService *that,bool started,
                              bool irqEnabled,bool &accepted,
                              uint64_t *acceptedReceipt) {
    auto &power=display13FBPower;
    const uint64_t conditions=
        uint64_t(started)|(uint64_t(irqEnabled)<<1)|
        (uint64_t(power.bridge.begun)<<2)|
        (uint64_t(power.bridge.bootAdopted)<<3)|
        (uint64_t(!power.bridge.state.faulted)<<4)|
        (uint64_t(!power.clockFaulted)<<5)|
        (uint64_t(!power.memoryFaulted)<<6)|
        (uint64_t(power.engineEnabled)<<7)|
        (uint64_t(!power.dbuf.faulted)<<8)|
        (uint64_t(!power.dbuf.updating)<<9)|
        (uint64_t(!power.watermarkFaulted)<<10)|
        (uint64_t(power.latency.status==Display13WM::Status::Complete)<<11);
    // Stage64a: configured L4 releases Accepted only (IRQ stays
    // enabled, no fault poisoning); pre-veto experiments and
    // every L3/L5/L6 interception are unchanged.
    const bool veto=dsiGateEffectiveLevel()<4 &&
        !dsiGateAcceptedReleased();
    dsiG15Mark(XELP::DSI::Gate::StageV0,uint32_t(conditions));
    uint64_t admittedPipes=0,peerOnline=0;
    auto &irq=display13FBIRQ;
    if(irq.lock && irq.base && adlnIRQOwner(that)) {
        Display13FBIRQIO io {irq.base};
        const auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        admittedPipes=__atomic_load_n(&irq.admittedPipes,__ATOMIC_ACQUIRE);
        peerOnline=irq.state.active&~1U;
        if(Display13FBIRQ::powered(io.read(Display13FBIRQ::Driver),0)) {
            // ext[72..79] veto IRQ snapshot, taken before disable.
            dsiGateEvidence[64]=io.read(Display13FBIRQ::PipeIIR(0)+4);
            dsiGateEvidence[65]=io.read(Display13FBIRQ::PipeIIR(0)-4);
            dsiGateEvidence[66]=io.read(Display13FBIRQ::Master);
            dsiGateEvidence[67]=io.read(Display13FBIRQ::GfxMaster);
            for(unsigned d=0;d<3;++d)
                dsiGateEvidence[68+d]=io.read(
                    Display13FBIRQ::DSBInterrupt(0,d));
            dsiGateEvidence[71]=admittedPipes|
                (uint64_t(irq.state.active)<<32);
            for(unsigned i=0;i<8;++i)
                irq.vetoSnapshot[i]=dsiGateEvidence[64+i];
            __atomic_fetch_or(&dsiGateEvidenceValid,8U,__ATOMIC_RELEASE);
        }
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        if(__atomic_load_n(&dsiGateEvidenceValid,__ATOMIC_ACQUIRE)&8)
            dsiGateCaptureRegs(irq.base);
    }
    // G16: read-only WM dual-plan/CDCLK sample while the chain
    // is still unpoisoned. No locks are held here; the helper
    // takes FB mutex -> owner lock itself and cannot change
    // accepted or the veto below.
    if(veto)dsiGateCapturePreVetoWM(that);
    // G23b/stage63a2: fork-owned backing allocate/pattern/
    // discard, still pre-veto and below Accepted. The G22
    // program does not run this round; the result cannot
    // change accepted or the veto below.
    if(veto)dsiGateG23Backing(that);
    if(veto) {
        // G23b collection: sequence number of the veto mask
        // being applied, compared against register attempts.
        __atomic_store_n(&g23Collect.vetoSeq,
            g23CollectNextSeq(),__ATOMIC_RELEASE);
        __atomic_fetch_or(&g23Collect.captured,4U,
            __ATOMIC_RELEASE);
        dsiGateEnter(XELP::DSI::Gate::Accepted);
        if(irqEnabled)wrapDisplay13FBDisableIRQ(that);
        if(power.lock) {
            IOLockLock(power.lock);
            power.memoryFaulted=true;power.clockFaulted=true;
            power.watermarkFaulted=true;power.dbuf.faulted=true;
            IOLockUnlock(power.lock);
        } else {
            power.memoryFaulted=true;power.clockFaulted=true;
            power.watermarkFaulted=true;power.dbuf.faulted=true;
        }
        accepted=false;acceptedReceipt[17]=accepted;
    } else {
        dsiGateEnter(XELP::DSI::Gate::Accepted);
        if(accepted)dsiGateComplete(XELP::DSI::Gate::Accepted);
        else dsiGateFail(XELP::DSI::Gate::Accepted,acceptedReceipt[18]);
        if(dsiGateAcceptedReleased()) {
            dsiG64Receipt[2]=conditions;
            dsiG64Receipt[3]=uint64_t(conditions==0xFFF)|
                (uint64_t(accepted)<<16);
            __atomic_store_n(&dsiG64Valid,1U,__ATOMIC_RELEASE);
            SYSLOG("igfx","WEX124 accepted release "
                "conditions=0x%llx preAccepted=%u final=%u "
                "firstFail=%llu",(unsigned long long)conditions,
                conditions==0xFFF,accepted,
                (unsigned long long)acceptedReceipt[18]);
            dsiG64CaptureIrqBase();
            dsiG64Trace(5,0);
        }
    }
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        XELP::DSI::Gate::snapshotAccepted(dsiGateReceipt,
            dsiGateReceiptExt,conditions,conditions==0xFFF,veto,
            accepted,acceptedReceipt[18],admittedPipes,peerOnline);
        __sync_lock_release(&dsiGateLock);
    }
    if(!__sync_lock_test_and_set(&dsiGateLock,1)) {
        dsiG15Trace[75]=conditions;
        dsiG15Trace[76]=admittedPipes|(peerOnline<<32);
        dsiG15Trace[77]=uint64_t(conditions==0xFFF)|
            (uint64_t(veto)<<8)|(uint64_t(accepted)<<16);
        dsiG15Trace[79]|=1ULL<<3;
        __sync_lock_release(&dsiGateLock);
    }
    dsiG15Mark(XELP::DSI::Gate::StageV1,uint32_t(accepted));
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    flushDSIGateReceipt();
}


// G11: copy under the receipt spinlock into member staging (three
// 112-word stack copies would exceed the kernel frame budget), then
// setProperty with only the publish lock held so a concurrent publish
// cannot overwrite staging mid-read (mask bit0 last, bit1
// first-failure, bit2 hard-failure). Commit never takes the publish
// lock, so this cannot deadlock against the receipt lock.
// G12 publish isolation: both spinlocks are single trylocks. A
// contended or reentrant publish is dropped, never spun on: this
// diagnostic must not livelock the mode path it observes, and
// setProperty under a held publish flag can then only block other
// publishers into dropping, not into spinning. mask==0 returns
// before touching any lock or staging. Callers publish only after
// releasing c.lock and their DSIModeScope level.
void XE::publishDSIUpdateCacheReceipt(unsigned mask) {
    static const char *names[3]={"WEXDSIUpdateCacheReceipt",
        "WEXDSIUpdateCacheFirstFailure","WEXDSIUpdateCacheHardFailure"};
    if(!mask)return;
    if(__sync_lock_test_and_set(&dsiUpdateCachePublishLock,1))return;
    if(__sync_lock_test_and_set(&dsiUpdateCacheReceiptLock,1)) {
        __sync_lock_release(&dsiUpdateCachePublishLock);return;
    }
    if(mask&1)memcpy(dsiUpdateCachePublish[0],dsiUpdateCacheReceipt,sizeof(dsiUpdateCachePublish[0]));
    if(mask&2)memcpy(dsiUpdateCachePublish[1],dsiUpdateCacheFirstFail,sizeof(dsiUpdateCachePublish[1]));
    if(mask&4)memcpy(dsiUpdateCachePublish[2],dsiUpdateCacheHardFail,sizeof(dsiUpdateCachePublish[2]));
    __sync_lock_release(&dsiUpdateCacheReceiptLock);
    for(unsigned i=0;i<3;++i)if(mask&(1U<<i))
        IORegistryEntry::getRegistryRoot()->setProperty(names[i],
            dsiUpdateCachePublish[i],sizeof(dsiUpdateCachePublish[i]));
    __sync_lock_release(&dsiUpdateCachePublishLock);
}

bool XE::prepareDSIFirmware(IOService *provider) {
    ++dsiLiveGate[5];
    auto source=provider ? OSDynamicCast(OSData,provider->getProperty("TGLVBT")) : nullptr;
    if(!source || !source->getLength() || source->getLength()>65536) {
        dsiLiveGate[6]=1;publishDSILiveGate();return false;
    }
    if(dsiFirmware) {
        const bool cached=dsiProfile.valid() && dsiFirmware->getLength()==source->getLength() &&
            !memcmp(dsiFirmware->getBytesNoCopy(),source->getBytesNoCopy(),source->getLength());
        dsiLiveGate[6]=cached?2:3;
        dsiLiveGate[7]=uint64_t(dsiProfile.valid())|(uint64_t(dsiProfile.transport)<<8)|
            (uint64_t(dsiProfile.status)<<16);
        publishDSILiveGate();return cached;
    }
    auto copy=OSData::withBytes(source->getBytesNoCopy(),source->getLength());
    if(!copy){dsiLiveGate[6]=4;publishDSILiveGate();return false;}
    auto parsed=XELP::DSI::parseProfile({static_cast<const uint8_t *>(copy->getBytesNoCopy()),copy->getLength()},true);
    // G2 gate: dual-link profile becomes live only under the explicit
    // -wex-dsi-adopt-dual arg (certificate gates run in captureBoot);
    // single-link adopt must never claim it, and vice versa.
    const bool dualArg=checkKernelArgument("-wex-dsi-adopt-dual");
    dsiLiveGate[7]=uint64_t(parsed.valid())|(uint64_t(parsed.transport)<<8)|
        (uint64_t(parsed.status)<<16)|(uint64_t(dualArg)<<24);
    if(!parsed.valid() || (parsed.auditOnly()!=dualArg)){
        dsiLiveGate[6]=4;publishDSILiveGate();copy->release();return false;
    }
    // Explicit override for the captured MiniBook X panel tables. Hash the
    // declared VBT supplied by the provider, without Linux debugfs padding.
    if(checkKernelArgument("-wex-dsi-60hz")) {
        static const uint8_t u300[]={
            0xf3,0x03,0x0f,0xec,0x11,0x17,0x81,0x7b,
            0xf0,0x4d,0xf2,0xfa,0x32,0xa0,0x3b,0xfa,
            0xbd,0x8d,0x8a,0x9b,0x78,0xdf,0x6c,0x44,
            0x30,0x8c,0x79,0x06,0x1c,0x1b,0x06,0xa9};
        static const uint8_t n100[]={
            0xe0,0x3d,0x64,0x90,0x5f,0x8d,0x0a,0xc1,
            0x6c,0x7c,0x80,0x49,0xfc,0x45,0x4a,0x93,
            0x27,0xb2,0xbd,0xe3,0x6d,0xa2,0x51,0x81,
            0x3c,0xbd,0x9d,0x78,0x45,0x1d,0x35,0x40};
        auto digest=Crypto::hash(static_cast<const uint8_t *>(copy->getBytesNoCopy()),copy->getLength());
        if(digest) {
            if(!memcmp(digest,u300,sizeof(u300)) || !memcmp(digest,n100,sizeof(n100))) {
                // Keep the firmware blanking and use the 10 kHz EDID clock unit.
                const auto hz=uint64_t(parsed.mode.htotal())*parsed.mode.vtotal()*60;
                dsi60HzClockKHz=static_cast<uint32_t>((hz+5000)/10000*10);
            }
            Buffer::deleter(digest);
        }
    }
    dsiProfile=parsed;dsiFirmware=copy;dsiLiveGate[6]=5;publishDSILiveGate();return true;
}

// Keep profile parsing temporaries out of the already large bootstrap frame.
__attribute__((noinline)) void XE::auditDSIBoot(IOPCIDevice *pci,volatile const uint8_t *base,uint64_t length,
        const AlderLakeN::DisplayReadout &normal,bool admitted) {
    if(!checkKernelArgument("-wex-dsi-audit"))return;
    struct Scratch {XELP::DSI::Profile profile;XELP::DSI::Boot boot;XELP::DSI::BootAudit audit;};
    auto scratch=static_cast<Scratch *>(IOMalloc(sizeof(Scratch)));if(!scratch)return;
    // Pre-native, before the optional external-output handoff. Read only;
    // the scratch certificate must never become the live dsiBoot owner.
    auto vbt=OSDynamicCast(OSData,pci->getProperty("TGLVBT"));scratch->profile={};
    if(vbt && vbt->getLength() && vbt->getLength()<=65536)
        scratch->profile=XELP::DSI::parseProfile({static_cast<const uint8_t *>(vbt->getBytesNoCopy()),vbt->getLength()},true);
    struct ReadIO {
        volatile const uint8_t *base;uint64_t length;
        bool readable(uint32_t reg) const {return base && length>=4 && reg<=length-4;}
        uint32_t read(uint32_t reg) {return *reinterpret_cast<volatile const uint32_t *>(base+reg);}
        uint64_t readPTE(uint32_t reg) {return *reinterpret_cast<volatile const uint64_t *>(base+reg);}
    } io {base,length};
    XELP::DSI::auditBoot(io,normal,scratch->profile,xelpMemory,admitted,scratch->boot,scratch->audit);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIBootAudit",&scratch->audit,sizeof(scratch->audit));
    IOFree(scratch,sizeof(Scratch));
}

__attribute__((noinline)) void XE::captureDSIBoot(volatile uint8_t *base,uint64_t length,
        const AlderLakeN::DisplayReadout &normal,bool admitted,bool mirrorPrepared) {
    struct IO {
        volatile uint8_t *base;uint64_t length;
        bool readable(uint32_t reg) const {return base && length>=4 && reg<=length-4;}
        uint32_t read(uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base+reg);}
        uint64_t readPTE(uint32_t reg) {return *reinterpret_cast<volatile uint64_t *>(base+reg);}
        void write(uint32_t reg,uint32_t value) {
            if(readable(reg))*reinterpret_cast<volatile uint32_t *>(base+reg)=value;
        }
    } io {base,length};
    XELP::DSI::captureBoot(io,normal,dsiProfile,xelpMemory,admitted,dsiBoot,mirrorPrepared);
}

bool XE::processDisplay13DSICache(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size) {
    const char *symbols[]={
        "__ZN31AppleIntelFramebufferController16hwUpdateRegCacheEP21AppleIntelFramebufferP21AppleIntelDisplayPath",
        "__ZN31AppleIntelFramebufferController9hwGetCRTCEP21AppleIntelFramebufferP21AppleIntelDisplayPath"};
    const uint32_t offsets[]={0x4C4E2,0x4C79A};
    const uint8_t entries[][16]={
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x54,0x53,0x48,0xFF,0x05,0x94,0x2A},
        {0x55,0x48,0x89,0xE5,0x41,0x56,0x53,0x48,0x89,0xF3,0x49,0x89,0xFE,0x48,0xFF,0x05}};
    if(!display13FramebufferRequested || size<=0x4C866)return false;
    for(unsigned i=0;i<2;++i) {
        const auto fn=patcher.solveSymbol<mach_vm_address_t>(index,symbols[i],address,size);patcher.clearError();
        if(fn!=address+offsets[i] || memcmp(reinterpret_cast<void *>(fn),entries[i],16))return false;
    }
    KernelPatcher::RouteRequest routes[]={
        {symbols[0],wrapDSIUpdateCache,orgDSICache[0]}, {symbols[1],wrapDSIGetCRTC,orgDSICache[1]}};
    const bool ready=patcher.routeMultiple(index,routes,2,address,size);patcher.clearError();return ready;
}

// G11 receipt field map (112x uint64, see kern_xe.hpp members):
// [0]version [1]call [2]result [3]stage [4]firstFail [5]class
// [6]branch(0 read 1 readActive 2 entry) [7]transport|everOk<<16|adopted<<24
// [8..11]failures/successes/soft/hard [12..14]firstFail/firstHard/firstOk call
// [15]entry fault bits [16]entryFail|scope<<8 [17..19]classSizes
// [20]bound|boundFirstFail<<8 [21]hooks/offline/resources/map|wiring<<8
// [22]controller eq bits [23..27]binding status/pipe/ddi/fb/plane
// [28]dsi0Pipe [29]fault/bridge bits [30]port bits [31]portMode [32]path34
// [33]sameSource bits [34]sameSourceDiffMask [35..37]pipe/ddi/outputHeld
// [38]htotal|vtotal<<32 [39]size|surface<<32 [40]plane bits|size<<8
// [41..46]plane addr expected<<32|observed [47]addrMask|result<<8|firstBad<<16
// [48]scaler bits|size<<8 [49..52]scaler fields [53]shapeMask|scale<<32
// [54]captureEntry [55]aOk|bOk<<1|memcmp<<2|ok<<3|evaluated<<4|skippedBound<<5
// [56..57]wordFail A/B
// [58..59]exactMask A/B [60..73]exact expected<<32|observed
// [74..81]unchanged x4 (kind|sub<<8|reg<<32, expected<<32|observed)
// [82]diffMask [83]firstDiff|B<<32 [84..94]view A [95..105]view B
// [106]cachePublished|viewValid<<1 [107]signature [108..111]reserved
// firstFail codes in expression order: 1 entry 2 hooks 3 offline
// 4 resources 5 map 6 wiring 7/8 controller 9 bindingStatus 10 pipe
// 11 ddi 12 dsi0Pipe 13 memoryFaulted 14 clockFaulted 15 bridgeFaulted
// 16 suspended 17 pathPort 18 portMode 19 path34 20 sameSource
// 21 outputHeld-pipe 22 outputHeld-ddi 23 planeShape 24 planeAddr
// 25 scalerShape 26 captureEntry 27/30/31/34 unchanged 28/32 word
// 29/33 exact 35 memcmp. Class: 0 ok 1 soft-not-ready 2 hard
// 3 already-faulted. Soft applies only to transport==1 before the
// first success and before bootAdopted; adopt re-checks independently
// and latches on its own failure, so soft never admits accepted.
// G12: version 2. Capture is evaluated only when bound passes (a
// bound failure already names the stop; the full capture under
// ModeLock+c.lock was pure cost there), marked in [55] bits 4/5.
// Publication is logarithmic: call number a power of two, first
// failure, first hard failure or first success only; no signature
// jitter and no 16-call heartbeat can make it per-call. Commit and
// publish spinlocks are single trylocks that drop the diagnostic
// copy/publish under contention; counters and class are unaffected.
bool XE::updateDSIBootCache(IOService *controller,IOService *fb,OSObject *path) {
    auto &c=display13FBPower;
    // Member scratch, not a 112-word stack array (frame budget).
    // Only touched under c.lock via initScratch/commit below; the
    // no-lock entry path returns without touching it.
    auto &r=dsiUpdateCacheScratch;
    const bool everOkBefore=dsiUpdateCacheEverSucceeded;
    const bool adoptedBefore=c.bridge.bootAdopted;
    const auto classSize=[](OSObject *o)->uint64_t {
        return o ? o->getMetaClass()->getClassSize() : 0;};
    const uint64_t csFb=classSize(fb),csController=classSize(controller),
        csPath=classSize(path);
    const auto initScratch=[&](uint64_t entryField) {
        memset(r,0,sizeof(r));r[0]=2;r[6]=2;r[16]=entryField;
        r[7]=dsiProfile.transport|(uint64_t(everOkBefore)<<16)|
            (uint64_t(adoptedBefore)<<24);
        r[15]=c.memoryFaulted|(uint64_t(c.clockFaulted)<<1)|
            (uint64_t(c.bridge.state.faulted)<<2)|
            (uint64_t(c.bridge.state.suspended)<<3);
        r[17]=csFb;r[18]=csController;r[19]=csPath;
    };
    uint32_t entryFail=0;
    if(!c.lock)entryFail=1;else if(!controller)entryFail=2;
    else if(!fb)entryFail=3;else if(!path)entryFail=4;
    else if(csFb<0x4B90)entryFail=5;else if(csController<0x1C20)entryFail=6;
    else if(csPath<0x3730)entryFail=7;
    // Commit a filled local receipt: counters, frozen first/hard copies
    // and publish throttling under the receipt spinlock. Caller holds
    // c.lock (or it is null, handled by the entry path below).
    const auto commit=[&](bool ready,uint32_t firstFail,uint32_t cls)->unsigned {
        r[1]=++dsiUpdateCacheCalls;r[2]=ready;r[4]=firstFail;r[5]=cls;
        // Stage70 record-only: last commit verdict for the publish
        // sub-branch ring aux (code7). Atomic store, no semantics.
        __atomic_store_n(&dsiG70BootCacheLast,
            uint64_t(firstFail)|(uint64_t(cls)<<8)|(r[1]<<16),__ATOMIC_RELAXED);
        if(ready) {++dsiUpdateCacheSuccesses;
            if(!dsiUpdateCacheFirstSuccessCall)dsiUpdateCacheFirstSuccessCall=r[1];
            dsiUpdateCacheEverSucceeded=true;
        } else {++dsiUpdateCacheFailures;
            if(cls==1)++dsiUpdateCacheSoft;else if(cls==2)++dsiUpdateCacheHard;
            if(!dsiUpdateCacheFirstFailCall)dsiUpdateCacheFirstFailCall=r[1];
            if(cls==2 && !dsiUpdateCacheFirstHardCall)dsiUpdateCacheFirstHardCall=r[1];
        }
        r[8]=dsiUpdateCacheFailures;r[9]=dsiUpdateCacheSuccesses;
        r[10]=dsiUpdateCacheSoft;r[11]=dsiUpdateCacheHard;
        r[12]=dsiUpdateCacheFirstFailCall;r[13]=dsiUpdateCacheFirstHardCall;
        r[14]=dsiUpdateCacheFirstSuccessCall;
        r[107]=firstFail|(r[3]<<8)|(r[6]<<16)|(uint64_t(ready)<<24)|(uint64_t(cls)<<32);
        dsiUpdateCacheClass=cls;
        // G12: single trylock. On contention skip every receipt copy
        // and return mask 0 (publishing would expose stale words);
        // counters/class above already carry the decision semantics.
        if(__sync_lock_test_and_set(&dsiUpdateCacheReceiptLock,1))return 0;
        unsigned mask=0;
        memcpy(dsiUpdateCacheReceipt,r,sizeof(r));
        if(!ready && dsiUpdateCacheFirstFailCall==r[1]) {
            memcpy(dsiUpdateCacheFirstFail,r,sizeof(r));mask|=2;
        }
        if(cls==2 && dsiUpdateCacheFirstHardCall==r[1]) {
            memcpy(dsiUpdateCacheHardFail,r,sizeof(r));mask|=4;
        }
        // Logarithmic publication only (see header comment).
        if(!(r[1]&(r[1]-1)) || mask ||
           (ready && dsiUpdateCacheFirstSuccessCall==r[1]))mask|=1;
        __sync_lock_release(&dsiUpdateCacheReceiptLock);
        return mask;
    };
    // G13: in the active (published-backing) branch, double-snapshot
    // memcmp/word failures confined to volatile words (misc/shift/
    // csc/cursor/plane/scaler, view words 8..20) are soft record-only
    // even after success/adoption: live flips legitimately move them
    // between snapshots. Exact stable mismatches (29/33, timing/
    // source/conf) stay hard. volatileOnly is computed by the caller
    // from the capture detail; entry paths pass false.
    const auto classify=[&](uint32_t firstFail,bool resourcesReady,bool bridgeBegun,
                            bool activeVolatile=false)->uint32_t {
        if(!firstFail)return 0;
        if(dsiProfile.transport!=1)return 2;
        if(firstFail>=13 && firstFail<=15)return 3;
        if(activeVolatile && (firstFail==28 || firstFail==32 || firstFail==35))return 1;
        if(everOkBefore || adoptedBefore)return 2;
        switch(firstFail) {
            case 20:case 26:return resourcesReady?2:1;
            case 21:case 22:return bridgeBegun?2:1;
            case 29:case 33:return 2;
            default:return 1;
        }
    };
    if(entryFail) {
        // G12 choice: keep the entry receipt (it can be the frozen
        // first failure) under the same trylock/log-throttle rules;
        // neither entry path holds a DSIModeScope level here.
        if(!c.lock) {
            const uint64_t call=__sync_add_and_fetch(&dsiUpdateCacheCalls,1);
            dsiUpdateCacheClass=dsiProfile.transport==1?1:2;
            __atomic_store_n(&dsiG70BootCacheLast,
                1ULL|(uint64_t(dsiUpdateCacheClass)<<8)|(call<<16),
                __ATOMIC_RELAXED);
            return false;
        }
        IOLockLock(c.lock);initScratch(entryFail);
        const auto mask=commit(false,1,classify(1,dsiResourcesReady,c.bridge.begun));
        IOLockUnlock(c.lock);publishDSIUpdateCacheReceipt(mask);return false;
    }
    DSIModeScope scope(fb);
    if(!scope.lock) {
        IOLockLock(c.lock);initScratch(8);
        const auto mask=commit(false,1,classify(1,dsiResourcesReady,c.bridge.begun));
        IOLockUnlock(c.lock);publishDSIUpdateCacheReceipt(mask);return false;
    }
    IOLockLock(c.lock);initScratch(1U<<8);
    Display13FBBootIO io{c.map};
    const auto binding=adlnInspectPathBinding(fb,path,adlnPlatform,adlnOutputWiring,false);
    auto *pathPort=Display13FBMemory::field<OSObject *>(path,0x3648);
    const bool portReadable=c.dsiPort && c.dsiPort->getMetaClass()->getClassSize()>=0x554;
    const uint32_t portMode=portReadable ?
        Display13FBMemory::field<uint32_t>(c.dsiPort,0x550) : UINT32_MAX;
    const uint32_t path34=Display13FBMemory::field<uint32_t>(path,0x34);
    const auto &bs=c.bootDSI,&ds=dsiBoot.source;
    uint32_t diff=0;
    diff|=(bs.complete()!=ds.complete())<<0;
    diff|=(!bs.identity.same(ds.identity))<<1;
    diff|=(bs.conf!=ds.conf)<<2;diff|=(bs.function!=ds.function)<<3;
    diff|=(bs.transport!=ds.transport)<<4;diff|=(bs.link!=ds.link)<<5;
    diff|=(((bs.mux^ds.mux)&0x403U)!=0)<<6;
    diff|=(bs.cfg0!=ds.cfg0)<<7;diff|=(bs.cfg1!=ds.cfg1)<<8;
    diff|=(bs.referenceKHz!=ds.referenceKHz)<<9;
    diff|=(bs.buffer!=ds.buffer)<<10;diff|=(bs.htotal!=ds.htotal)<<11;
    diff|=(bs.hsync!=ds.hsync)<<12;diff|=(bs.vtotal!=ds.vtotal)<<13;
    diff|=(bs.vsync!=ds.vsync)<<14;
    diff|=(bs.transportKind!=ds.transportKind)<<15;
    diff|=(bs.secondary!=ds.secondary)<<16;
    diff|=(((bs.command^ds.command)&~1U)!=0)<<17;
    diff|=(bs.splitter!=ds.splitter)<<18;
    diff|=(bs.splitter1!=ds.splitter1)<<19;
    const bool sameSource=bs.sameSource(ds);
    const uint64_t pipeHeld=c.map ? c.bridge.pipeHeld(io,0) : 2;
    const uint64_t ddiHeld=c.map ? c.bridge.ddiHeld(io,0) : 2;
    const bool outputHeld=pipeHeld==1 && ddiHeld==1;
    // First failing gate in expression order; a chain, not a table,
    // to keep this frame inside the kernel stack budget. Every
    // operand is a pure read of locals/flags already sampled above.
    uint32_t boundFail=0;
    if(!dsiCacheHooksReady)boundFail=2;
    else if(display13Offline)boundFail=3;
    else if(!dsiResourcesReady)boundFail=4;
    else if(!c.map)boundFail=5;
    else if(adlnOutputWiring.dsi!=1)boundFail=6;
    else if(controller!=c.controller)boundFail=7;
    else if(controller!=adlnTopologyController)boundFail=8;
    else if(binding.status!=TGLFBBinding::Status::Complete)boundFail=9;
    else if(binding.pipe!=0)boundFail=10;
    else if(binding.ddi!=0)boundFail=11;
    else if(c.transcoders.dsi0Pipe!=0)boundFail=12;
    else if(c.memoryFaulted)boundFail=13;
    else if(c.clockFaulted)boundFail=14;
    else if(c.bridge.state.faulted)boundFail=15;
    else if(c.bridge.state.suspended)boundFail=16;
    else if(!pathPort || pathPort!=c.dsiPort)boundFail=17;
    else if(portMode!=1)boundFail=18;
    else if(path34!=0x4A480)boundFail=19;
    else if(!sameSource)boundFail=20;
    else if(pipeHeld!=1)boundFail=21;
    else if(ddiHeld!=1)boundFail=22;
    const bool bound=!boundFail;
    r[20]=bound|(uint64_t(boundFail)<<8);
    r[21]=dsiCacheHooksReady|(uint64_t(display13Offline)<<1)|
        (uint64_t(dsiResourcesReady)<<2)|(uint64_t(c.map!=nullptr)<<3)|
        (uint64_t(adlnOutputWiring.dsi)<<8);
    r[22]=(controller==c.controller)|((controller==adlnTopologyController)<<1)|
        (uint64_t(c.controller!=nullptr)<<2);
    r[23]=static_cast<uint32_t>(binding.status);r[24]=binding.pipe;
    r[25]=binding.ddi;r[26]=binding.framebuffer;r[27]=binding.plane;
    r[28]=c.transcoders.dsi0Pipe;
    r[29]=c.memoryFaulted|(uint64_t(c.clockFaulted)<<1)|
        (uint64_t(c.bridge.state.faulted)<<2)|(uint64_t(c.bridge.state.suspended)<<3)|
        (uint64_t(c.bridge.begun)<<4)|(uint64_t(c.bridge.bootAdopted)<<5);
    r[30]=(pathPort!=nullptr)|((pathPort==c.dsiPort)<<1)|
        (uint64_t(c.dsiPort!=nullptr)<<2)|(uint64_t(portReadable)<<3);
    r[31]=portMode;r[32]=path34;
    r[33]=sameSource|(uint64_t(bs.complete())<<1)|(uint64_t(ds.complete())<<2)|
        (uint64_t(static_cast<uint32_t>(bs.status))<<8)|
        (uint64_t(static_cast<uint32_t>(ds.status))<<16)|
        (uint64_t(bs.transportKind)<<24)|(uint64_t(ds.transportKind)<<32);
    r[34]=diff;r[35]=pipeHeld;r[36]=ddiHeld;r[37]=c.map?outputHeld:2;
    r[38]=ds.htotal|(uint64_t(ds.vtotal)<<32);
    r[39]=dsiBoot.size|(uint64_t(dsiBoot.surface)<<32);
    // Shape: guarded plane/scaler evaluation. A null/undersized plane
    // previously dereferenced through field<>; now addresses=false.
    auto plane=Display13FBMemory::field<OSObject *>(path,0x32C8);
    auto scaler=Display13FBMemory::field<OSObject *>(path,0x32C0);
    const bool planeShape=plane && plane->getMetaClass()->getClassSize()>=0xC0;
    uint32_t addrMask=0,firstBadAddr=99;
    for(unsigned i=0;i<6;++i) {
        const uint32_t observed=planeShape ?
            Display13FBMemory::field<uint32_t>(plane,XELP::DSI::NativeCache::PlaneAddressFields[i]) :
            UINT32_MAX;
        r[41+i]=(uint64_t(XELP::DSI::NativeCache::PlaneRegisters[i])<<32)|observed;
        if(observed==XELP::DSI::NativeCache::PlaneRegisters[i])addrMask|=1U<<i;
        else if(firstBadAddr==99)firstBadAddr=i;
    }
    const bool scalerPresent=scaler!=nullptr;
    const bool scalerSize=scalerPresent && scaler->getMetaClass()->getClassSize()>=0x50;
    uint32_t scalerFields[4]={UINT32_MAX,UINT32_MAX,UINT32_MAX,UINT32_MAX};
    if(scalerSize) {
        scalerFields[0]=Display13FBMemory::field<uint32_t>(scaler,0x18);
        scalerFields[1]=Display13FBMemory::field<uint32_t>(scaler,0x30);
        scalerFields[2]=Display13FBMemory::field<uint32_t>(scaler,0x34);
        scalerFields[3]=Display13FBMemory::field<uint32_t>(scaler,0x38);
    }
    const uint32_t scale=scalerFields[1];
    const bool scaleValid=scale==0x68180 || scale==0x68280;
    uint32_t shapeMask=0;
    if(!scalerPresent || scalerSize)shapeMask|=1;
    if(!scalerPresent || (scalerSize &&
       Display13FBMemory::field<void *>(scaler,0x28)==c.access))shapeMask|=2;
    if(!scalerPresent || scalerFields[0]==0)shapeMask|=4;
    if(!scalerPresent || scaleValid)shapeMask|=8;
    if(!scalerPresent || (scaleValid && scalerFields[2]==scale-0x10))shapeMask|=16;
    if(!scalerPresent || (scaleValid && scalerFields[3]==scale-0xC))shapeMask|=32;
    const bool scalerShape=shapeMask==63;
    const bool addresses=planeShape && addrMask==63 && scalerShape;
    const uint32_t scaleChosen=scaleValid ? scale : 0;
    r[40]=(plane!=nullptr)|(uint64_t(planeShape)<<1)|(classSize(plane)<<8);
    r[47]=addrMask|(uint64_t(addresses)<<8)|(uint64_t(firstBadAddr)<<16);
    r[48]=scalerPresent|(uint64_t(scalerSize)<<1)|
        (uint64_t(scalerSize && Display13FBMemory::field<void *>(scaler,0x28)==c.access)<<2)|
        (classSize(scaler)<<8);
    for(unsigned i=0;i<4;++i)r[49+i]=scalerFields[i];
    r[53]=shapeMask|(uint64_t(scaleChosen)<<32);
    // G12: capture is evaluated only when bound passes. A bound
    // failure already names the stop (firstFail keeps bound
    // precedence), and the full two-snapshot capture under
    // ModeLock+c.lock was pure cost on that path. Shape above stays
    // evaluated (cheap object fields). [55] bit4/bit5 mark
    // evaluated vs skipped-for-bound so a zeroed detail is never
    // misread as a capture failure. Member scratch (c.lock held
    // here) keeps Detail/View off the stack.
    auto &view=dsiUpdateCacheView;view={};
    auto &detail=dsiUpdateCacheDetail;detail={};
    const bool active=dsiPublishedTarget(fb);
    r[6]=active?1:0;
    bool captureOk=false;
    const bool captureEvaluated=bound && c.map;
    if(captureEvaluated)captureOk=XELP::DSI::NativeCache::readDetail(io,dsiBoot,
        active?nullptr:&xelpMemory,scaleChosen,view,active,&detail);
    r[54]=detail.entryOk|(uint64_t(dsiBoot.source.identity.pipe)<<8)|
        (uint64_t(!scaleChosen || scaleChosen==0x68180 || scaleChosen==0x68280)<<16)|
        (uint64_t(c.map!=nullptr)<<24);
    r[55]=detail.aOk|(uint64_t(detail.bOk)<<1)|(uint64_t(detail.memcmpEq)<<2)|
        (uint64_t(captureOk)<<3)|(uint64_t(captureEvaluated)<<4)|
        (uint64_t(!bound)<<5);
    r[56]=detail.wordFail[0];r[57]=detail.wordFail[1];
    r[58]=detail.exactMask[0];r[59]=detail.exactMask[1];
    for(unsigned i=0;i<14;++i)
        r[60+i]=(uint64_t(detail.exactExpected[i])<<32)|detail.exactObserved[i];
    for(unsigned i=0;i<4;++i) {
        const auto &u=detail.unchanged[i];
        r[74+2*i]=u.kind|(uint64_t(u.sub)<<8)|(uint64_t(u.reg)<<32);
        r[75+2*i]=(uint64_t(u.expected)<<32)|u.observed;
    }
    r[82]=detail.diffMask;
    uint32_t firstDiff=99;
    for(unsigned i=0;i<21;++i)if(detail.diffMask&(1U<<i)) {firstDiff=i;break;}
    r[83]=firstDiff|(uint64_t(firstDiff<21 ?
        XELP::DSI::NativeCache::viewWord(detail.b,firstDiff) : 0)<<32);
    for(unsigned i=0;i<11;++i) {
        const uint32_t a0=XELP::DSI::NativeCache::viewWord(detail.a,2*i);
        const uint32_t a1=2*i+1<21 ? XELP::DSI::NativeCache::viewWord(detail.a,2*i+1) : 0;
        const uint32_t b0=XELP::DSI::NativeCache::viewWord(detail.b,2*i);
        const uint32_t b1=2*i+1<21 ? XELP::DSI::NativeCache::viewWord(detail.b,2*i+1) : 0;
        r[84+i]=a0|(uint64_t(a1)<<32);r[95+i]=b0|(uint64_t(b1)<<32);
    }
    const bool ready=bound && addresses && captureOk;
    if(ready)XELP::DSI::NativeCache::publish(view,path,plane,scaler);
    r[106]=ready|(uint64_t(captureOk)<<1);
    uint32_t firstFail=boundFail;
    if(!firstFail && !planeShape)firstFail=23;
    if(!firstFail && addrMask!=63)firstFail=24;
    if(!firstFail && !scalerShape)firstFail=25;
    if(!firstFail && !captureOk) {
        const uint32_t requiredMask=active?0x7FU:0x3FFFU;
        const auto unchangedFail=[&](unsigned slot)->bool {
            const auto &u=detail.unchanged[slot];
            return u.kind && u.sub;};
        if(!detail.entryOk)firstFail=26;
        else if(unchangedFail(0))firstFail=27;
        else if(detail.wordFail[0])firstFail=28;
        else if(detail.exactMask[0]!=requiredMask)firstFail=29;
        else if(unchangedFail(1))firstFail=30;
        else if(unchangedFail(2))firstFail=31;
        else if(detail.wordFail[1])firstFail=32;
        else if(detail.exactMask[1]!=requiredMask)firstFail=33;
        else if(unchangedFail(3))firstFail=34;
        else firstFail=35;
    }
    r[3]=ready?4:!bound?1:!addresses?2:3;
    // Volatile view words are 8..20; stable words 0..7 (timing/
    // source/conf) must agree across both snapshots and read clean.
    const uint32_t volatileWords=0x1FFF00U;
    const bool activeVolatile=active && captureEvaluated &&
        !(detail.diffMask&~volatileWords) &&
        !(detail.wordFail[0]&~volatileWords) &&
        !(detail.wordFail[1]&~volatileWords);
    const auto mask=commit(ready,firstFail,
        classify(firstFail,dsiResourcesReady,c.bridge.begun,activeVolatile));
    // G12: publish only after c.lock and this DSIModeScope level are
    // both dropped (a caller-held recursive FB level, if any, is the
    // caller's; the trylock/log throttle bound what publish can do).
    IOLockUnlock(c.lock);scope.release();
    publishDSIUpdateCacheReceipt(mask);return ready;
}

void XE::wrapDSIUpdateCache(IOService *controller,IOService *fb,OSObject *path) {
    if(callbackXE->adlnOutputWiring.dsi && dsiCachePath(path)) {
        if(!callbackXE->updateDSIBootCache(controller,fb,path) &&
           callbackXE->dsiUpdateCacheClass==2) {
            auto &c=display13FBPower;
            if(c.lock){IOLockLock(c.lock);adlnFault(c.memoryFaulted,__LINE__);IOLockUnlock(c.lock);}
        }
        return;
    }
    FunctionCast(wrapDSIUpdateCache,callbackXE->orgDSICache[0])(controller,fb,path);
}

void XE::wrapDSIGetCRTC(IOService *controller,IOService *fb,OSObject *path) {
    if(callbackXE->adlnOutputWiring.dsi && dsiCachePath(path)) {
        // DSI brightness belongs to its panel backend. The donor's internal
        // FB branch divides by an ordinary PWM period that may be zero here.
        wrapDSIUpdateCache(controller,fb,path);return;
    }
    FunctionCast(wrapDSIGetCRTC,callbackXE->orgDSICache[1])(controller,fb,path);
}

bool XE::processDisplay13DSIBoot(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size) {
    const char *symbol="__ZN31AppleIntelFramebufferController13probeBootPipeEPbPN17AppleIntelPortHAL3DDIE";
    const uint8_t entry[]={0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x50,0x49,0x89};
    // setupBootDisplay consumes the returned pipe, builtin bool and DDI before
    // allocating the real native path. Do not replace that allocation with a
    // fabricated path. Its DSI cache/stop adapters remain separate prerequisites.
    const uint8_t call[]={0xE8,0xA7,0x1D,0x00,0x00};
    if(!display13FramebufferRequested || size<=0x455E8)return false;
    const auto fn=patcher.solveSymbol<mach_vm_address_t>(index,symbol,address,size);patcher.clearError();
    if(fn!=address+0x453D6 || memcmp(reinterpret_cast<void *>(fn),entry,sizeof(entry)) ||
       memcmp(reinterpret_cast<void *>(address+0x4362A),call,sizeof(call)))return false;
    KernelPatcher::RouteRequest route(symbol,wrapDSIBootProbe,orgDSIBootProbe);
    const bool ready=patcher.routeMultiple(index,&route,1,address,size);patcher.clearError();return ready;
}

uint32_t XE::wrapDSIBootProbe(IOService *controller,bool *builtin,uint32_t *ddi) {
    auto self=callbackXE;
    if(!self->adlnOutputWiring.dsi)
        return FunctionCast(wrapDSIBootProbe,self->orgDSIBootProbe)(controller,builtin,ddi);
    // Failure must not leak an old builtin/DDI result to setupBootDisplay.
    if(builtin)*builtin=false;if(ddi)*ddi=UINT32_MAX;
    auto &c=display13FBPower;
    if(!self->dsiBootProbeReady || display13Offline || !c.lock || !controller ||
       controller->getMetaClass()->getClassSize()<0x1C20 ||
       !__atomic_load_n(&self->dsiResourcesReady,__ATOMIC_ACQUIRE))return 0xFFFF;
    IOLockLock(c.lock);Display13FBBootIO io{c.map};
    auto port=c.dsiPort;
    const auto config=port && port->getMetaClass()->getClassSize()>=0x6B0 ?
        Display13FBMemory::field<uint32_t *>(port,0x548) : nullptr;
    const bool valid=c.map && self->adlnOutputWiring.dsi==1 && controller==c.controller &&
        controller==self->adlnTopologyController && c.transcoders.dsi0Pipe==0 &&
        !c.memoryFaulted && !c.clockFaulted && !c.bridge.state.faulted && !c.bridge.state.suspended &&
        c.access && Display13FBTopology::bound(self->adlnPlatform,config,0) &&
        self->adlnOutputWiring.matches(config) && config[0]==0 &&
        Display13FBMemory::field<uint32_t>(port,0x120)==0 &&
        Display13FBMemory::field<uint32_t>(port,0x550)==1 &&
        Display13FBMemory::field<void *>(port,0x578)==c.access &&
        self->dsiBoot.complete() && c.bootDSI.sameSource(self->dsiBoot.source) &&
        c.bridge.outputHeld(io,0,0) && XELP::DSI::bootUnchanged(io,self->dsiBoot,xelpMemory);
    if(valid){if(builtin)*builtin=true;if(ddi)*ddi=0;}
    IOLockUnlock(c.lock);return valid?0U:0xFFFFU;
}

// The Display13 native Mode hook has one owner for TC, Combo and DSI.
// Caller must have installed the source/mapping and native power references at
// the adoption boundary. A board record or firmware-on bits alone never admit.
uint32_t XE::setDSIPortMode(OSObject *port,uint32_t wanted) {
    auto self=callbackXE;auto &c=display13FBPower;
    if(!self->display13FBTCHooksReady || !self->display13TCBaseMode || !c.lock ||
       !port || port->getMetaClass()->getClassSize()<0x6B0)return kIOReturnNotReady;
    // Mode zero must be connected to an actual DSI stop/cleanup transaction.
    // Reject it for now, including when the native caller asks only for reset.
    if(wanted!=1)return kIOReturnUnsupported;
    IOLockLock(c.lock);
    auto config=Display13FBMemory::field<uint32_t *>(port,0x548);
    const auto previous=Display13FBMemory::field<uint32_t>(port,0x550);
    const bool bound=self->adlnOutputWiring.dsi==1 && self->adlnOutputWiring.matches(config) &&
        config[0]==0 && Display13FBTopology::bound(self->adlnPlatform,config,0) &&
        c.controller && c.controller==self->adlnTopologyController && c.access &&
        Display13FBMemory::field<void *>(port,0x578)==c.access &&
        Display13FBMemory::field<uint32_t>(port,0x120)==0 &&
        c.transcoders.dsi(0) && c.bootDSI.complete() && c.bootDSI.identity.pipe==0 &&
        c.bootDSI.identity.phy==0 && c.bootDSI.identity.transcoder==0 &&
        (!c.dsiPort || c.dsiPort==port) && previous<=1 &&
        !c.memoryFaulted && !c.clockFaulted && !c.bridge.state.faulted;
    Display13FBBootIO io{c.map};
    const bool ready=bound && c.bridge.outputHeld(io,0,0) && XELP::DSI::sourceUnchanged(io,c.bootDSI);
    uint32_t result=kIOReturnNotReady;
    if(ready) {
        // Exact donor base setPortMode(1) only records port+0x550. The HAL
        // setter and mode0's reset callback must never run on this path.
        result=reinterpret_cast<uint32_t (*)(OSObject *,uint32_t)>(self->display13TCBaseMode)(port,1);
        if(result==kIOReturnSuccess && Display13FBMemory::field<uint32_t>(port,0x550)!=1)result=kIOReturnNotReady;
        if(result==kIOReturnSuccess && !c.dsiPort){port->retain();c.dsiPort=port;}
    }
    IOLockUnlock(c.lock);return result;
}

// Called only after the real PCI/workloop IRQ source and native memory have
// been qualified. Keep the FB mutex across mode publication; never call the
// native timing setter or registry code with the display-owner lock held.
bool XE::adoptDSIBootPath(IOService *fb,OSObject *path) {
    // G14: a stopped heartbeat window forbids adopt outright; the
    // verdict in the receipt is the conclusion, IRQ already off.
    if(__atomic_load_n(&dsiGateHeartbeatStopped,__ATOMIC_ACQUIRE))
        return false;
    // G13: adopt is L1; at L0 return benignly before any scope or
    // qualification, latching nothing (G10 fallback replication).
    // G14 strict target identity.
    const bool gateTarget=fb && fb->getMetaClass()->getClassSize()>=0x4B90 &&
        dsiGateStrictTarget(fb,path);
    if(!dsiGateEnter(XELP::DSI::Gate::Adopt,gateTarget))return false;
    auto &c=display13FBPower;auto &irq=display13FBIRQ;
    if(!c.lock || !fb || !path || fb->getMetaClass()->getClassSize()<0x4B90 ||
       path->getMetaClass()->getClassSize()<0x3730)return false;
    DSIModeScope scope(fb);if(!scope.lock)return false;
    const auto qualified=[&]() {
        if(adlnOutputWiring.dsi!=1 || !dsiResourcesReady || !dsiCacheHooksReady || !dsiBootProbeReady ||
           display13Offline || !c.map || !c.power || !c.controller || c.controller!=adlnTopologyController ||
           c.pipe[0].memoryFramebuffer!=fb || c.memoryFaulted || c.clockFaulted ||
           c.bridge.state.faulted || c.bridge.state.suspended || c.transcoders.dsi0Pipe!=0 || !irq.lock ||
           !Display13Power::objectAssociations(c.power,0x80,c.controller,0x1C20))return false;
        const auto binding=adlnInspectPathBinding(fb,path,adlnPlatform,adlnOutputWiring);
        if(binding.status!=TGLFBBinding::Status::Complete || binding.pipe!=0 || binding.ddi!=0 ||
           Display13FBMemory::field<OSObject *>(path,0x3648)!=c.dsiPort || !c.dsiPort ||
           Display13FBMemory::field<uint32_t>(c.dsiPort,0x550)!=1 ||
           Display13FBMemory::field<uint32_t>(path,0x3644)!=2 ||
           Display13FBMemory::field<uintptr_t>(fb,0x4348) ||
           !Display13FBMemory::field<uint8_t>(fb,0x44DE) || !Display13FBMemory::field<uint8_t>(fb,0x1E7))return false;
        Display13FBBootIO io{c.map};
        if(!c.bridge.outputHeld(io,0,0) || !dsiBoot.complete() ||
           !c.bootDSI.sameSource(dsiBoot.source) || !XELP::DSI::bootUnchanged(io,dsiBoot,xelpMemory))return false;
        const auto memory=display13FBInspectMemory(fb,true,0,false);
        if(memory.status!=Display13FBMemory::Status::Complete || memory.control!=dsiBoot.control ||
           memory.stride!=dsiBoot.stride || memory.size!=dsiBoot.size || memory.surface!=dsiBoot.surface)return false;
        const auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        const bool enabled=irq.controller==c.controller && (irq.admittedPipes&1) && !irq.quiescing &&
            irq.state.begun && irq.state.enabled && !irq.state.faulted && irq.state.transcoders.dsi0Pipe==0;
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);return enabled;
    };
    IOLockLock(c.lock);const bool before=qualified();IOLockUnlock(c.lock);
    bool ready=before && bindDSIFixedMode(fb,dsiProfile);
    IOLockLock(c.lock);
    ready=ready && qualified();
    if(ready) {
        const auto key=reinterpret_cast<uintptr_t>(path);
        ready=c.bridge.bootAdopted ? c.bridge.bootPath==key :
            c.bridge.adoptBootPath(key,0,0).status==Display13Power::Status::Complete;
        ready=ready && Display13Power::publishObject(c.bridge,c.power,0x80,c.controller,0x1C20);
    }
    if(!ready) {
        // The setter may already have published its raw array pointer. Retain
        // all backing/objects until stop; only withdraw mode readiness here.
        if(dsiModeTarget(fb))dsiFixedMode.ready=false;
        adlnFault(c.memoryFaulted,__LINE__);
    }
    IOLockUnlock(c.lock);
    if(!ready && dsiModeTarget(fb))fb->setProperty("WEXDSIFixedModeReady",false);
    if(ready)dsiGateComplete(XELP::DSI::Gate::Adopt,gateTarget);
    else dsiGateFail(XELP::DSI::Gate::Adopt,before?2:1,gateTarget);
    return ready;
}

// Called outside the owner lock, before native engine/probe/IRQ users start.
// The lock order matches clock clients: Combo clock -> display owner -> IRQ.
// Failure retains any already acquired boot power references for cleanup.
bool XE::bindDSIResources(IOService *controller) {
    auto &c=display13FBPower;auto &clock=comboClockTransaction;auto &irq=display13FBIRQ;
    // G8 bind receipt (WEXDSIBindReceipt, 48x uint64). Diagnostic only:
    // every sub-condition below is the production expression, evaluated in
    // the original short-circuit order and recorded verbatim; recording
    // never changes a decision and adds no register writes. Published only
    // with no bind locks held. 2 = not evaluated (earlier term failed),
    // 99 = section not reached.
    // [0]=1 version [1]=calls [2]=entryFail (0 none 1 controller null
    // 2 classSize 3 irqReady 4 writerHooks 5 clock.lock 6 c.lock)
    // [3]=controller classSize [4]=display13FBIRQReady
    // [5]=dsiNativeWriterHooksReady [6]=clock.lock!=0 [7]=c.lock!=0
    // [8]=owned [9]=ownedFirstFail (0 none 1 wiring.dsi!=1 2 profile
    // invalid 3 boot incomplete 4 c.controller!=controller
    // 5 controller!=topology 6 clock.thread 7 dsiResourcesReady already
    // 8 dsi0Pipe!=MAX 9 engineEnabled 10 dbuf.begun 11 memoryFaulted
    // 12 clockFaulted 13 outputHeld 14 bootUnchanged)
    // [10]=wiring.dsi [11]=profile.valid [12]=boot.complete
    // [13]=c.controller==controller [14]=controller==topology
    // [15]=clock.thread!=0 [16]=dsiResourcesReady [17]=c.dsi0Pipe
    // [18]=engineEnabled [19]=dbuf.begun [20]=memoryFaulted
    // [21]=clockFaulted [22]=pipeHeld [23]=ddiHeld [24]=bootUnchanged
    // [25..28]=unchangedFailure sub/reg/expected/observed
    // [29]=irqLock!=0 [30]=irqPreFail (99 not reached; 0 none
    // 1 irq.controller 2 handlers 3 softwareHandlers 4 quiescing
    // 5 admittedPipes 6 irq dsi0Pipe!=MAX 7 begun 8 enabled 9 faulted)
    // [31]=irq.controller!=0 [32]=handlers [33]=softwareHandlers
    // [34]=quiescing [35]=admittedPipes [36]=irq dsi0Pipe
    // [37]=irq begun|enabled<<1|faulted<<2
    // [38]=retain (0 not called 1 called-false 2 called-true)
    // [39]=boot PLL identity [40]=snapshot mux[0]
    // [41]=snapshot enable[0]|enable[1]<<32
    // [42]=snapshot valid|selected(phy0)<<8|peers(phy0)<<16
    // [43]=allocation binding[0..2] bytes|external-nonzero bits<<24
    // [44]=prepareGGTT (0 not called 1 called-false 2 called-true)
    // [45]=final ready [46]=dsiResourcesReady after
    // [47]=stage (1 entry 2 owned 3 irq section 4 retain 5 ggtt 6 bound
    // 7 final)
    auto &r=dsiBindReceipt;
    const uint64_t calls=r[1]+1;
    for(auto &word:r)word=0;
    r[1]=calls;r[47]=1;
    r[22]=r[23]=r[24]=2;r[30]=99;
    r[3]=controller ? controller->getMetaClass()->getClassSize() : 0;
    r[4]=display13FBIRQReady;r[5]=dsiNativeWriterHooksReady;
    r[6]=clock.lock!=nullptr;r[7]=c.lock!=nullptr;
    r[2]=!controller?1:r[3]<0x1C20?2:!display13FBIRQReady?3:
        !dsiNativeWriterHooksReady?4:!clock.lock?5:!c.lock?6:0;
    if(r[2]){publishDSIBindReceipt();return false;}
    IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
    struct IO : Display13FBBootIO {
        explicit IO(IOMemoryMap *map):Display13FBBootIO{map} {}
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x42084 && readable(reg))
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
    } io{c.map};
    r[47]=2;
    r[10]=adlnOutputWiring.dsi;r[11]=dsiProfile.valid();r[12]=dsiBoot.complete();
    r[13]=c.controller==controller;r[14]=controller==adlnTopologyController;
    r[15]=clock.thread!=0;r[16]=dsiResourcesReady;r[17]=c.transcoders.dsi0Pipe;
    r[18]=c.engineEnabled;r[19]=c.dbuf.begun;
    r[20]=c.memoryFaulted;r[21]=c.clockFaulted;
    bool owned=adlnOutputWiring.dsi==1 && dsiProfile.valid() && dsiBoot.complete() &&
        c.controller==controller && controller==adlnTopologyController && !clock.thread &&
        !dsiResourcesReady && c.transcoders.dsi0Pipe==UINT32_MAX &&
        !c.engineEnabled && !c.dbuf.begun && !c.memoryFaulted && !c.clockFaulted;
    if(owned) {
        r[22]=c.bridge.pipeHeld(io,0);r[23]=c.bridge.ddiHeld(io,0);
        owned=r[22] && r[23];
    }
    if(owned) {
        XELP::DSI::UnchangedFailure failure;
        r[24]=XELP::DSI::bootUnchangedDetail(io,dsiBoot,xelpMemory,&failure);
        r[25]=failure.sub;r[26]=failure.reg;
        r[27]=failure.expected;r[28]=failure.observed;
        owned=r[24]!=0;
    }
    r[8]=owned;
    r[9]=adlnOutputWiring.dsi!=1?1:!dsiProfile.valid()?2:!dsiBoot.complete()?3:
        c.controller!=controller?4:controller!=adlnTopologyController?5:
        clock.thread?6:dsiResourcesReady?7:c.transcoders.dsi0Pipe!=UINT32_MAX?8:
        c.engineEnabled?9:c.dbuf.begun?10:c.memoryFaulted?11:c.clockFaulted?12:
        !(r[22]==1 && r[23]==1)?13:r[24]!=1?14:0;
    auto irqLock=Display13FBMemory::field<IOSimpleLock *>(controller,0x90);
    r[29]=irqLock!=nullptr;
    bool ready=false;
    if(owned && irqLock) {
        r[47]=3;
        XELPComboClock::ClockSnapshot snapshot;snapshot.layout=XELPComboClock::Layout::Display13;
        snapshot.mux[0]=io.read(0x164280);
        for(unsigned p=0;p<snapshot.pllCount();++p)snapshot.enable[p]=io.read(0x46010+4*p);
        r[39]=dsiBoot.source.identity.pll;r[40]=snapshot.mux[0];
        r[41]=uint64_t(snapshot.enable[0])|(uint64_t(snapshot.enable[1])<<32);
        r[42]=uint64_t(snapshot.valid())|
            (uint64_t(snapshot.selected(XELPComboClock::Port(0)))<<8)|
            (uint64_t(snapshot.peers(XELPComboClock::Port(0)))<<16);
        r[43]=uint64_t(clock.allocation.binding[0])|
            (uint64_t(clock.allocation.binding[1])<<8)|
            (uint64_t(clock.allocation.binding[2])<<16)|
            (uint64_t(clock.allocation.external[0]!=0)<<24)|
            (uint64_t(clock.allocation.external[1]!=0)<<25)|
            (uint64_t(clock.allocation.external[2]!=0)<<26);
        const auto saved=IOSimpleLockLockDisableInterrupt(irqLock);
        r[31]=irq.controller!=nullptr;r[32]=irq.handlers;
        r[33]=irq.softwareHandlers;r[34]=irq.quiescing;
        r[35]=irq.admittedPipes;r[36]=irq.state.transcoders.dsi0Pipe;
        r[37]=uint64_t(irq.state.begun)|(uint64_t(irq.state.enabled)<<1)|
            (uint64_t(irq.state.faulted)<<2);
        r[30]=irq.controller?1:irq.handlers?2:irq.softwareHandlers?3:
            irq.quiescing?4:irq.admittedPipes?5:
            irq.state.transcoders.dsi0Pipe!=UINT32_MAX?6:irq.state.begun?7:
            irq.state.enabled?8:irq.state.faulted?9:0;
        if(!r[30]) {
            r[47]=4;
            // G9: certified dual-link profile (transport=1) shares the
            // boot PLL between DSI0/DSI1; admit exactly that peer shape.
            const bool retained=clock.allocation.retain(0,dsiBoot.source.identity.pll,reinterpret_cast<uintptr_t>(controller),snapshot,dsiProfile.transport==1);
            r[38]=retained?2:1;
            if(retained) {
                // Native X/Y tiled scanout and every external output use GGTT.
                // The live DSI GOP is linear, so this shared mode can be prepared
                // without disabling its plane. Retain PLL/power on any failure.
                r[47]=5;
                const bool prepared=XELP::DSI::prepareGGTT(io,dsiBoot,xelpMemory,dsiGGTT);
                r[44]=prepared?2:1;
                if(prepared) {
                    c.clippedDSIBootSize=dsiBoot.clipped ? dsiBoot.size : 0;
                    c.bootDSI=dsiBoot.source;c.transcoders.dsi0Pipe=0;
                    irq.state.transcoders=c.transcoders;irq.base=c.map->getVirtualAddress();irq.lock=irqLock;
                    __atomic_store_n(&irq.admittedPipes,1U,__ATOMIC_RELEASE);
                    __atomic_store_n(&irq.controller,controller,__ATOMIC_RELEASE);
                    __atomic_store_n(&dsiResourcesReady,true,__ATOMIC_RELEASE);ready=true;
                    r[47]=6;
                } else adlnFault(c.memoryFaulted,__LINE__);
            }
        }
        IOSimpleLockUnlockEnableInterrupt(irqLock,saved);
    }
    // External hotplug may request a different CDCLK divider. Prepare it
    // before native display users start; this is not an opt-in host trial.
    // G10: dual-link adopt-preserve (transport=1) must skip this entirely:
    // preparation drives the single-link restart probe, whose plan is
    // invalid for dual-link by design, and external CDCLK is not required
    // for the internal panel. Equivalent to panel-only for this step only;
    // global dsiPanelOnly semantics are unchanged.
    bool prepareExternalClock=false;
    if(ready && dsiProfile.transport==0 && !dsiPanelOnly && Display13FBTopology::multiOutputWiring(adlnOutputWiring)) {
        const auto current=Display13Clock::read(io,display13ClockVariant());
        ready=current.status==Display13Clock::Status::Complete;
        prepareExternalClock=ready && current.nativeHz()!=current.nativeMaxHz();
    }
    IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
    r[45]=ready;r[46]=dsiResourcesReady;publishDSIBindReceipt();
    if(ready)dsiPublishIRQLive();
    if(ready && dsiCommandTest)ready=probeDSICommands(controller);
    // G10: panel/host/60Hz test arguments are single-link restart trials;
    // on dual-link they are explicitly not run and must not pull bind down.
    if(ready && dsiProfile.transport==0 && (dsiPanelTest || prepareExternalClock || dsi60HzClockKHz))ready=probeDSIPanel(controller,prepareExternalClock);
    if(ready) {
        IOLockLock(c.lock);
        using Light=XELP::DSI::Backlight;
        if(dsiBacklight.capture(dsiProfile,io.read(Light::Control),io.read(Light::Period),io.read(Light::Duty))) {
            *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+0xE58)=dsiBacklight.requested;
            *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+0xE60)=dsiBacklight.pwm.period;
        }
        IOLockUnlock(c.lock);publishDSIBacklight();
    }
    r[45]=ready;r[46]=dsiResourcesReady;r[47]=7;publishDSIBindReceipt();
    return ready;
}
