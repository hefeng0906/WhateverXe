// Native writer admission, brightness, display power and path retirement.
// Included only by kern_xe.cpp; retains its private owners and lock ordering.

// Caller holds the native FB mutex through the admitted writer. quiesce uses
// the same mutex, so a stop cannot interleave after this check. This is one
// update boundary, not a certificate for other native writers or Session Stop.
bool XE::dsiNativeUpdateAllowed(IOService *fb) {
    if(!callbackXE->adlnOutputWiring.dsi)return true;
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return false;
    const auto path=Display13FBMemory::singlePath<OSObject *>(fb);
    if(!dsiLifecycleTarget(fb,path))return true;
    auto &c=display13FBPower;if(!c.lock || dsiFixedMode.changingThread || dsiFixedMode.presentationFault)return false;
    IOLockLock(c.lock);
    const bool ready=(!dsiPendingTarget(fb) || (dsiPublishedTarget(fb) && dsiPendingBacking.modeReady)) && !callbackXE->dsiStopAttempted && callbackXE->dsiResourcesReady &&
        !c.memoryFaulted && !c.clockFaulted && !c.bridge.state.faulted && !c.bridge.state.suspended &&
        !c.dbuf.faulted && !c.watermarkFaulted && c.pipe[0].memoryFramebuffer==fb && !c.pipe[0].destroyingPath &&
        c.transcoders.dsi0Pipe==0 && path && path->getMetaClass()->getClassSize()>=0x3730 &&
        Display13FBMemory::field<IOService *>(fb,0x1D0)==c.controller &&
        Display13FBMemory::field<IOService *>(path,0x32B0)==fb && Display13FBMemory::field<uint32_t>(path,0x3640)==0 &&
        Display13FBMemory::field<uint32_t>(path,0x3644)==2 && c.dsiPort && c.dsiPort->getMetaClass()->getClassSize()>=0x580 &&
        Display13FBMemory::field<OSObject *>(path,0x3648)==c.dsiPort && Display13FBMemory::field<uint32_t>(c.dsiPort,0x550)==1;
    IOLockUnlock(c.lock);return ready;
}

// Owner lock held. DSI reserves pipe A even after its mapping is
// withdrawn. Late shared callbacks must not revive it or fault peer outputs.
// An unbound/ambiguous callback cannot establish a different output owner.
bool XE::dsiSharedWriterStopped(IOService *fb,unsigned pipe) {
    return callbackXE->adlnOutputWiring.dsi && ((dsiPendingTarget(fb) && !dsiPendingBacking.modeReady) ||
        (callbackXE->dsiStopAttempted && (pipe==0 || pipe>=3 || dsiModeTarget(fb))));
}

// Cursor image/state bodies can wait for a frame, so do not extend their
// native FB-lock intervals. Count admitted DSI calls instead. Stop takes the
// same FB mutex before testing the count and cannot start until it is zero.
int XE::beginDSINativeWriter(IOService *controller,IOService *fb) {
    return beginDSINativeWriterKind(controller,fb,3,0);
}
// G23b: kind/caller recorded for the writer-source receipt
// (0 cursor image, 1 cursor state, 2 transaction, 3 other).
// Token encodes the kind so end() decrements the same bucket;
// admission semantics are unchanged.
int XE::beginDSINativeWriterKind(IOService *controller,
        IOService *fb,uint32_t kind,uintptr_t caller) {
    if(!callbackXE->adlnOutputWiring.dsi)return 0;
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return -1;
    DSIModeScope scope(fb);if(!scope.lock)return -1;
    if(!dsiLifecycleTarget(fb,Display13FBMemory::singlePath<OSObject *>(fb)))return 0;
    if(!callbackXE->dsiNativeWriterHooksReady || !dsiNativeUpdateAllowed(fb))return -1;
    auto &c=display13FBPower;IOLockLock(c.lock);
    const bool admitted=controller==c.controller && c.dsiNativeWriters!=UINT32_MAX;
    if(admitted) {
        ++c.dsiNativeWriters;
        dsiWriterEnterLocked(kind,caller);
    }
    IOLockUnlock(c.lock);
    return admitted ? int(10+(kind>3?3:kind)) : -1;
}

void XE::endDSINativeWriter(int token) {
    if(token<10 || token>13)return;
    auto &c=display13FBPower;IOLockLock(c.lock);
    if(c.dsiNativeWriters) {
        --c.dsiNativeWriters;
        dsiWriterExitLocked(uint32_t(token-10));
    } else adlnFault(c.memoryFaulted,__LINE__);
    IOLockUnlock(c.lock);
}

// G14 strict gate target identity. Unlike dsiLifecycleTarget (a
// fail-closed safety predicate that treats damaged/ambiguous objects
// as DSI so they cannot escape into native writers), the graded gate
// must never intercept or record a peer. Bound identity is decisive
// on its own: the fixed-mode/pending-backing FB or the retained
// pipe0 memory FB is the DSI owner even if its path fields are
// damaged (damage does not turn the panel into a peer). Early
// actions (adopt/fixed-mode/scanout before binding completes) fall
// back to boot identity: FB index 0, unless the path positively
// identifies another pipe/port (pipe != 0, port != retained dsiPort,
// or port DDI != 0 before binding), which proves a peer. An FB with
// index > 0 that is not bound is always a peer for gate purposes.
bool XE::dsiGateStrictTarget(IOService *fb,OSObject *path) {
    auto &c=display13FBPower;
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return false;
    if(callbackXE->adlnOutputWiring.dsi!=1)return false;
    if(dsiModeTarget(fb) || dsiPendingTarget(fb) ||
       __atomic_load_n(&c.pipe[0].memoryFramebuffer,__ATOMIC_ACQUIRE)==fb)
        return true;
    if(Display13FBMemory::field<uint32_t>(fb,0x1DC))return false;
    if(path && path->getMetaClass()->getClassSize()>=0x3730) {
        if(Display13FBMemory::field<uint32_t>(path,0x3640))return false;
        auto port=Display13FBMemory::field<OSObject *>(path,0x3648);
        if(port && port->getMetaClass()->getClassSize()>=0x580) {
            if(c.dsiPort) {
                if(port!=c.dsiPort)return false;
            } else if(Display13FBMemory::field<uint32_t>(port,0x120))
                return false;
        }
    }
    return true;
}
// G13 L4/L5: flip/cursor/gamma org transactions are no-op successes
// retaining the GOP surface (backing/mode/flip are the suspected
// no-fallback waits). Stage66 (configured L6) admits the flip org
// call only: wrapDSIFlipTransaction skips the noop branch when
// flipReleased, while gamma/csc wrappers still return the
// noop success before their FlipOrg check, so they stay held.
// Stage87 (configured L9, panel lit): cursor wrappers likewise
// skip noop when cursorReleased, admitting hwSetCursorImage/
// State org; gamma/csc stay held for stage89 formalization.
// G14: the effective level is capped at L2, so the noop branch is
// unreachable in this round; it is retained for the later unlock
// and now requires the strict DSI identity (peers keep org and are
// never recorded as gate targets).
bool XE::dsiGateNoopTarget(IOService *fb) {
    return callbackXE->dsiGateDual() && callbackXE->adlnOutputWiring.dsi &&
        ((callbackXE->dsiGateEffectiveLevel()>=4 &&
          callbackXE->dsiGateEffectiveLevel()<6) ||
         callbackXE->dsiGateAcceptedReleased()) &&
        fb && fb->getMetaClass()->getClassSize()>=0x4B90 &&
        dsiGateStrictTarget(fb,Display13FBMemory::singlePath<OSObject *>(fb));
}
bool XE::dsiGateFlipOrg(IOService *fb) {
    if(!callbackXE->dsiGateDual() || !callbackXE->adlnOutputWiring.dsi ||
       !fb || fb->getMetaClass()->getClassSize()<0x4B90)
        return true;
    return callbackXE->dsiGateEnter(XELP::DSI::Gate::FlipOrg,
        dsiGateStrictTarget(fb,Display13FBMemory::singlePath<OSObject *>(fb)));
}

// Stage87 cursor receipt dsiG99Cursor (32 words): [0]=1
// [1]=imgCalls|imgOrg<<32 [2]=stateCalls|stateOrg<<32
// [3]=imgLastResult|stateLastResult<<32
// [4]=lastX|lastY<<32 (int32 pair) [5]=visible|commit<<8|
// noopImg<<16|noopState<<32 [6]=cursorRegPre(0x70080)|
// cursorRegPost<<32 [7]=gammaWritesAtLastCursor|flipSeq<<32
// [8..15]=gamma reopen flip-seq ring (latest 8, from Phys
// gammaWrites growth sampled per flip in dsiG99ColorBypass
// companion dsiG99GammaRing) [16]=ringHead|ringTotal<<32
// Stage88 cursor kick: [17]=kickAttempts|kickWrites<<32
// [18]=lastKickFlipSeq|lastKickStateOrg<<32
// [19]=firstKickFlipSeq [20..31]=spare.
// Org counts increment only on admitted org.
__attribute__((noinline)) void XE::dsiG99CursorSample(bool post) {
    struct IO:Display13FBBootIO {IO(IOMemoryMap *m):Display13FBBootIO{m}{}}
        io{display13FBPower.map};
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403 ||
       !io.readable(0x70080))return;
    uint64_t *r=dsiG99Cursor;
    const uint32_t v=io.read(0x70080);
    uint64_t w=__atomic_load_n(&r[6],__ATOMIC_RELAXED);
    w=post ? (w&0xFFFFFFFFULL)|(uint64_t(v)<<32)
           : (w&0xFFFFFFFF00000000ULL)|v;
    __atomic_store_n(&r[6],w,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}
uint32_t XE::wrapDSICursorImage(IOService *controller,IOService *fb,void *info) {
    uint64_t *r=callbackXE->dsiG99Cursor;
    __atomic_store_n(&r[0],1,__ATOMIC_RELAXED);
    __atomic_add_fetch(&r[1],1,__ATOMIC_RELAXED);
    if(dsiGateNoopTarget(fb) && !callbackXE->dsiGateCursorReleased()) {
        __atomic_add_fetch(&r[5],1ULL<<16,__ATOMIC_RELAXED);
        callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopCursorImage);
        return kIOReturnSuccess;}
    if(!dsiGateFlipOrg(fb))return kIOReturnNotReady;
    const int token=beginDSINativeWriterKind(controller,fb,0,reinterpret_cast<uintptr_t>(__builtin_return_address(0)));if(token<0)return kIOReturnNotReady;
    callbackXE->dsiG99CursorSample(false);
    __atomic_add_fetch(&r[1],1ULL<<32,__ATOMIC_RELAXED);
    const auto result=FunctionCast(wrapDSICursorImage,callbackXE->orgDSICursor[0])(controller,fb,info);
    callbackXE->dsiG99CursorSample(true);
    uint64_t w=__atomic_load_n(&r[3],__ATOMIC_RELAXED);
    __atomic_store_n(&r[3],(w&0xFFFFFFFF00000000ULL)|result,__ATOMIC_RELAXED);
    __atomic_store_n(&callbackXE->dsiGateDirty,1U,__ATOMIC_RELEASE);
    endDSINativeWriter(token);return result;
}

uint32_t XE::wrapDSICursorState(IOService *controller,IOService *fb,int32_t x,int32_t y,bool visible,bool commit) {
    uint64_t *r=callbackXE->dsiG99Cursor;
    __atomic_store_n(&r[0],1,__ATOMIC_RELAXED);
    __atomic_add_fetch(&r[2],1,__ATOMIC_RELAXED);
    if(dsiGateNoopTarget(fb) && !callbackXE->dsiGateCursorReleased()) {
        __atomic_add_fetch(&r[5],1ULL<<32,__ATOMIC_RELAXED);
        callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopCursorState);
        return kIOReturnSuccess;}
    if(!dsiGateFlipOrg(fb))return kIOReturnNotReady;
    const int token=beginDSINativeWriterKind(controller,fb,1,reinterpret_cast<uintptr_t>(__builtin_return_address(0)));if(token<0)return kIOReturnNotReady;
    __atomic_add_fetch(&r[2],1ULL<<32,__ATOMIC_RELAXED);
    const auto result=FunctionCast(wrapDSICursorState,callbackXE->orgDSICursor[1])(controller,fb,x,y,visible,commit);
    __atomic_store_n(&r[4],uint64_t(uint32_t(x))|
        (uint64_t(uint32_t(y))<<32),__ATOMIC_RELAXED);
    uint64_t w=__atomic_load_n(&r[5],__ATOMIC_RELAXED);
    __atomic_store_n(&r[5],(w&~0xFFFFULL)|(visible?1:0)|
        (commit?0x100:0),__ATOMIC_RELAXED);
    w=__atomic_load_n(&r[3],__ATOMIC_RELAXED);
    __atomic_store_n(&r[3],(w&0xFFFFFFFFULL)|
        (uint64_t(result)<<32),__ATOMIC_RELAXED);
    const uint64_t gw=__atomic_load_n(&callbackXE->dsiG99Phys[1],
        __ATOMIC_RELAXED)>>32;
    __atomic_store_n(&r[7],gw|(callbackXE->dsiG75FlipSeq<<32),
        __ATOMIC_RELAXED);
    // Stage91 (90A base): cursor kick removed. bit29 periodic alone
    // pushes cursor surface; kickAttempts [17] stays 0.
    __atomic_store_n(&callbackXE->dsiGateDirty,1U,__ATOMIC_RELEASE);
    endDSINativeWriter(token);return result;
}

// Transaction bodies may wait and may call armUpdate, cursor or color hooks.
// Count the complete body without changing its native lock/wait intervals.
int XE::beginDSIFramebufferWriter(IOService *fb) {
    if(!callbackXE->adlnOutputWiring.dsi)return 0;
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return -1;
    return beginDSINativeWriterKind(Display13FBMemory::field<IOService *>(fb,0x1D0),fb,2,reinterpret_cast<uintptr_t>(__builtin_return_address(0)));
}


// Stage75 record-only plane/DSI snapshot around admitted org flips.
// slot0=first, slot1=latest power-of-two seq. Layout dsiG75Plane:
// [0]=1 [1]=validMask|captures<<8 [2..3]=slot0 meta
// (seq|result<<32, ms|flags<<32) [4..17]=slot0 pre packed pairs
// [18..31]=slot0 post [32..33]=slot1 meta [34..47]=slot1 pre
// [48..61]=slot1 post [62..63]=spare. Register order (28):
// CTL STRIDE POS SIZE SURF OFFSET SURFLIVE COLOR CURSOR PIPECONF
// PIPECONF_A PIPECONF_C SRCSZ FRAMECOUNT FUNC_A SECONDARY_A
// FRMCTL_A TRANSPORT_A LINK_A FUNC_C SECONDARY_C FRMCTL_C
// TRANSPORT_C LINK_C SPLITTER SPLITTER1 UTILPIN UTILPIN2.
// C-bank regs are A+0x800 derived (74 verified command bank).
__attribute__((noinline)) void XE::dsiG75Capture(unsigned slot,bool post) {
    auto *xe=this;
    static const uint32_t regs[28]={0x70180,0x70188,0x7018C,0x70190,
        0x7019C,0x701A4,0x701AC,0x701CC,0x70080,0x70008,0x7B008,
        0x7B808,0x6001C,0x70040,0x6B400,0x6B404,0x6B034,0x6B030,
        0x6B094,0x6BC00,0x6BC04,0x6B834,0x6B830,0x6B894,0x78000,
        0x78004,0x48400,0x48408};
    Display13FBBootIO io{display13FBPower.map};
    const bool wells=io.readable(0x45404) &&
        (io.read(0x45404)&0x403)==0x403;
    uint64_t *dst=&xe->dsiG75Plane[slot?34:4]+(post?14:0);
    for(unsigned i=0;i<28;i+=2) {
        const uint32_t a=wells&&io.readable(regs[i])?io.read(regs[i]):UINT32_MAX;
        const uint32_t b=wells&&io.readable(regs[i+1])?io.read(regs[i+1]):UINT32_MAX;
        __atomic_store_n(&dst[i/2],uint64_t(a)|(uint64_t(b)<<32),__ATOMIC_RELAXED);
    }
    if(wells) {
        uint64_t v=__atomic_load_n(&xe->dsiG75Plane[1],__ATOMIC_RELAXED);
        v|=1ULL<<(slot*2+(post?1:0));
        __atomic_store_n(&xe->dsiG75Plane[1],v,__ATOMIC_RELAXED);
    }
    __atomic_store_n(&xe->dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage115: base 101 restored (110 C-port periodic removal
// falsified: syncCAlreadyOff=1350, postC bit29=0, flicker
// unchanged, dual-link sync closed). Guard asserts periodic
// bit29 on both ports as 91/101. Single variable vs 101 is
// bklt async send (sendDSIBkltLevel below), not in this guard.
// Shape guard (x&0x5FFFFFFE)==0 per port, flipSeq<1800 boot
// window, steady state read-only. No manual bit31, no cursor
// kick, no PPS/depth write.
// Receipt: Plane[62]=first C-write pre|post<<32,
// Plane[63]=writesTotal|checks<<32 (76 continuity);
// Hs spare [23]=checks|writesA<<32,
// [24]=writesC|shapeFails<<32, [25]=firstPreA|firstPreC<<32,
// [26]=firstPostA|firstPostC<<32, [27]=latestPreA|latestPreC<<32,
// [28]=latestPostA|latestPostC<<32, [29]=readOnlyChecks.
// BkltReceipt [24]=latestPreA|preC<<32
// [25]=latestPostA|postC<<32 (irq State, flush-only);
// [21..23] are bklt counters (dsiBkltTick).
// IRQ/flipSeq words [13..22][30][31] filled at flush (boot.inc).
__attribute__((noinline)) void XE::dsiG76FrmctlGuard() {
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B034 || reg==0x6B834)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
    } io{display13FBPower.map};
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403 ||
       !io.readable(0x6B034) || !io.readable(0x6B834))return;
    const uint32_t preA=io.read(0x6B034),preC=io.read(0x6B834);
    uint32_t postA=preA,postC=preC;
    uint64_t *h=dsiG99Hs;
    const uint64_t checks=__atomic_add_fetch(&h[23],1,
        __ATOMIC_RELAXED)&0xFFFFFFFFULL;
    uint64_t rec=__atomic_load_n(&dsiG75Plane[63],__ATOMIC_RELAXED);
    __atomic_store_n(&dsiG75Plane[63],rec+(1ULL<<32),__ATOMIC_RELAXED);
    const uint64_t seq=__atomic_load_n(&dsiG75FlipSeq,
        __ATOMIC_RELAXED);
    bool wrote=false;
    if(seq>=1800) {
        __atomic_add_fetch(&h[29],1,__ATOMIC_RELAXED);
    } else {
        if(preA&0x5FFFFFFEU)
            __atomic_add_fetch(&h[24],1ULL<<32,__ATOMIC_RELAXED);
        else if(!(preA&0x20000000U)) {
            io.write(0x6B034,preA|0x20000000U);
            postA=io.read(0x6B034);wrote=true;
            __atomic_add_fetch(&h[23],1ULL<<32,__ATOMIC_RELAXED);
        }
        if(preC&0x5FFFFFFEU)
            __atomic_add_fetch(&h[24],1ULL<<32,__ATOMIC_RELAXED);
        else if(!(preC&0x20000000U)) {
            io.write(0x6B834,preC|0x20000000U);
            postC=io.read(0x6B834);wrote=true;
            __atomic_add_fetch(&h[24],1,__ATOMIC_RELAXED);
            if(!__atomic_load_n(&dsiG75Plane[62],__ATOMIC_RELAXED))
                __atomic_store_n(&dsiG75Plane[62],
                    uint64_t(preC)|(uint64_t(postC)<<32),
                    __ATOMIC_RELAXED);
        }
    }
    if(wrote) {
        rec=__atomic_load_n(&dsiG75Plane[63],__ATOMIC_RELAXED);
        __atomic_store_n(&dsiG75Plane[63],rec+1,__ATOMIC_RELAXED);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
    }
    if(checks==1) {
        __atomic_store_n(&h[25],
            uint64_t(preA)|(uint64_t(preC)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&h[26],
            uint64_t(postA)|(uint64_t(postC)<<32),__ATOMIC_RELAXED);
    }
    __atomic_store_n(&h[27],
        uint64_t(preA)|(uint64_t(preC)<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&h[28],
        uint64_t(postA)|(uint64_t(postC)<<32),__ATOMIC_RELAXED);
    auto &st119=display13FBIRQ.state;
    __atomic_store_n(&st119.syncFrmctlPreA,preA,__ATOMIC_RELAXED);
    __atomic_store_n(&st119.syncFrmctlPreC,preC,__ATOMIC_RELAXED);
    __atomic_store_n(&st119.syncFrmctlPostA,postA,__ATOMIC_RELAXED);
    __atomic_store_n(&st119.syncFrmctlPostC,postC,__ATOMIC_RELAXED);
}

// Stage79 record-only true-PPS audit (zero writes). Stage78
// sampled 0x78020/0x78220, which are RC_BUF_THRESH, not PPS.
// True PPS per i915 intel_vdsc_regs.h: DSI DSCA 0x6B200 and
// DSCC 0x6BA00 with index pps<12?pps:pps+12 (RC thresh gap);
// pipe DSC0 0x78070 and DSC1 0x78170 (pipeA derived -0x200
// from PB 0x78270/0x78370, like DSS ctl) contiguous pps*4.
// Layout dsiG79Dsc (128 words): [0]=1 [1]=validMask|captures<<8
// [2..3]=first meta (seq, ms) [4..39]=first 72 regs packed
// pairs [40..41]=latest meta [42..77]=latest regs
// [78]=TE samples [79]=FRMCTL_A bit0 transitions
// [80]=FRMCTL_C bit0 transitions [81]=util 0x48408 changes
// [82]=lastA|lastC<<8|lastUtil<<16|valid<<24 (util=bit0)
// [83]=last util full value. Register order (72): DSCA PPS0..16,
// DSCC PPS0..16, pipe DSC0 PPS0..16, pipe DSC1 PPS0..16,
// DSS ctl1/ctl2 pipe0 (0x78000,0x78004), FRMCTL_A, FRMCTL_C.
// Captured pre-guard at seq1 and power-of-two seqs, same points
// as stage75; wells/readable guarded, misses read UINT32_MAX.
__attribute__((noinline)) void XE::dsiG79Capture(unsigned slot,uint64_t seq) {
    Display13FBBootIO io{display13FBPower.map};
    const bool wells=io.readable(0x45404) &&
        (io.read(0x45404)&0x403)==0x403;
    uint64_t *dst=&dsiG79Dsc[slot?42:4];
    for(unsigned i=0;i<72;i++) {
        uint32_t reg;
        if(i<34) {
            const unsigned pps=i%17;
            reg=(i<17?0x6B200U:0x6BA00U)+
                (pps<12?pps:pps+12)*4;
        } else if(i<68)reg=(i<51?0x78070U:0x78170U)+(i%17)*4;
        else if(i<70)reg=0x78000+(i-68)*4;
        else reg=i==70?0x6B034:0x6B834;
        const uint32_t v=wells&&io.readable(reg)?io.read(reg):UINT32_MAX;
        uint64_t w=__atomic_load_n(&dst[i/2],__ATOMIC_RELAXED);
        w=i%2?(w&0xFFFFFFFFULL)|(uint64_t(v)<<32)
             :(w&0xFFFFFFFF00000000ULL)|v;
        __atomic_store_n(&dst[i/2],w,__ATOMIC_RELAXED);
    }
    uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks,&ns);
    uint64_t *meta=&dsiG79Dsc[slot?40:2];
    __atomic_store_n(&meta[0],seq,__ATOMIC_RELAXED);
    __atomic_store_n(&meta[1],ns/1000000,__ATOMIC_RELAXED);
    if(wells) {
        uint64_t v=__atomic_load_n(&dsiG79Dsc[1],__ATOMIC_RELAXED);
        v=(v|(1ULL<<slot))+0x100;
        __atomic_store_n(&dsiG79Dsc[1],v,__ATOMIC_RELAXED);
    }
    __atomic_store_n(&dsiG79Dsc[0],1,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Per admitted flip, pre-org: TE proxy sampling (stage78 proved
// transitions nonzero; kept for same-boot context). Only counted
// when wells up and all three regs readable; first valid sample
// latches state without counting transitions.
__attribute__((noinline)) void XE::dsiG79TeSample() {
    Display13FBBootIO io{display13FBPower.map};
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403 ||
       !io.readable(0x6B034) || !io.readable(0x6B834) ||
       !io.readable(0x48408))return;
    const uint32_t a=io.read(0x6B034)&1,c=io.read(0x6B834)&1;
    const uint32_t util=io.read(0x48408);
    const uint64_t last=__atomic_load_n(&dsiG79Dsc[82],__ATOMIC_RELAXED);
    if(last>>24) {
        if(a!=(last&0xFF))
            __atomic_add_fetch(&dsiG79Dsc[79],1,__ATOMIC_RELAXED);
        if(c!=((last>>8)&0xFF))
            __atomic_add_fetch(&dsiG79Dsc[80],1,__ATOMIC_RELAXED);
        if(util!=uint32_t(__atomic_load_n(&dsiG79Dsc[83],__ATOMIC_RELAXED)))
            __atomic_add_fetch(&dsiG79Dsc[81],1,__ATOMIC_RELAXED);
    }
    __atomic_store_n(&dsiG79Dsc[82],
        a|(uint64_t(c)<<8)|(uint64_t(util&1)<<16)|(1ULL<<24),
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiG79Dsc[83],util,__ATOMIC_RELAXED);
    __atomic_add_fetch(&dsiG79Dsc[78],1,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiG79Dsc[0],1,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage91 (90A base): dual-port FRMCTL read-only sample (was 84 kick). Stage83 wrote A
// port only: writes=401, bit31 self-cleared 400, bit0 flipped,
// yet black; TE latch (INTR_IDENT bit31) sits on C port only,
// so C half-frame may never push. Stage84 keeps A write and
// adds C port 0x6B834 bit31 in the same flip (A then C), RMW
// preserving bit29. Called after admitted org flip success,
// every flip, no polling/sleep. Guard: wells up, all regs
// readable, both ports (pre&0x7FFFFFFE)==0x20000000; any fail
// zero writes on both ports, reason counted (1=wells,
// 2=unreadable, 3=A shape, 4=C shape). Narrow write whitelist:
// 0x6B034 and 0x6B834 only. Receipt dsiG99Hs (32 words):
// [0]=1 [1]=checks|writesA<<32
// [2]=firstPreA|firstPostA<<32 [3]=latestPreA|latestPostA<<32
// [4]=bit31SetA|bit31ClearA<<32 [5]=bit0TransA|guardFails<<32
// [6]=firstPreC|firstPostC<<32 [7]=latestPreC|latestPostC<<32
// [8]=bit31SetC|bit31ClearC<<32 [9]=bit0TransC|writesC<<32
// [10]=intrA|intrC<<32 [11]=lastReason|lastStateA<<32
// [12]=lastStateC [13]=flipSeq@flush [14]=irqInterrupts
// [15]=vblanks0 [16]=flips0 [17]=vblanks1 [18]=flips1
// [19]=vblanks2 [20]=flips2 [21]=underruns0 [22]=dsbErrors0
// [23]=guardChecks|guardWritesA<<32
// [24]=guardWritesC|guardShapeFails<<32
// [25]=guardFirstPreA|firstPreC<<32 [26]=firstPost pair
// [27]=latestPre pair [28]=latestPost pair
// [29]=guardReadOnlyChecks [30]=irq en|fault<<8|act<<16|cfg<<24
// [31]=97. lastState packs
// bit31|bit0<<8|valid<<16 of pre-write sample.
// bit31Clear counts flips whose pre-write bit31 was 0 after a
// previous write: frame-internal self-clear evidence per port.
__attribute__((noinline)) void XE::dsiG99FrameSample() {
    Display13FBBootIO io{display13FBPower.map};
    uint64_t *r=dsiG99Hs;
    __atomic_store_n(&r[0],1,__ATOMIC_RELAXED);
    __atomic_add_fetch(&r[1],1,__ATOMIC_RELAXED);
    uint32_t reason=0;
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403)
        reason=1;
    else if(!io.readable(0x6B034) || !io.readable(0x6B834) ||
            !io.readable(0x6B074) || !io.readable(0x6B874))
        reason=2;
    uint32_t preA=0,preC=0,postA=0,postC=0;
    if(!reason) {
        preA=io.read(0x6B034);
        preC=io.read(0x6B834);
        if((preA&0x7FFFFFFEU)!=0x20000000U)reason=3;
        else if((preC&0x7FFFFFFEU)!=0x20000000U)reason=4;
    }
    if(reason) {
        __atomic_add_fetch(&r[5],1ULL<<32,__ATOMIC_RELAXED);
        uint64_t w=__atomic_load_n(&r[11],__ATOMIC_RELAXED);
        __atomic_store_n(&r[11],(w&0xFFFFFFFF00000000ULL)|reason,
            __ATOMIC_RELAXED);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
        return;
    }
    const uint64_t writesA=__atomic_load_n(&r[1],__ATOMIC_RELAXED)>>32;
    const uint64_t writesC=__atomic_load_n(&r[9],__ATOMIC_RELAXED)>>32;
    const uint64_t lastA=__atomic_load_n(&r[11],__ATOMIC_RELAXED)>>32;
    const uint64_t lastC=__atomic_load_n(&r[12],__ATOMIC_RELAXED);
    if(preA&0x80000000U)
        __atomic_add_fetch(&r[4],1,__ATOMIC_RELAXED);
    else
        __atomic_add_fetch(&r[4],1ULL<<32,__ATOMIC_RELAXED);
    if(preC&0x80000000U)
        __atomic_add_fetch(&r[8],1,__ATOMIC_RELAXED);
    else
        __atomic_add_fetch(&r[8],1ULL<<32,__ATOMIC_RELAXED);
    if(((lastA>>16)&1) && (preA&1)!=((lastA>>8)&1))
        __atomic_add_fetch(&r[5],1,__ATOMIC_RELAXED);
    if(((lastC>>16)&1) && (preC&1)!=((lastC>>8)&1))
        __atomic_add_fetch(&r[9],1,__ATOMIC_RELAXED);
    // Stage91 (90A base): no manual bit31 write; post=pre sample.
    postA=preA;postC=preC;
    if(!writesA)
        __atomic_store_n(&r[2],uint64_t(preA)|(uint64_t(postA)<<32),
            __ATOMIC_RELAXED);
    if(!writesC)
        __atomic_store_n(&r[6],uint64_t(preC)|(uint64_t(postC)<<32),
            __ATOMIC_RELAXED);
    __atomic_store_n(&r[3],uint64_t(preA)|(uint64_t(postA)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[7],uint64_t(preC)|(uint64_t(postC)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[10],
        uint64_t(io.read(0x6B074))|(uint64_t(io.read(0x6B874))<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[11],
        uint64_t(((preA>>31)&1)|(uint64_t(preA&1)<<8)|(1ULL<<16))<<32,
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[12],
        ((preC>>31)&1)|(uint64_t(preC&1)<<8)|(1ULL<<16),
        __ATOMIC_RELAXED);
    // writesA/writesC stay 0 in 91 (proof no manual kick).
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage85 read-only scanout pixel sample. Stage84 proved both
// ports accept frame updates (bit31 self-clear + bit0 flips,
// symmetric) yet black; audit 85A proved TE_GATE was already on
// (0x18160300), so the fork is WS black frame vs physical path.
// SURF/SURFLIVE are GGTT offsets beyond the 256MB aperture
// window, so sample via GGTT PTEs (BAR0+0x800000, 8B/page) ->
// physical page -> temporary read-only mapping. Zero register
// writes; 84 variables frozen. Called post-org at power-of-two
// flip seqs (slot0=first, slot1=latest), 16 pages spread over
// the surface extent, 256 dwords each. Nonzero counts RGB bits
// (alpha ignored) and any-bit separately: desktop content gives
// many RGB-nonzero, a black WS frame gives zero.
// Receipt dsiG99Pixel (32 words): [0]=1
// [1]=validMask|captures<<8|lastReason<<32, slot0 [2..13],
// slot1 [14..25], [26..31]=spare. Slot: [0]=seq [1]=ms
// [2]=surf|surflive<<32 [3]=ctl|stride<<32 [4]=size|samples<<32
// [5]=rgbNonzero|anyNonzero<<32 [6]=firstRgbValue|firstOffset<<32
// [7]=checksum [8]=pteFirst [9]=pteLast
// [10]=reason|pagesOk<<8|pagesTried<<16|liveChosen<<24 (low32)
// [11]=extent. Reason: 1=wells 2=unreadable 3=ctl disabled
// 4=surf bad 5=geometry bad 6=no present PTE sampled.
__attribute__((noinline)) void XE::dsiG99PixelCapture(unsigned slot,
        uint64_t seq) {
    Display13FBBootIO io{display13FBPower.map};
    uint64_t *r=dsiG99Pixel;
    uint64_t *s=&r[slot?14:2];
    __atomic_store_n(&r[0],1,__ATOMIC_RELAXED);
    uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks,&ns);
    uint32_t reason=0,surf=0,live=0,ctl=0,stride=0,size=0;
    uint32_t samples=0,rgbNz=0,anyNz=0,firstVal=0,firstOff=0;
    uint32_t pagesOk=0,pagesTried=0,liveChosen=0;
    uint64_t checksum=0,pteFirst=0,pteLast=0,extent=0;
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403)
        reason=1;
    else if(!io.readable(0x70180) || !io.readable(0x70188) ||
            !io.readable(0x70190) || !io.readable(0x7019C) ||
            !io.readable(0x701AC))
        reason=2;
    if(!reason) {
        ctl=io.read(0x70180);stride=io.read(0x70188);
        size=io.read(0x70190);surf=io.read(0x7019C);
        live=io.read(0x701AC);
        if(!(ctl&0x80000000U))reason=3;
    }
    uint32_t chosen=0;
    if(!reason) {
        if(live && !(live&0xFFF)) {chosen=live;liveChosen=1;}
        else if(surf && !(surf&0xFFF))chosen=surf;
        else reason=4;
    }
    if(!reason) {
        const uint32_t width=(size&0x1FFF)+1;
        const uint32_t height=((size>>16)&0x1FFF)+1;
        const uint32_t strideBytes=(stride&0x3FF)*128;
        if(width<640 || width>4096 || height<480 || height>4096 ||
           strideBytes<width*4 || strideBytes>65536)
            reason=5;
        else extent=uint64_t(strideBytes)*height;
    }
    if(!reason) {
        for(unsigned i=0;i<16;i++) {
            const uint64_t off=(extent/16*i)&~0xFFFULL;
            const uint64_t ggtt=uint64_t(chosen)+off;
            const uint64_t pteOff=0x800000+(ggtt>>12)*8;
            if(pteOff>0x1000000-8)continue;
            pagesTried++;
            const uint64_t pte=*reinterpret_cast<volatile uint64_t *>(
                io.map->getVirtualAddress()+pteOff);
            if(!pteFirst)pteFirst=pte;
            pteLast=pte;
            if(!(pte&1))continue;
            const uint64_t phys=pte&0x000FFFFFFFFFF000ULL;
            if(!phys)continue;
            auto *desc=IOMemoryDescriptor::withPhysicalAddress(
                phys,4096,kIODirectionIn);
            auto *map=desc?desc->map(kIOMapReadOnly|
                kIOMapInhibitCache):nullptr;
            if(map && map->getVirtualAddress() &&
               map->getLength()>=1024) {
                const auto *px=reinterpret_cast<const volatile
                    uint32_t *>(map->getVirtualAddress());
                for(unsigned j=0;j<256;j++) {
                    const uint32_t v=px[j];
                    samples++;
                    if(v)anyNz++;
                    if(v&0x00FFFFFFU) {
                        if(!rgbNz) {
                            firstVal=v;
                            firstOff=uint32_t(off)+j*4;
                        }
                        rgbNz++;
                    }
                    checksum=(checksum<<5)^(checksum>>59)^v;
                }
                pagesOk++;
            }
            if(map)map->release();
            if(desc)desc->release();
        }
        if(!pagesOk)reason=6;
    }
    __atomic_store_n(&s[0],seq,__ATOMIC_RELAXED);
    __atomic_store_n(&s[1],ns/1000000,__ATOMIC_RELAXED);
    __atomic_store_n(&s[2],uint64_t(surf)|(uint64_t(live)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&s[3],uint64_t(ctl)|(uint64_t(stride)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&s[4],uint64_t(size)|(uint64_t(samples)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&s[5],uint64_t(rgbNz)|(uint64_t(anyNz)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&s[6],
        uint64_t(firstVal)|(uint64_t(firstOff)<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&s[7],checksum,__ATOMIC_RELAXED);
    __atomic_store_n(&s[8],pteFirst,__ATOMIC_RELAXED);
    __atomic_store_n(&s[9],pteLast,__ATOMIC_RELAXED);
    __atomic_store_n(&s[10],uint64_t(reason)|(uint64_t(pagesOk)<<8)|
        (uint64_t(pagesTried)<<16)|(uint64_t(liveChosen)<<24),
        __ATOMIC_RELAXED);
    __atomic_store_n(&s[11],extent,__ATOMIC_RELAXED);
    uint64_t v=__atomic_load_n(&r[1],__ATOMIC_RELAXED);
    v=(v|(1ULL<<slot))+0x100;
    v=(v&0xFFFFFFFFULL)|(uint64_t(reason)<<32);
    __atomic_store_n(&r[1],v,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage115: base 101 colour path (105 white clamped to ~64
// still flickers, CSC clamp removed; gamma+CSC enable
// bits31:30 cleared per flip exactly as 86-102B, coefficients
// never programmed, zero-coefficient CSC never enabled).
// 106 latch gate, 108 TE bit31 lock, 109 DSS DL depth and
// 110 C-port periodic removal all falsified and removed.
// Single variable vs 101 is bklt async formalization
// (dsiBkltTick); this function is unchanged sampling.
// This function only samples presentation state per flip
// (read-only): submits, overwrite-live proxy (flip submitted
// while SURF already equals SURFLIVE, i.e. no latch pending
// and the live surface may be reused in place), DSL range,
// distinct SURF addresses, armed FRMCOUNT. Counters live in
// irq State, published flush-only as WEX124BkltReceipt.
// Receipt dsiG99Phys (32 words): [0]=1
// [1]=checks|gammaWrites<<32
// [2]=firstGammaPre|firstGammaPost<<32
// [3]=latestGammaPre|latestGammaPost<<32
// [4]=firstCscPre|firstCscPost<<32
// [5]=latestCscPre|latestCscPost<<32
// [6]=cscWrites|guardFails<<32
// [7]=gammaReopen|cscReopen<<32
// [8]=cscCoeff0(0x49010)|cscOffset0(0x49050)<<32 latest
// [9]=bottomColor(0x70034)|planeSurf(0x7019C)<<32
// [10]=planeSurflive(0x701AC)|ioModeA(0x6B094)<<32
// [11]=ioModeC(0x6B894)|lastReason<<32
// [12]=frmctlA|frmctlC<<32
// [13]=state: bit0 gammaSeenClear bit1 cscSeenClear
// [14]=firstCoeff0|firstOffset0<<32
// [15..24]=95/101 evidence (boot.inc)
// [25]=presentSubmits|overwriteLive<<32 (boot.inc)
// [26]=pendingOnSubmit|holdLatch<<32 (boot.inc)
// [27]=earlyForced|dslMin<<32 (boot.inc)
// [28]=dslMax|armedFrmcount<<32 (boot.inc)
// [29]=surfA|surfB<<32 (boot.inc)
// [30]=surfliveLast|maxFlipExecUs<<32 (boot.inc) [31]=122.
// Post = readback after write, or pre when no write needed.
__attribute__((noinline)) void XE::dsiG99ColorBypass() {
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x4A480 || reg==0x49028)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
    } io{display13FBPower.map};
    uint64_t *r=dsiG99Phys;
    __atomic_store_n(&r[0],1,__ATOMIC_RELAXED);
    const uint64_t checks=__atomic_add_fetch(&r[1],1,__ATOMIC_RELAXED)
        &0xFFFFFFFFULL;
    static const uint32_t regs[]={0x4A480,0x49028,0x49010,0x49050,
        0x70000,0x70034,0x70040,0x7019C,0x701AC,
        0x6B094,0x6B894,0x6B034,0x6B834};
    uint32_t reason=0;
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403)
        reason=1;
    else for(uint32_t reg:regs) if(!io.readable(reg)) {reason=2;break;}
    if(reason) {
        __atomic_add_fetch(&r[6],1ULL<<32,__ATOMIC_RELAXED);
        uint64_t w=__atomic_load_n(&r[11],__ATOMIC_RELAXED);
        __atomic_store_n(&r[11],(w&0xFFFFFFFFULL)|
            (uint64_t(reason)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
        return;
    }
    const uint32_t gPre=io.read(0x4A480),cPre=io.read(0x49028);
    uint64_t state=__atomic_load_n(&r[13],__ATOMIC_RELAXED);
    uint32_t gPost=gPre,cPost=cPre;
    if(gPre&0xC0000000U) {
        if(state&1)__atomic_add_fetch(&r[7],1,__ATOMIC_RELAXED);
        io.write(0x4A480,gPre&~0xC0000000U);
        gPost=io.read(0x4A480);
        __atomic_add_fetch(&r[1],1ULL<<32,__ATOMIC_RELAXED);
        // Stage87: gamma reopen/write flip-seq ring (8) in
        // cursor receipt, to correlate glitch vs reopen.
        uint64_t *cr=dsiG99Cursor;
        __atomic_store_n(&cr[0],1,__ATOMIC_RELAXED);
        const uint64_t head=__atomic_load_n(&cr[16],
            __ATOMIC_RELAXED)&0xFFFFFFFFULL;
        __atomic_store_n(&cr[8+(head&7)],dsiG75FlipSeq,
            __ATOMIC_RELAXED);
        __atomic_add_fetch(&cr[16],1+(1ULL<<32),
            __ATOMIC_RELAXED);
    }
    if(cPre&0xC0000000U) {
        if(state&2)__atomic_add_fetch(&r[7],1ULL<<32,__ATOMIC_RELAXED);
        io.write(0x49028,cPre&~0xC0000000U);
        cPost=io.read(0x49028);
        __atomic_add_fetch(&r[6],1,__ATOMIC_RELAXED);
    }
    if(!(gPost&0xC0000000U))state|=1;
    if(!(cPost&0xC0000000U))state|=2;
    __atomic_store_n(&r[13],state,__ATOMIC_RELAXED);
    const uint32_t coeff=io.read(0x49010),offset=io.read(0x49050);
    const uint32_t surf=io.read(0x7019C),live=io.read(0x701AC);
    // Presentation sampling (read-only, per flip, 106+).
    {
        auto &st=display13FBIRQ.state;
        const uint64_t submits=__atomic_add_fetch(
            &st.presentSubmits,1,__ATOMIC_RELAXED);
        if(surf!=UINT32_MAX && surf==live)
            __atomic_add_fetch(&st.overwriteLive,1,__ATOMIC_RELAXED);
        const uint32_t dsl=io.read(0x70000);
        if(dsl!=UINT32_MAX) {
            if(submits==1 || dsl<__atomic_load_n(&st.dslMin,
                    __ATOMIC_RELAXED))
                __atomic_store_n(&st.dslMin,dsl,__ATOMIC_RELAXED);
            if(dsl>__atomic_load_n(&st.dslMax,__ATOMIC_RELAXED))
                __atomic_store_n(&st.dslMax,dsl,__ATOMIC_RELAXED);
        }
        const uint32_t surfA=__atomic_load_n(&st.surfA,
            __ATOMIC_RELAXED);
        if(surf!=UINT32_MAX && surf!=surfA) {
            if(!surfA)__atomic_store_n(&st.surfA,surf,
                __ATOMIC_RELAXED);
            else __atomic_store_n(&st.surfB,surf,__ATOMIC_RELAXED);
        }
        __atomic_store_n(&st.surfliveLast,live,__ATOMIC_RELAXED);
        __atomic_store_n(&st.armedFrmcount,io.read(0x70040),
            __ATOMIC_RELAXED);
    }
    if(checks==1) {
        __atomic_store_n(&r[2],uint64_t(gPre)|(uint64_t(gPost)<<32),
            __ATOMIC_RELAXED);
        __atomic_store_n(&r[4],uint64_t(cPre)|(uint64_t(cPost)<<32),
            __ATOMIC_RELAXED);
        __atomic_store_n(&r[14],uint64_t(coeff)|(uint64_t(offset)<<32),
            __ATOMIC_RELAXED);
    }
    __atomic_store_n(&r[3],uint64_t(gPre)|(uint64_t(gPost)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[5],uint64_t(cPre)|(uint64_t(cPost)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[8],uint64_t(coeff)|(uint64_t(offset)<<32),
        __ATOMIC_RELAXED);
    __atomic_store_n(&r[9],uint64_t(io.read(0x70034))|
        (uint64_t(surf)<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&r[10],uint64_t(live)|
        (uint64_t(io.read(0x6B094))<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&r[11],io.read(0x6B894),__ATOMIC_RELAXED);
    __atomic_store_n(&r[12],uint64_t(io.read(0x6B034))|
        (uint64_t(io.read(0x6B834))<<32),__ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

uint32_t XE::wrapDSIFlipTransaction(IOService *fb,void *transaction,uint64_t options,void *params) {
    G64EntryGuard g64Entry(callbackXE,14);
    // G14 entry evidence before dispatch (incl. FB0): an org call
    // that never returns leaves entry without exit.
    callbackXE->dsiGateTxnEntry(0,fb);
    const auto finish=[&](uint32_t result) {
        callbackXE->dsiGateTxnExit(0,result);return result;
    };
    if(dsiGateNoopTarget(fb) && !callbackXE->dsiGateFlipReleased()) {
        callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopFlip);
        recordDSIClient(fb,13,options,kIOReturnSuccess);
        return finish(kIOReturnSuccess);
    }
    if(!dsiGateFlipOrg(fb))return finish(kIOReturnNotReady);
    const int token=beginDSIFramebufferWriter(fb);if(token<0) {recordDSIClient(fb,13,options,kIOReturnNotReady);return finish(kIOReturnNotReady);}
    callbackXE->dsiGateTxnOrg(0);
    const uint64_t g75Seq=dsiModeTarget(fb) ?
        __atomic_add_fetch(&callbackXE->dsiG75FlipSeq,1,__ATOMIC_RELAXED) : 0;
    // Stage99: mirror flipSeq for collect() boot-window gate.
    if(g75Seq)__atomic_store_n(
        &display13FBIRQ.state.flipSeqMirror,g75Seq,
        __ATOMIC_RELAXED);
    const bool g75Cap=g75Seq==1 || (g75Seq>=64 && !(g75Seq&(g75Seq-1)));
    const unsigned g75Slot=g75Seq==1?0:1;
    if(g75Cap)callbackXE->dsiG75Capture(g75Slot,false);
    if(g75Cap)callbackXE->dsiG79Capture(g75Slot,g75Seq);
    if(g75Seq)callbackXE->dsiG79TeSample();
    if(g75Seq)callbackXE->dsiG76FrmctlGuard();
    if(g75Seq)callbackXE->dsiG99ColorBypass();
    uint64_t flipT0=0,flipNs=0;clock_get_uptime(&flipT0);
    const auto result=FunctionCast(wrapDSIFlipTransaction,callbackXE->orgDSITransaction[0])(fb,transaction,options,params);
    {uint64_t flipT1=0;clock_get_uptime(&flipT1);
     absolutetime_to_nanoseconds(flipT1-flipT0,&flipNs);
     auto &st119=display13FBIRQ.state;
     const uint64_t execUs=flipNs/1000;
     uint64_t maxUs=__atomic_load_n(&st119.maxFlipExecUs,
         __ATOMIC_RELAXED);
     while(execUs>maxUs && !__atomic_compare_exchange_n(
         &st119.maxFlipExecUs,&maxUs,execUs,false,
         __ATOMIC_RELAXED,__ATOMIC_RELAXED)) {}}
    if(g75Seq && result==kIOReturnSuccess)
        callbackXE->dsiG99FrameSample();
    if(result==kIOReturnSuccess) {
        // Stage99: depth accounting, every org-success flip
        // is accounted; stamp oldest only on 0->1 transition.
        auto &irq99=display13FBIRQ.state;
        const uint64_t depth99=__atomic_add_fetch(
            &irq99.pendingDepth,1,__ATOMIC_RELAXED);
        __atomic_add_fetch(&irq99.pendingArmed,1,
            __ATOMIC_RELAXED);
        if(depth99>1)__atomic_add_fetch(
            &irq99.pendingOnSubmit,1,__ATOMIC_RELAXED);
        if(depth99==1)
            __atomic_store_n(&irq99.pendingVblank,
                __atomic_load_n(&irq99.vblanks[0],
                    __ATOMIC_RELAXED),__ATOMIC_RELAXED);
        uint64_t max99=__atomic_load_n(&irq99.maxDepth,
            __ATOMIC_RELAXED);
        while(depth99>max99 &&
            !__atomic_compare_exchange_n(&irq99.maxDepth,&max99,
                depth99,false,__ATOMIC_RELAXED,__ATOMIC_RELAXED)) {}
    }
    if(g75Cap && result==kIOReturnSuccess)
        callbackXE->dsiG99PixelCapture(g75Slot,g75Seq);
    if(g75Cap) {
        callbackXE->dsiG75Capture(g75Slot,true);
        uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
        absolutetime_to_nanoseconds(ticks,&ns);
        const uint64_t fl=params?Display13FBMemory::field<uint32_t>(params,0x34):0;
        uint64_t *meta=&callbackXE->dsiG75Plane[g75Slot?32:2];
        __atomic_store_n(&meta[0],g75Seq|(uint64_t(result)<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&meta[1],(ns/1000000)|(fl<<32),__ATOMIC_RELAXED);
        __atomic_store_n(&callbackXE->dsiG75Plane[0],1,__ATOMIC_RELAXED);
        __atomic_store_n(&callbackXE->dsiGateDirty,1U,__ATOMIC_RELEASE);
    }
    endDSINativeWriter(token);
    const uint64_t flags=params ? Display13FBMemory::field<uint32_t>(params,0x34) : 0;
    recordDSIClient(fb,13,(options&UINT32_MAX)|(flags<<32),result);return finish(result);
}

uint32_t XE::wrapDSIGammaTransaction(IOService *fb,void *transaction,void *params) {
    callbackXE->dsiGateTxnEntry(0,fb);
    const auto finish=[&](uint32_t result) {
        callbackXE->dsiGateTxnExit(0,result);return result;
    };
    if(dsiGateNoopTarget(fb)) {callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopGamma);return finish(kIOReturnSuccess);}
    if(!dsiGateFlipOrg(fb))return finish(kIOReturnNotReady);
    const int token=beginDSIFramebufferWriter(fb);if(token<0)return finish(kIOReturnNotReady);
    callbackXE->dsiGateTxnOrg(0);
    const auto result=FunctionCast(wrapDSIGammaTransaction,callbackXE->orgDSITransaction[1])(fb,transaction,params);
    endDSINativeWriter(token);return finish(result);
}

uint32_t XE::wrapDSICscTransaction(IOService *fb,void *transaction,void *matrix,uint64_t options,bool final) {
    callbackXE->dsiGateTxnEntry(0,fb);
    const auto finish=[&](uint32_t result) {
        callbackXE->dsiGateTxnExit(0,result);return result;
    };
    if(dsiGateNoopTarget(fb)) {callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopCsc);return finish(kIOReturnSuccess);}
    if(!dsiGateFlipOrg(fb))return finish(kIOReturnNotReady);
    const int token=beginDSIFramebufferWriter(fb);if(token<0)return finish(kIOReturnNotReady);
    callbackXE->dsiGateTxnOrg(0);
    const auto result=FunctionCast(wrapDSICscTransaction,callbackXE->orgDSITransaction[2])(fb,transaction,matrix,options,final);
    endDSINativeWriter(token);return finish(result);
}

uint32_t XE::wrapDSIPlaneGammaTransaction(IOService *fb,void *transaction,bool post) {
    callbackXE->dsiGateTxnEntry(0,fb);
    const auto finish=[&](uint32_t result) {
        callbackXE->dsiGateTxnExit(0,result);return result;
    };
    if(dsiGateNoopTarget(fb)) {callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopPlaneGamma);return finish(kIOReturnSuccess);}
    if(!dsiGateFlipOrg(fb))return finish(kIOReturnNotReady);
    const int token=beginDSIFramebufferWriter(fb);if(token<0)return finish(kIOReturnNotReady);
    callbackXE->dsiGateTxnOrg(0);
    const auto result=FunctionCast(wrapDSIPlaneGammaTransaction,callbackXE->orgDSITransaction[3])(fb,transaction,post);
    endDSINativeWriter(token);return finish(result);
}

uint32_t XE::wrapDSISetGammaTable(IOService *fb,uint32_t channels,uint32_t count,uint32_t bits,void *data,bool sync) {
    callbackXE->dsiGateTxnEntry(0,fb);
    const auto finish=[&](uint32_t result) {
        callbackXE->dsiGateTxnExit(0,result);return result;
    };
    if(dsiGateNoopTarget(fb)) {callbackXE->dsiGateNoop(XELP::DSI::Gate::NoopGammaTable);return finish(kIOReturnSuccess);}
    if(!dsiGateFlipOrg(fb))return finish(kIOReturnNotReady);
    const int token=beginDSIFramebufferWriter(fb);if(token<0)return finish(kIOReturnNotReady);
    callbackXE->dsiGateTxnOrg(0);
    const auto result=FunctionCast(wrapDSISetGammaTable,callbackXE->orgDSITransaction[4])(fb,channels,count,bits,data,sync);
    endDSINativeWriter(token);return finish(result);
}

// Power/backlight use DSI owners. Block only the donor branches that enter
// unsupported native transport controls; let ordinary OS attributes reach
// their native implementations under the existing writer lifetime.
uint32_t XE::wrapDSISetAttribute(IOService *fb,uint32_t attribute,uintptr_t value) {
    G64EntryGuard g64Entry(callbackXE,4);
    recordDSIClient(fb,7,attribute,UINT32_MAX);
    const auto result=[&]() -> uint32_t {
        int token=0;
        if(callbackXE->adlnOutputWiring.dsi) {
            if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return kIOReturnNotReady;
            DSIModeScope scope(fb);if(!scope.lock)return kIOReturnNotReady;
            if(dsiLifecycleTarget(fb,Display13FBMemory::singlePath<OSObject *>(fb))) {
                if(attribute==0x706F7772 || attribute==0x70777273) { // powr / IOGraphics pwrs relay.
                    if(value>UINT32_MAX)return kIOReturnUnsupported;
                    // The power wrapper takes its own FB lock. Release ours so
                    // restored framebuffer clients can re-enter after notification.
                    IORecursiveLockUnlock(scope.lock);scope.lock=nullptr;
                    return wrapDisplay13SetPowerState(fb,static_cast<uint32_t>(value));
                }
                // IOGraphics sends spwr before restart or power-off. Park the adopted
                // panel through its own power path while display resources are live.
                if(attribute==kIOSystemPowerAttribute && callbackXE->dsiPowerTest && dsiModeTarget(fb) &&
                   (value==kIOMessageSystemWillRestart || value==kIOMessageSystemWillPowerOff)) {
                    IORecursiveLockUnlock(scope.lock);scope.lock=nullptr;
                    return wrapDisplay13SetPowerState(fb,0);
                }
                if(attribute==0x626B7376)return callbackXE->saveDSIBrightness(fb,value);
                if(XELP::DSI::AppleAdapter::transportAttribute(attribute))return kIOReturnUnsupported;
                token=beginDSIFramebufferWriter(fb);if(token<0)return kIOReturnNotReady;
            }
        }
        const auto result=FunctionCast(wrapDSISetAttribute,callbackXE->orgDSIAttributes[0])(fb,attribute,value);
        endDSINativeWriter(token);return result;
    }();
    recordDSIClient(fb,7,attribute,result);
    recordDSIAttribute(fb,7,attribute,value,result);
    // Stage118 census: setAttribute, conn marker 15.
    if(callbackXE->adlnOutputWiring.dsi)
        Display13FBIRQ::recordAttrCensus(display13FBIRQ.state,
            true,15,attribute,result,value);
    if(attribute==0x626B7376)recordDSIBrightness(fb,7,value,result);
    callbackXE->dsiG64SetAttrRecord(0,attribute,value,result);
    return result;
}

// Bounded CPU-only history: the last attribute alone hides earlier rejected UI
// requests behind a successful gamma flush. No MMIO or object pointers are exposed.
void XE::recordDSIAttribute(IOService *fb,unsigned event,uint32_t attribute,uintptr_t value,uint32_t result) {
    auto s=callbackXE;auto &c=display13FBPower;
    if(!s->adlnOutputWiring.dsi || !dsiModeTarget(fb) || !c.lock)return;
    DSIModeScope scope(fb);if(!scope.lock)return;
    static uint64_t history[2+16*8] {1,0};
    IOLockLock(c.lock);
    auto controller=Display13FBMemory::field<IOService *>(fb,0x1D0);
    if(controller && controller==c.controller && controller==s->adlnTopologyController) {
        const auto sequence=++history[1];auto row=history+2+((sequence-1)%16)*8;
        row[0]=sequence;row[1]=event;row[2]=attribute;row[3]=value<=UINT32_MAX?value:UINT64_MAX;row[4]=result;
        row[5]=Display13FBMemory::field<uint32_t>(controller,0xE58);
        row[6]=Display13FBMemory::field<uint32_t>(controller,0xE5C);
        row[7]=Display13FBMemory::field<uint32_t>(fb,0x44E0);
    }
    IOLockUnlock(c.lock);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIAttributeHistory",history,sizeof(history));
}

// Stage72 record-only: dedicated bklt/bksv ring. AttributeHistory
// already records both, but it is a shared 16-entry ring (evictable)
// and drops requests that fail its target/controller checks; this
// 8-entry ring records every bklt (event 8) / bksv (event 7) request
// reaching the wrappers, with controller+0xE58/E5C when readable
// (UINT64_MAX otherwise). Rows: seq,event,value,result,E58,E5C.
void XE::recordDSIBrightness(IOService *fb,unsigned event,uintptr_t value,uint32_t result) {
    auto s=callbackXE;auto &c=display13FBPower;
    if(!s->adlnOutputWiring.dsi)return;
    static uint64_t history[2+8*6] {1,0};
    uint64_t e58=UINT64_MAX,e5c=UINT64_MAX;
    if(fb && fb->getMetaClass()->getClassSize()>=0x4B90) {
        auto controller=Display13FBMemory::field<IOService *>(fb,0x1D0);
        if(controller && controller==c.controller && controller==s->adlnTopologyController) {
            e58=Display13FBMemory::field<uint32_t>(controller,0xE58);
            e5c=Display13FBMemory::field<uint32_t>(controller,0xE5C);
        }
    }
    if(c.lock)IOLockLock(c.lock);
    const auto sequence=++history[1];auto row=history+2+((sequence-1)%8)*6;
    row[0]=sequence;row[1]=event;row[2]=value<=UINT32_MAX?value:UINT64_MAX;
    row[3]=result;row[4]=e58;row[5]=e5c;
    if(event==7) {
        ++s->dsiBacklight.bksvSeen;
        s->dsiBacklight.lastBksvValue=value<=UINT32_MAX?uint32_t(value):UINT32_MAX;
        s->dsiBacklight.lastBksvResult=result;
    }
    if(c.lock)IOLockUnlock(c.lock);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIBrightnessHistory",history,sizeof(history));
    if(event==7)s->publishDSIBacklight();
}

void XE::publishDSIBacklight() {
    auto &c=display13FBPower;if(!c.lock)return;
    IOLockLock(c.lock);const auto &b=dsiBacklight;
    // Stage72 v2 extension [11..31]: capture attempts/failMask,
    // bind ctl/period/duty, profile precision/pwmHz/brightness/
    // minimum/controller/transport, bklt request outcome, bksv.
    uint64_t receipt[]={2,b.initialized,b.faulted,b.requested,b.applied,b.pwm.period,b.minimum,
        b.control,b.requests,b.writes,dsiRuntimePower.sleeping,
        b.captureAttempts,b.captureFailMask,b.lastCtl,b.lastPeriod,b.lastDuty,
        b.profPrecision,b.profPwmHz,b.profBrightness,b.profMinimum,
        b.profController,b.profTransport,
        b.reqSeen,b.reqRejected,b.lastReqValue,b.lastReqBranch,b.ownedFailMask,
        b.bksvSeen,b.lastBksvValue,b.lastBksvResult,
        uint64_t(b.dcsAttempts)|(uint64_t(b.dcsLevel)<<32),
        uint64_t(b.dcsOutcome)|(uint64_t(b.dcsErrorA)<<8)|
        (uint64_t(b.dcsErrorC)<<16)|(uint64_t(b.dcsCreditsA)<<24)|
        (uint64_t(b.dcsCreditsC)<<40),
        // Stage77 extension [32..33]: panel reassert attempts/outcome,
        // host errors A/C.
        uint64_t(b.panelAttempts)|(uint64_t(b.panelOutcome)<<32),
        uint64_t(b.panelErrorA)|(uint64_t(b.panelErrorC)<<32)};
    IOLockUnlock(c.lock);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIBacklight",receipt,sizeof(receipt));
}

// Exact donor setAttribute('bksv') stores its 32-bit value at controller+E5C.
// This is user preference bookkeeping, not a hardware brightness command.
uint32_t XE::saveDSIBrightness(IOService *fb,uintptr_t value) {
    auto &c=display13FBPower;
    if(value>UINT32_MAX)return kIOReturnBadArgument;
    if(!c.lock || !dsiModeTarget(fb))return kIOReturnNotReady;
    IOLockLock(c.lock);
    const bool owned=dsiResourcesReady && c.controller && c.controller==adlnTopologyController &&
        Display13FBMemory::field<IOService *>(fb,0x1D0)==c.controller && c.pipe[0].memoryFramebuffer==fb;
    if(owned)*reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(c.controller)+0xE5C)=static_cast<uint32_t>(value);
    IOLockUnlock(c.lock);return owned?kIOReturnSuccess:kIOReturnNotReady;
}


// Stage74: dual-port DCS brightness. VBT Block52 dl_dcs_backlight
// ports=A+C, Block43 precision=12 (max4095), BACKLIGHT_ON sends
// fe00 then 51 0555 (type0x39, BE16) A then C. Caller holds
// c.lock and proved owned/awake/outputHeld; success of bklt is
// unchanged, DCS outcome only recorded. C command bank is A+0x800
// (icl_dsi_regs; function 0x6BC00/link 0x6B894 in boot audit).
// Precheck both ports empty before any write: no half-brightness.
void XE::sendDSIDCSBrightness() {
    auto &c=display13FBPower;auto &b=dsiBacklight;
    ++b.dcsAttempts;b.dcsOutcome=0;b.dcsErrorA=0;b.dcsErrorC=0;
    b.dcsLevel=XELP::DSI::Backlight::dcsLevelFor(b.requested);
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        bool ready() {
            if(!readable(0x45404))return false;
            const auto wells=read(0x45404);
            return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B100 || reg==0x6B104 || reg==0x6B900 || reg==0x6B904)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map};
    XELP::DSI::CommandPort<IO> portA{io,0},portC{io,0x800};
    uint32_t creditsA=0,creditsC=0,lpA=0,lpC=0;
    const bool emptyA=io.ready() && portA.credits(creditsA) &&
        portA.read(0x6B0D8,lpA) && (creditsA&0x1FFF)==0x1040 &&
        !(lpA&((1U<<17)|(1U<<16)|1U));
    const bool emptyC=io.ready() && portC.credits(creditsC) &&
        portC.read(0x6B8D8,lpC) && (creditsC&0x1FFF)==0x1040 &&
        !(lpC&((1U<<17)|(1U<<16)|1U));
    b.dcsCreditsA=creditsA;b.dcsCreditsC=creditsC;
    b.dcsLpA=lpA;b.dcsLpC=lpC;
    if(emptyA)b.dcsOutcome|=1;if(emptyC)b.dcsOutcome|=2;
    if(!emptyA || !emptyC)return;
    XELP::DSI::Host hostA{true},hostC{true};
    const unsigned budget=50000;
    const uint8_t page[]={0xFE,0x00};
    const uint8_t bright[]={0x51,uint8_t(b.dcsLevel>>8),uint8_t(b.dcsLevel)};
    if(hostA.send(portA,0x15,{page,sizeof(page)},budget))b.dcsOutcome|=4;
    if(hostC.send(portC,0x15,{page,sizeof(page)},budget))b.dcsOutcome|=8;
    if(hostA.send(portA,0x39,{bright,sizeof(bright)},budget))b.dcsOutcome|=16;
    if(hostC.send(portC,0x39,{bright,sizeof(bright)},budget))b.dcsOutcome|=32;
    if(hostA.drain(portA,budget))b.dcsOutcome|=64;
    if(hostC.drain(portC,budget))b.dcsOutcome|=128;
    b.dcsErrorA=static_cast<uint32_t>(hostA.error);
    b.dcsErrorC=static_cast<uint32_t>(hostC.error);
    portA.credits(b.dcsCreditsA);portC.credits(b.dcsCreditsC);
}

// Stage115: brightness formalization. 113 settled DCS
// acceptance: S1 morphology only (dual-port LP fe+51,
// same shape as bklt path), 0x0FFF/0x02AA long latch,
// Feng reported bright/dark change over a full round.
// Probe removed; runtime bklt requests (setDSIBrightness,
// after boot DCS 0xFF + panel 0x3FFF complete) queue
// coalesced-to-latest and publisher thread (1s, thread
// context, flip untouched) sends S1 async under c.lock.
// 94 Dry-Run swallow retired: menu slider now drives
// panel. Boot-window bklt stays synchronous (INIT tail
// reassert/BTA ordering preserved). Precheck-empty
// zero-write as stage74; drain proves FIFO empty, not
// acceptance (113 proved acceptance). Receipt mirrors
// flush-only in WEX124BkltReceipt [21..23,26,27].
__attribute__((noinline)) uint32_t XE::sendDSIBkltLevel(
        uint16_t level) {
    auto &c=display13FBPower;auto &b=dsiBacklight;
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        bool ready() {
            if(!readable(0x45404))return false;
            const auto wells=read(0x45404);
            return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B100 || reg==0x6B104 ||
               reg==0x6B900 || reg==0x6B904)
                *reinterpret_cast<volatile uint32_t *>(
                    map->getVirtualAddress()+reg)=value;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map};
    XELP::DSI::CommandPort<IO> portA{io,0},portC{io,0x800};
    uint32_t creditsA=0,creditsC=0,lpA=0,lpC=0;
    const bool emptyA=io.ready() && portA.credits(creditsA) &&
        portA.read(0x6B0D8,lpA) && (creditsA&0x1FFF)==0x1040 &&
        !(lpA&((1U<<17)|(1U<<16)|1U));
    const bool emptyC=io.ready() && portC.credits(creditsC) &&
        portC.read(0x6B8D8,lpC) && (creditsC&0x1FFF)==0x1040 &&
        !(lpC&((1U<<17)|(1U<<16)|1U));
    b.bkltCredits=uint64_t(creditsA)|(uint64_t(creditsC)<<32);
    uint32_t outcome=0;
    if(emptyA)outcome|=1;if(emptyC)outcome|=2;
    if(!emptyA || !emptyC)return outcome;
    XELP::DSI::Host hostA{true},hostC{true};
    const unsigned budget=50000;
    const uint8_t page[]={0xFE,0x00};
    const uint8_t bright[]={0x51,uint8_t(level>>8),
        uint8_t(level)};
    if(hostA.send(portA,0x15,{page,sizeof(page)},
            budget,true))outcome|=4;
    if(hostC.send(portC,0x15,{page,sizeof(page)},
            budget,true))outcome|=8;
    if(hostA.send(portA,0x39,{bright,sizeof(bright)},
            budget,true))outcome|=16;
    if(hostC.send(portC,0x39,{bright,sizeof(bright)},
            budget,true))outcome|=32;
    if(hostA.drain(portA,budget,true))outcome|=64;
    if(hostC.drain(portC,budget,true))outcome|=128;
    return outcome;
}
void XE::dsiBkltTick(uint64_t pub) {
    auto &c=display13FBPower;auto &b=dsiBacklight;
    (void)pub;
    if(!c.lock)return;
    IOLockLock(c.lock);
    if(b.bkltPending && b.profTransport==1 &&
       b.dcsOutcome==0xFF && b.panelOutcome==0x3FFF) {
        const uint32_t seq=b.bkltSeq;
        const uint32_t req=b.requested;
        const uint16_t level=uint16_t(
            XELP::DSI::Backlight::dcsLevelFor(req));
        const uint32_t outcome=sendDSIBkltLevel(level);
        ++b.bkltSends;b.bkltLastOutcome=outcome;
        b.bkltLevel=uint64_t(level)|(uint64_t(req)<<32);
        if(outcome==0xFF) {
            b.bkltSentSeq=seq;
            if(b.bkltSeq==seq)b.bkltPending=0;
        }
        // Incomplete outcome keeps pending: retry next
        // publisher tick with latest requested value.
    }
    b.bkltState=uint64_t(b.bkltPending)|
        (uint64_t(b.bkltSeq&0xFFFF)<<8)|
        (uint64_t(b.bkltSentSeq&0xFFFF)<<24)|
        (uint64_t(b.requested&0xFFFFFF)<<40);
    b.bkltOutcome=uint64_t(b.bkltSends)|
        (uint64_t(b.bkltLastOutcome)<<32);
    IOLockUnlock(c.lock);
    auto &st=display13FBIRQ.state;
    __atomic_store_n(&st.bkltState,b.bkltState,
        __ATOMIC_RELAXED);
    __atomic_store_n(&st.bkltOutcome,b.bkltOutcome,
        __ATOMIC_RELAXED);
    __atomic_store_n(&st.bkltLevel,b.bkltLevel,
        __ATOMIC_RELAXED);
    __atomic_store_n(&st.bkltExtra,b.bkltExtra,
        __ATOMIC_RELAXED);
    __atomic_store_n(&st.bkltCredits,b.bkltCredits,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage124 read-only census (base 122 + this only):
// publisher thread, ~1Hz, zero register writes (the IO
// shim has no write method at all). Tracks GAMMA_MODE /
// PIPE_CSC_MODE / PLANE_COLOR_CTL first/last/min/max/
// changed-count, CSC coeff/offset + bottom colour
// first/last/changed, indexed-palette index/data latest
// (index register is read, never written, so data is
// whatever entry the donor left selected; a changed
// count still proves table mutation at a static index),
// FRMCOUNT + delivered vblanks against wall clock (pipe
// frame rate vs vblank delivery rate), dual-port FRMCTL
// bit0/bit31 asymmetry counts and DSL range. Guarded
// exactly like dsiG99ColorBypass: unpowered/unreadable
// counts a guard fail and reads nothing else. State is
// publisher-only; published flush-only in
// WEX124BkltReceipt [57..79] (layout in boot.inc).
__attribute__((noinline)) void XE::dsiCensusTick() {
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
    } io{display13FBPower.map};
    static const uint32_t regs[]={0x4A480,0x49028,0x701CC,
        0x49010,0x49050,0x70034,0x4A400,0x4A404,0x4A484,
        0x4A488,0x70040,0x70000,0x6B034,0x6B834};
    if(!io.readable(0x45404) || (io.read(0x45404)&0x403)!=0x403) {
        __atomic_add_fetch(&dsiCensusGuardFails,1,
            __ATOMIC_RELAXED);
        return;
    }
    for(uint32_t reg:regs) if(!io.readable(reg)) {
        __atomic_add_fetch(&dsiCensusGuardFails,1,
            __ATOMIC_RELAXED);
        return;
    }
    uint64_t ticks=0,ns=0;clock_get_uptime(&ticks);
    absolutetime_to_nanoseconds(ticks,&ns);
    const uint64_t ms=ns/1000000;
    const uint64_t samples=__atomic_add_fetch(
        &dsiCensusSamples,1,__ATOMIC_RELAXED);
    const bool first=samples==1;
    if(first)__atomic_store_n(&dsiCensusFirstMs,ms,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiCensusLastMs,ms,__ATOMIC_RELAXED);
    const uint64_t vblanks=__atomic_load_n(
        &display13FBIRQ.state.vblanks[0],__ATOMIC_RELAXED);
    if(first)__atomic_store_n(&dsiCensusVblanksFirst,
        vblanks,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiCensusVblanksLast,vblanks,
        __ATOMIC_RELAXED);
    const uint32_t frm=io.read(0x70040);
    if(first)__atomic_store_n(&dsiCensusFrmFirst,frm,
        __ATOMIC_RELAXED);
    __atomic_store_n(&dsiCensusFrmLast,frm,__ATOMIC_RELAXED);
    static const uint32_t tracked[]={0x4A480,0x49028,0x701CC};
    for(unsigned i=0;i<3;++i) {
        const uint32_t v=io.read(tracked[i]);
        if(first) {
            __atomic_store_n(&dsiCensusFirst[i],v,
                __ATOMIC_RELAXED);
            __atomic_store_n(&dsiCensusMin[i],v,
                __ATOMIC_RELAXED);
            __atomic_store_n(&dsiCensusMax[i],v,
                __ATOMIC_RELAXED);
        } else {
            if(v!=__atomic_load_n(&dsiCensusLast[i],
                   __ATOMIC_RELAXED))
                __atomic_add_fetch(&dsiCensusChanged[i],1,
                    __ATOMIC_RELAXED);
            if(v<__atomic_load_n(&dsiCensusMin[i],
                   __ATOMIC_RELAXED))
                __atomic_store_n(&dsiCensusMin[i],v,
                    __ATOMIC_RELAXED);
            if(v>__atomic_load_n(&dsiCensusMax[i],
                   __ATOMIC_RELAXED))
                __atomic_store_n(&dsiCensusMax[i],v,
                    __ATOMIC_RELAXED);
        }
        __atomic_store_n(&dsiCensusLast[i],v,
            __ATOMIC_RELAXED);
    }
    static const uint32_t aux[]={0x49010,0x49050,0x70034};
    for(unsigned i=0;i<3;++i) {
        const uint32_t v=io.read(aux[i]);
        if(first)__atomic_store_n(&dsiCensusAuxFirst[i],v,
            __ATOMIC_RELAXED);
        else if(v!=__atomic_load_n(&dsiCensusAuxLast[i],
                    __ATOMIC_RELAXED))
            __atomic_add_fetch(&dsiCensusAuxChanged[i],1,
                __ATOMIC_RELAXED);
        __atomic_store_n(&dsiCensusAuxLast[i],v,
            __ATOMIC_RELAXED);
    }
    static const uint32_t pal[]={0x4A400,0x4A404,0x4A484,
        0x4A488};
    for(unsigned i=0;i<4;++i) {
        const uint32_t v=io.read(pal[i]);
        if(!first && (i==1 || i==3) &&
           v!=__atomic_load_n(&dsiCensusPal[i],
               __ATOMIC_RELAXED))
            __atomic_add_fetch(&dsiCensusPalChanged[i/2],1,
                __ATOMIC_RELAXED);
        __atomic_store_n(&dsiCensusPal[i],v,
            __ATOMIC_RELAXED);
    }
    const uint32_t frmA=io.read(0x6B034),frmC=io.read(0x6B834);
    if((frmA&1)!=(frmC&1))
        __atomic_add_fetch(&dsiCensusAsym0,1,
            __ATOMIC_RELAXED);
    if((frmA>>31)!=(frmC>>31))
        __atomic_add_fetch(&dsiCensusAsym31,1,
            __ATOMIC_RELAXED);
    __atomic_store_n(&dsiCensusFrmctlA,frmA,__ATOMIC_RELAXED);
    __atomic_store_n(&dsiCensusFrmctlC,frmC,__ATOMIC_RELAXED);
    const uint32_t dsl=io.read(0x70000);
    if(dsl!=UINT32_MAX) {
        if(first || dsl<__atomic_load_n(&dsiCensusDslMin,
               __ATOMIC_RELAXED))
            __atomic_store_n(&dsiCensusDslMin,dsl,
                __ATOMIC_RELAXED);
        if(first || dsl>__atomic_load_n(&dsiCensusDslMax,
               __ATOMIC_RELAXED))
            __atomic_store_n(&dsiCensusDslMax,dsl,
                __ATOMIC_RELAXED);
    }
    __atomic_store_n(&dsiGateDirty,1U,__ATOMIC_RELEASE);
}

// Stage77: dual-port panel-state reassert. Stage76 proved C-port
// periodic补位 persistent yet still black; backlight/DCS/Plane/
// FRMCTL all closed. VBT INIT tail dual-sent 53 20, 35 00, 29 in
// GOP era, but panel state after macOS takeover was never
// verified (drain proves FIFO empty, not panel acceptance), and
// the gate9 power path never calls org (state2 already-2 noop,
// else Unsupported; stop/power sequences need test boot-args),
// so nothing in-tree sends 0x28/0x10 to close the panel.
// Reassert once after a complete bklt: 53=0x20 (type0x15) ->
// 35 00 (type0x15) -> 29 (type0x05), A then C per step, same
// precheck-both-empty zero-write morphology as stage74.
// Caller holds c.lock; outcome only recorded, bklt unchanged.
void XE::sendDSIPanelReassert() {
    auto &c=display13FBPower;auto &b=dsiBacklight;
    ++b.panelAttempts;b.panelOutcome=0;b.panelErrorA=0;b.panelErrorC=0;
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        bool ready() {
            if(!readable(0x45404))return false;
            const auto wells=read(0x45404);
            return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B100 || reg==0x6B104 || reg==0x6B900 || reg==0x6B904)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map};
    XELP::DSI::CommandPort<IO> portA{io,0},portC{io,0x800};
    uint32_t creditsA=0,creditsC=0,lpA=0,lpC=0;
    const bool emptyA=io.ready() && portA.credits(creditsA) &&
        portA.read(0x6B0D8,lpA) && (creditsA&0x1FFF)==0x1040 &&
        !(lpA&((1U<<17)|(1U<<16)|1U));
    const bool emptyC=io.ready() && portC.credits(creditsC) &&
        portC.read(0x6B8D8,lpC) && (creditsC&0x1FFF)==0x1040 &&
        !(lpC&((1U<<17)|(1U<<16)|1U));
    if(emptyA)b.panelOutcome|=1;if(emptyC)b.panelOutcome|=2;
    if(!emptyA || !emptyC)return;
    XELP::DSI::Host hostA{true},hostC{true};
    const unsigned budget=50000;
    // Stage82: full VBT INIT tail. Stage77 reasserted only
    // 53/35/29 and stayed black; direct vbt.bin decode shows
    // 53 20 -> 35 00 -> 44 04c4 -> 11 sleep-out -> 150ms ->
    // 29. If the panel fell into sleep during takeover a lone
    // 29 is ignored. Same precheck zero-write morphology.
    const uint8_t ctrl[]={0x53,0x20};
    const uint8_t tear[]={0x35,0x00};
    const uint8_t scan[]={0x44,0x04,0xC4};
    const uint8_t wake[]={0x11};
    const uint8_t on[]={0x29};
    if(hostA.send(portA,0x15,{ctrl,sizeof(ctrl)},budget))b.panelOutcome|=4;
    if(hostC.send(portC,0x15,{ctrl,sizeof(ctrl)},budget))b.panelOutcome|=8;
    if(hostA.send(portA,0x15,{tear,sizeof(tear)},budget))b.panelOutcome|=16;
    if(hostC.send(portC,0x15,{tear,sizeof(tear)},budget))b.panelOutcome|=32;
    if(hostA.send(portA,0x39,{scan,sizeof(scan)},budget))b.panelOutcome|=64;
    if(hostC.send(portC,0x39,{scan,sizeof(scan)},budget))b.panelOutcome|=128;
    if(hostA.send(portA,0x05,{wake,sizeof(wake)},budget))b.panelOutcome|=256;
    if(hostC.send(portC,0x05,{wake,sizeof(wake)},budget))b.panelOutcome|=512;
    IODelay(150000);
    if(hostA.send(portA,0x05,{on,sizeof(on)},budget))b.panelOutcome|=1024;
    if(hostC.send(portC,0x05,{on,sizeof(on)},budget))b.panelOutcome|=2048;
    if(hostA.drain(portA,budget))b.panelOutcome|=4096;
    if(hostC.drain(portC,budget))b.panelOutcome|=8192;
    b.panelErrorA=static_cast<uint32_t>(hostA.error);
    b.panelErrorC=static_cast<uint32_t>(hostC.error);
}


// Stage80: dual-port DCS BTA read audit. DSC/TE/PPS closed
// (79 pipe PPS consistent, DSCA/C zero by design ver>=12);
// drain only proved FIFO empty, panel acceptance unproven.
// i915 icl_dsi_regs: RXCTL 0x6B0D4/0x6B8D4 (bit16 read
// unloads DW, bits15..10 triggers, [7:0] RX payload DW),
// INTR_IDENT 0x6B074/0x6B874 bit30 RX data/BTA terminated.
// i915 host transfer has no rx path, RX data register is
// unpublished; snapshot candidate bank 0x6B108..0x6B124
// before/after each read so response data is captured
// wherever it lands. Read DT 0x06 LP, cmd in param byte;
// first set max return size 2 (DT 0x37). Precheck both
// ports empty + RX DW==0, any fail zero sends. Caller holds
// c.lock; outcome only recorded, bklt unchanged. Receipt
// WEX124BtaReceipt 64 words: [0]=1|attempts<<8|outcome<<16
// [1]=preRxctlA|preRxctlC<<32 [2]=preIntrA|preIntrC<<32
// [3]=timeoutsA PWAIT|HSTX<<32 [4]=LPRX|TA<<32 (A)
// [5]=same C pwait/hstx [6]=C lprx/ta
// per cmd i,port q at [7+(i*2+q)*4]: rxctl|intr<<32,
// 108|10C<<32, 110|114<<32, 118|11C<<32 (post-read).
// [55]=post creditsA|C<<32 [56]=post lpA|C<<32.
__attribute__((noinline)) void XE::sendDSIBtaRead() {
    auto &c=display13FBPower;auto &b=dsiBacklight;
    ++b.btaAttempts;b.btaOutcome=0;
    struct IO:Display13FBBootIO {
        IO(IOMemoryMap *m):Display13FBBootIO{m}{}
        bool ready() {
            if(!readable(0x45404))return false;
            const auto wells=read(0x45404);
            return wells!=UINT32_MAX && (wells&0x403)==0x403;
        }
        void write(uint32_t reg,uint32_t value) {
            if(reg==0x6B100 || reg==0x6B900)
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
        void delayUs(unsigned us){IODelay(us);}
    } io{c.map};
    XELP::DSI::CommandPort<IO> portA{io,0},portC{io,0x800};
    auto rd=[&](uint32_t reg)->uint32_t{
        uint32_t v=UINT32_MAX;
        if(io.ready() && io.readable(reg))v=io.read(reg);
        return v;
    };
    uint32_t creditsA=0,creditsC=0,lpA=0,lpC=0;
    const uint32_t rxA=rd(0x6B0D4),rxC=rd(0x6B8D4);
    const bool emptyA=io.ready() && portA.credits(creditsA) &&
        portA.read(0x6B0D8,lpA) && (creditsA&0x1FFF)==0x1040 &&
        !(lpA&((1U<<17)|(1U<<16)|1U)) && rxA!=UINT32_MAX && !(rxA&0xFF);
    const bool emptyC=io.ready() && portC.credits(creditsC) &&
        portC.read(0x6B8D8,lpC) && (creditsC&0x1FFF)==0x1040 &&
        !(lpC&((1U<<17)|(1U<<16)|1U)) && rxC!=UINT32_MAX && !(rxC&0xFF);
    if(emptyA)b.btaOutcome|=1;if(emptyC)b.btaOutcome|=2;
    dsiG99Bta[1]=uint64_t(rxA)|(uint64_t(rxC)<<32);
    dsiG99Bta[2]=uint64_t(rd(0x6B074))|(uint64_t(rd(0x6B874))<<32);
    dsiG99Bta[3]=uint64_t(rd(0x6B040))|(uint64_t(rd(0x6B044))<<32);
    dsiG99Bta[4]=uint64_t(rd(0x6B048))|(uint64_t(rd(0x6B04C))<<32);
    dsiG99Bta[5]=uint64_t(rd(0x6B840))|(uint64_t(rd(0x6B844))<<32);
    dsiG99Bta[6]=uint64_t(rd(0x6B848))|(uint64_t(rd(0x6B84C))<<32);
    dsiG99Bta[0]=1|(uint64_t(b.btaAttempts)<<8)|(uint64_t(b.btaOutcome)<<16);
    if(!emptyA || !emptyC)return;
    XELP::DSI::CommandPort<IO> *ports[2]={&portA,&portC};
    const uint32_t base[2]={0,0x800};
    // Set maximum return packet size = 2 bytes, A then C.
    for(unsigned q=0;q<2;++q) {
        ports[q]->header((1U<<30)|(2U<<8)|0x37);
        for(unsigned us=0;us<5000;us+=10) {
            uint32_t cr=0;if(ports[q]->credits(cr) && (cr&0x1FFF)==0x1040)break;
            IODelay(10);
        }
        uint32_t cr=0;
        if(ports[q]->credits(cr) && (cr&0x1FFF)==0x1040)
            b.btaOutcome|=q?8:4;
    }
    const uint8_t cmds[6]={0x0A,0x0B,0x0C,0x0D,0x0E,0x52};
    for(unsigned i=0;i<6;++i) for(unsigned q=0;q<2;++q) {
        const uint32_t bs=base[q];
        ports[q]->header((1U<<30)|(uint32_t(cmds[i])<<8)|0x06);
        uint32_t rx=0,intr=0;
        for(unsigned us=0;us<5000;us+=10) {
            rx=rd(0x6B0D4+bs);intr=rd(0x6B074+bs);
            if((rx&0xFF) || (intr&(1U<<30)))break;
            IODelay(10);
        }
        if(rx&0xFF)b.btaOutcome|=q?32:16;
        uint64_t *dst=&dsiG99Bta[7+(i*2+q)*4];
        dst[0]=uint64_t(rx)|(uint64_t(intr)<<32);
        dst[1]=uint64_t(rd(0x6B108+bs))|(uint64_t(rd(0x6B10C+bs))<<32);
        dst[2]=uint64_t(rd(0x6B110+bs))|(uint64_t(rd(0x6B114+bs))<<32);
        dst[3]=uint64_t(rd(0x6B118+bs))|(uint64_t(rd(0x6B11C+bs))<<32);
        // Let LP settle before next packet on either port.
        for(unsigned us=0;us<5000;us+=10) {
            uint32_t lp=0;
            if(ports[q]->read(0x6B0D8+bs,lp) && !(lp&(1U<<17)))break;
            IODelay(10);
        }
    }
    uint32_t crA=0,crC=0,lp2A=0,lp2C=0;
    portA.credits(crA);portC.credits(crC);
    portA.read(0x6B0D8,lp2A);portC.read(0x6B8D8,lp2C);
    if((crA&0x1FFF)==0x1040 && !(lp2A&((1U<<17)|(1U<<16)|1U)))b.btaOutcome|=64;
    if((crC&0x1FFF)==0x1040 && !(lp2C&((1U<<17)|(1U<<16)|1U)))b.btaOutcome|=128;
    dsiG99Bta[55]=uint64_t(crA)|(uint64_t(crC)<<32);
    dsiG99Bta[56]=uint64_t(lp2A)|(uint64_t(lp2C)<<32);
    dsiG99Bta[0]=1|(uint64_t(b.btaAttempts)<<8)|(uint64_t(b.btaOutcome)<<16);
}

// The caller holds the same framebuffer mutex as stop/resume. Deferred requests
// update only software; the panel-on sequence applies PWM before its enable GPIO.
uint32_t XE::setDSIBrightness(IOService *fb,uintptr_t value) {
    auto &c=display13FBPower;
    ++dsiBacklight.reqSeen;
    dsiBacklight.lastReqValue=value<=UINT32_MAX?uint32_t(value):UINT32_MAX;
    if(value>XELP::DSI::Backlight::Maximum) {
        ++dsiBacklight.reqRejected;dsiBacklight.lastReqBranch=1;
        if(c.lock)publishDSIBacklight();
        return kIOReturnBadArgument;
    }
    if(!c.lock || !dsiModeTarget(fb)) {
        ++dsiBacklight.reqRejected;dsiBacklight.lastReqBranch=2;
        if(c.lock)publishDSIBacklight();
        return kIOReturnNotReady;
    }
    const bool awake=dsiNativeUpdateAllowed(fb);
    IOLockLock(c.lock);
    const bool owned=dsiResourcesReady && dsiBacklight.initialized && !dsiRuntimePower.failed &&
        !dsiBacklight.faulted && !c.memoryFaulted && !c.clockFaulted && !c.watermarkFaulted &&
        !c.bridge.state.faulted && !c.bridge.state.suspended && !c.dbuf.faulted &&
        c.pipe[0].memoryFramebuffer==fb && !c.pipe[0].destroyingPath &&
        Display13FBMemory::field<IOService *>(fb,0x1D0)==c.controller &&
        c.controller==adlnTopologyController && adlnWriterMappingBound();
    const bool deferred=owned && dsiPowerTest && dsiRuntimePower.sleeping && dsiStopAttempted &&
        dsiStop.complete() && dsiPanelStop.complete && dsiIRQParked && !dsiMemoryReleased && !dsiDDIReleased;
    struct IO:Display13FBBootIO {
        bool owned;IO(IOMemoryMap *m,bool o):Display13FBBootIO{m},owned(o){}
        bool ready(){return owned;}
        void write(uint32_t reg,uint32_t value) {
            if(owned && reg==XELP::DSI::Backlight::Duty && readable(reg))
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
    } io{c.map,owned && awake && !dsiStopAttempted};
    const bool accepted=owned && (deferred || (io.ready() && c.bridge.outputHeld(io,0,0))) && dsiBacklight.request(value);
    const bool complete=accepted && (deferred || dsiBacklight.apply(io));
    // Stage72 record-only outcome. ownedFailMask bits: 1 resources,
    // 2 initialized,4 runtimeFailed,8 backlightFaulted,16 memory,
    // 32 clock,64 watermark,128 bridgeFaulted,256 bridgeSuspended,
    // 512 dbuf,1024 fbMismatch,2048 destroying,4096 controller,
    // 8192 topology,16384 writerMapping.
    dsiBacklight.ownedFailMask=owned?0:
        (!dsiResourcesReady?1U:0)|(!dsiBacklight.initialized?2U:0)|
        (dsiRuntimePower.failed?4U:0)|(dsiBacklight.faulted?8U:0)|
        (c.memoryFaulted?16U:0)|(c.clockFaulted?32U:0)|
        (c.watermarkFaulted?64U:0)|(c.bridge.state.faulted?128U:0)|
        (c.bridge.state.suspended?256U:0)|(c.dbuf.faulted?512U:0)|
        (c.pipe[0].memoryFramebuffer!=fb?1024U:0)|
        (c.pipe[0].destroyingPath?2048U:0)|
        (Display13FBMemory::field<IOService *>(fb,0x1D0)!=c.controller?4096U:0)|
        (c.controller!=adlnTopologyController?8192U:0)|
        (!adlnWriterMappingBound()?16384U:0);
    dsiBacklight.lastReqBranch=complete?0:!owned?3:!accepted?4:5;
    if(!complete)++dsiBacklight.reqRejected;
    // Stage115: 94 Dry-Run retired (113 DCS acceptance
    // settled). Boot-window bklt (DCS/panel incomplete)
    // stays synchronous physical send + INIT reassert;
    // runtime bklt queues coalesced latest for publisher
    // async S1 send (dsiBkltTick), flip/menu path never
    // waits on DCS drain.
    const bool bkltAsync=complete && !deferred &&
        dsiBacklight.profTransport==1 &&
        dsiBacklight.dcsOutcome==0xFF &&
        dsiBacklight.panelOutcome==0x3FFF;
    if(bkltAsync) {
        dsiBacklight.bkltPending=1;
        ++dsiBacklight.bkltSeq;
    } else if(complete && !deferred &&
        dsiBacklight.profTransport==1) {
        sendDSIDCSBrightness();
        if(dsiBacklight.panelOutcome!=0x3FFF)sendDSIPanelReassert();
        if(!dsiBacklight.profBtaDisabled && dsiBacklight.btaAttempts<3 &&
           !(dsiBacklight.btaOutcome&0x30))sendDSIBtaRead();
    }
    // The donor getter returns this 16-bit requested value with range 0..65535.
    if(complete)*reinterpret_cast<uint32_t *>(static_cast<uint8_t *>(c.controller)+0xE58)=dsiBacklight.requested;
    IOLockUnlock(c.lock);publishDSIBacklight();
    return complete?kIOReturnSuccess:kIOReturnNotReady;
}

uint32_t XE::wrapDSISetConnectionAttribute(IOService *fb,int32_t connection,uint32_t attribute,uintptr_t value) {
    G64EntryGuard g64Entry(callbackXE,5);
    recordDSIClient(fb,8,attribute,UINT32_MAX);
    const auto result=[&]() -> uint32_t {
        int token=0;
        if(callbackXE->adlnOutputWiring.dsi) {
            if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return kIOReturnNotReady;
            DSIModeScope scope(fb);if(!scope.lock)return kIOReturnNotReady;
            if(dsiLifecycleTarget(fb,Display13FBMemory::singlePath<OSObject *>(fb))) {
                if(connection!=0)return kIOReturnUnsupported;
                if(attribute==0x626B6C74)return callbackXE->setDSIBrightness(fb,value);
                if(XELP::DSI::AppleAdapter::transportConnectionAttribute(attribute))return kIOReturnUnsupported;
                token=beginDSIFramebufferWriter(fb);if(token<0)return kIOReturnNotReady;
            }
        }
        const auto result=FunctionCast(wrapDSISetConnectionAttribute,callbackXE->orgDSIAttributes[1])(fb,connection,attribute,value);
        endDSINativeWriter(token);return result;
    }();
    recordDSIClient(fb,8,attribute,result);
    recordDSIAttribute(fb,8,attribute,value,result);
    // Stage118 census: setAttributeForConnection.
    if(callbackXE->adlnOutputWiring.dsi)
        Display13FBIRQ::recordAttrCensus(display13FBIRQ.state,
            true,connection,attribute,result,value);
    if(attribute==0x626B6C74)recordDSIBrightness(fb,8,value,result);
    return result;
}



bool XE::failedDSIWakeFor(IOService *fb) const {
    if((!__atomic_load_n(&dsiWakeDegraded,__ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&dsiWakeIncomplete,__ATOMIC_ACQUIRE)) || !fb ||
       strcmp(fb->getMetaClass()->getClassName(),"AppleIntelFramebuffer") ||
       fb->getMetaClass()->getClassSize()<0x4B90 ||
       Display13FBMemory::field<IOService *>(fb,0x1D0)!=adlnTopologyController)return false;
    if(__atomic_add_fetch(&callbackXE->dsiWakeRejections,1,__ATOMIC_RELAXED)==1)
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIWakeRecoveryRejected",true);
    return true;
}


uint32_t XE::wrapDSISetStream(IOService *controller,IOService *fb,OSObject *path,const void *timing) {
    if(callbackXE->adlnOutputWiring.dsi) {
        if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return kIOReturnNotReady;
        DSIModeScope scope(fb);if(!scope.lock)return kIOReturnNotReady;
        if(dsiLifecycleTarget(fb,path))return kIOReturnNotReady;
    }
    return FunctionCast(wrapDSISetStream,callbackXE->orgDSIAttributes[3])(controller,fb,path,timing);
}


bool XE::processDSINativeTransactions(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size) {
    const char *symbols[]={
        "__ZN21AppleIntelFramebuffer22PerformFlipTransactionEP30IOAccelDisplayPipeTransaction2yP21FlipTransactionParams",
        "__ZN21AppleIntelFramebuffer23PerformGammaTransactionEP30IOAccelDisplayPipeTransaction2P20GammaTransactionArgs",
        "__ZN21AppleIntelFramebuffer21PerformCscTransactionEP30IOAccelDisplayPipeTransaction2P29IOAccelDisplayPipeColorMatrixyb",
        "__ZN21AppleIntelFramebuffer28PerformPlaneGammaTransactionEP30IOAccelDisplayPipeTransaction2b",
        "__ZN21AppleIntelFramebuffer13setGammaTableEjjjPvb"};
    const uint32_t offsets[]={0x2B602,0x2C800,0x2D03C,0x2D838,0x36E72};
    // Whole prologues; no relocated RIP-relative counter in these 17 bytes.
    const uint8_t entries[][17]={
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x48},
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x38},
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x38},
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x68},
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x58}};
    if(!display13FramebufferRequested || size<0x36E83)return false;
    for(unsigned i=0;i<5;++i) {
        const auto fn=patcher.solveSymbol<mach_vm_address_t>(index,symbols[i],address,size);patcher.clearError();
        if(fn!=address+offsets[i] || memcmp(reinterpret_cast<void *>(fn),entries[i],17))return false;
    }
    KernelPatcher::RouteRequest routes[]={
        {symbols[0],wrapDSIFlipTransaction,orgDSITransaction[0]},
        {symbols[1],wrapDSIGammaTransaction,orgDSITransaction[1]},
        {symbols[2],wrapDSICscTransaction,orgDSITransaction[2]},
        {symbols[3],wrapDSIPlaneGammaTransaction,orgDSITransaction[3]},
        {symbols[4],wrapDSISetGammaTable,orgDSITransaction[4]}};
    const bool ready=patcher.routeMultiple(index,routes,arrsize(routes),address,size);patcher.clearError();return ready;
}

bool XE::processDSINativeWriters(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size) {
    const char *symbols[]={
        "__ZN31AppleIntelFramebufferController16hwSetCursorImageEP21AppleIntelFramebufferP20IOHardwareCursorInfo",
        "__ZN31AppleIntelFramebufferController16hwSetCursorStateEP21AppleIntelFramebufferiibb"};
    const uint32_t offsets[]={0x558F6,0x55DA8};
    const uint8_t entries[][20]={
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x28,0x49,0x89,0xD4},
        {0x55,0x48,0x89,0xE5,0x41,0x57,0x41,0x56,0x41,0x55,0x41,0x54,0x53,0x48,0x83,0xEC,0x38,0x45,0x89,0xCE}};
    if(!display13FramebufferRequested || size<=0x55DBC)return false;
    for(unsigned i=0;i<2;++i) {
        const auto fn=patcher.solveSymbol<mach_vm_address_t>(index,symbols[i],address,size);patcher.clearError();
        if(fn!=address+offsets[i] || memcmp(reinterpret_cast<void *>(fn),entries[i],20))return false;
    }
    KernelPatcher::RouteRequest routes[]={
        {symbols[0],wrapDSICursorImage,orgDSICursor[0]},
        {symbols[1],wrapDSICursorState,orgDSICursor[1]}};
    const bool ready=patcher.routeMultiple(index,routes,arrsize(routes),address,size);patcher.clearError();return ready;
}

// The whole freeDisplayPathResources body also touches global audio and can
// reset a normal DDI port. Keep only its audited CPU leaves for the DSI path.
bool XE::processDSIPathDisposal(KernelPatcher &patcher,size_t index,mach_vm_address_t address,size_t size) {
    const char *symbols[]={
        "__ZN31AppleIntelFramebufferController9freePlaneEP15AppleIntelPlane",
        "__ZN31AppleIntelFramebufferController10freeScalerEP16AppleIntelScaler",
        "__ZN21AppleIntelFramebuffer17detachDisplayPathEP21AppleIntelDisplayPath",
        "__ZN21AppleIntelFramebuffer17removeDisplayPathEP21AppleIntelDisplayPath"};
    const uint32_t offsets[]={0x5751C,0x5739A,0x67FB4,0x68EA4};
    const uint8_t entries[][16]={
        {0x55,0x48,0x89,0xE5,0x48,0xFF,0x05,0xC9,0x96,0x08,0x00,0x48,0x85,0xF6,0x74,0x50},
        {0x55,0x48,0x89,0xE5,0x48,0xFF,0x05,0xEB,0x97,0x08,0x00,0x48,0x85,0xF6,0x74,0x20},
        {0x55,0x48,0x89,0xE5,0x48,0xFF,0x05,0x19,0xC5,0x07,0x00,0x48,0x8B,0x05,0x0A,0xC5},
        {0x55,0x48,0x89,0xE5,0x41,0x56,0x53,0x48,0xFF,0x05,0xEE,0xB8,0x07,0x00,0x48,0x8B}};
    if(size<=0x138BB8)return false;
    mach_vm_address_t functions[4] {};
    for(unsigned i=0;i<4;++i) {
        functions[i]=patcher.solveSymbol<mach_vm_address_t>(index,symbols[i],address,size);patcher.clearError();
        if(functions[i]!=address+offsets[i] || memcmp(reinterpret_cast<void *>(functions[i]),entries[i],16))return false;
    }
    const auto map=patcher.solveSymbol<mach_vm_address_t>(index,"__ZN31AppleIntelFramebufferController12fPipeToFBMapE",address,size);
    patcher.clearError();if(map!=address+0x138BB0)return false;
    dsiFreePlane=functions[0];dsiFreeScaler=functions[1];dsiDetachPath=functions[2];dsiRemovePath=functions[3];dsiPipeMap=map;
    return true;
}

// Caller retains FB/path, owns its recursive mutex, and has detached its DDB
// reservation. Gate ownership excludes queued native work across PG put and
// CPU disposal. A failed put leaves the native path arrays and objects intact.
bool XE::disposeDSIPath(IOService *fb,OSObject *path) {
    auto &c=display13FBPower;
    if(!c.lock || !fb || !path || fb->getMetaClass()->getClassSize()<0x4B90 ||
       path->getMetaClass()->getClassSize()<0x3730 || !dsiFreePlane || !dsiFreeScaler ||
       !dsiDetachPath || !dsiRemovePath || !dsiPipeMap ||
       !adlnWorkLoopInGate || !adlnWorkLoopTryClose || !adlnWorkLoopOpen)return false;
    IOLockLock(c.lock);auto loop=c.workLoop;if(loop)loop->retain();IOLockUnlock(c.lock);
    if(!loop)return false;
    const bool inGate=reinterpret_cast<bool (*)(const IOWorkLoop *)>(adlnWorkLoopInGate)(loop);
    const bool acquired=!inGate && reinterpret_cast<bool (*)(IOWorkLoop *)>(adlnWorkLoopTryClose)(loop);
    if(!inGate && !acquired){loop->release();return false;}
    uint64_t record[14] {1};IOLockLock(c.lock);
    auto controller=static_cast<IOService *>(c.controller);
    auto port=c.dsiPort;
    auto plane=Display13FBMemory::field<OSObject *>(path,0x32C8);
    auto scaler=Display13FBMemory::field<OSObject *>(path,0x32C0);
    auto planeScaler=plane && plane->getMetaClass()->getClassSize()>=0x1C8 ? Display13FBMemory::field<OSObject *>(plane,0x88) : nullptr;
    auto pipeMap=*reinterpret_cast<IOService ***>(dsiPipeMap);
    const auto scalerOwned=[&](OSObject *o) {
        return !o || (o->getMetaClass()->getClassSize()>=0x58 &&
            Display13FBMemory::field<IOService *>(o,0x10)==fb && Display13FBMemory::field<uint8_t>(o,0x20)==1 &&
            Display13FBMemory::field<uint32_t>(o,0x18)==0);
    };
    bool planeTailEmpty=true;for(unsigned i=1;i<5;++i)if(Display13FBMemory::field<uintptr_t>(path,0x32C8+8*i))planeTailEmpty=false;
    const auto attached=Display13FBMemory::field<uint32_t>(fb,0x4A00);
    const auto irqIdle=[&]() {
        auto &irq=display13FBIRQ;
        if(!controller || controller->getMetaClass()->getClassSize()<0x1C20 || !adlnIRQOwner(controller) || !irq.lock)return false;
        const auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        const bool idle=!irq.state.faulted && !irq.quiescing && !irq.blockedPipes &&
            !(irq.state.active&1) && !(irq.admittedPipes&1) && irq.scopes.total==irq.handlers &&
            !irq.scopes.display && !irq.softwareHandlers &&
            !(__atomic_load_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+0xE08),__ATOMIC_ACQUIRE)&Display13FBIRQ::pipeEvents(0)) &&
            !__atomic_load_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+0xE0C),__ATOMIC_ACQUIRE) &&
            !(__atomic_load_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+0xE10),__ATOMIC_ACQUIRE)&3U);
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);return idle;
    };
    const bool irqBefore=irqIdle();record[12]=irqBefore;
    const bool ready=irqBefore && !c.dsiNativeWriters && adlnOutputWiring.dsi==1 && controller && controller==adlnTopologyController &&
        controller->getMetaClass()->getClassSize()>=0x1C20 && c.workLoop==loop &&
        Display13FBMemory::field<IOWorkLoop *>(controller,0xE00)==loop &&
        Display13FBMemory::field<IOService *>(fb,0x1D0)==controller &&
        Display13FBMemory::field<IOService *>(path,0x32B0)==fb &&
        Display13FBMemory::field<uint32_t>(path,0x3640)==0 && Display13FBMemory::field<uint32_t>(path,0x3644)==1 &&
        c.pipe[0].memoryFramebuffer==fb && c.pipe[0].destroyingPath && !c.pipe[0].publishedScanout && !c.pipe[0].scanout.record &&
        !c.memoryFaulted && !c.clockFaulted && !c.bridge.state.faulted && !c.bridge.state.suspended && !c.dbuf.faulted &&
        !(c.dbuf.selected&1) && !c.dbuf.pipe[0].consumers && !c.dbuf.pipe[0].unretired &&
        dsiStop.complete() && dsiClockStop.complete() && dsiIRQParked && dsiDDIReleased && dsiMemoryReleased && !dsiPGReleased &&
        c.bridge.bootAdopted && c.bridge.bootPath==reinterpret_cast<uintptr_t>(path) && c.bridge.bootPort==0 &&
        !c.bridge.bootPGProtected && c.bridge.pgRefs[0]==1 && !c.bridge.ddiRefs[0] &&
        Display13FBMemory::field<uint8_t>(fb,0x4288)==0xFF && !Display13FBMemory::field<uintptr_t>(fb,0x4348) &&
        port && port->getMetaClass()->getClassSize()>=0x580 && Display13FBMemory::field<OSObject *>(path,0x3648)==port &&
        Display13FBMemory::field<uint32_t>(port,0x550)==1 && Display13FBMemory::field<uint32_t>(port,0x554)<=3 &&
        !Display13FBMemory::field<uintptr_t>(path,0x32B8) && planeTailEmpty &&
        plane && plane->getMetaClass()->getClassSize()>=0x1C8 && Display13FBMemory::field<IOService *>(plane,0x68)==fb &&
        Display13FBMemory::field<OSObject *>(plane,0x70)==path && Display13FBMemory::field<uint32_t>(plane,0x78)==0 &&
        scalerOwned(scaler) && scalerOwned(planeScaler) &&
        Display13FBMemory::field<uint32_t>(fb,0x49E8)==1 && Display13FBMemory::field<OSObject *>(fb,0x49F0)==path &&
        attached<=1 && Display13FBMemory::field<OSObject *>(fb,0x4A08)==(attached ? path : nullptr) && pipeMap && pipeMap[0]==fb;
    record[1]=ready;record[2]=c.bridge.pgRefs[0];record[3]=c.dbuf.selected;record[4]=attached;
    auto power=c.power;IOLockUnlock(c.lock);
    const bool put=ready && power && adlnPowerReference(power,2,1);
    IOLockLock(c.lock);
    if(put)dsiPGReleased=c.power==power && c.controller==controller && !c.bridge.state.faulted &&
        !c.bridge.pgRefs[0] && !c.bridge.pgLease[0].owner;
    record[5]=put;record[6]=dsiPGReleased;record[7]=c.bridge.pgRefs[0];
    bool removed=false;const bool irqAfter=put && irqIdle();record[13]=irqAfter;
    if(irqAfter && dsiPGReleased && !c.memoryFaulted && !c.dbuf.faulted && !c.clockFaulted &&
       c.pipe[0].memoryFramebuffer==fb && *reinterpret_cast<IOService ***>(dsiPipeMap)==pipeMap && pipeMap[0]==fb) {
        // These leaves only update CPU objects; no power or MMIO callback.
        reinterpret_cast<void (*)(IOService *,OSObject *)>(dsiFreePlane)(controller,plane);
        reinterpret_cast<void (*)(IOService *,OSObject *)>(dsiFreeScaler)(controller,scaler);
        if(Display13FBMemory::field<uint32_t>(port,0x554)==3)
            *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(port)+0x554)=2;
        // The normal setPortMode(0) could reset DDI. Hardware is already stopped.
        if(!Display13FBMemory::field<uint32_t>(port,0x554))
            *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(port)+0x550)=0;
        *reinterpret_cast<OSObject **>(reinterpret_cast<uint8_t *>(path)+0x3648)=nullptr;
        reinterpret_cast<void (*)(IOService *,OSObject *)>(dsiDetachPath)(fb,path);
        reinterpret_cast<void (*)(IOService *,OSObject *)>(dsiRemovePath)(fb,path);
        const auto freedScaler=[](OSObject *o) {return !o || (!Display13FBMemory::field<uintptr_t>(o,0x10) && !Display13FBMemory::field<uint8_t>(o,0x20));};
        removed=!Display13FBMemory::field<uint32_t>(fb,0x49E8) && !Display13FBMemory::field<uintptr_t>(fb,0x49F0) &&
            !Display13FBMemory::field<uint32_t>(fb,0x4A00) && !Display13FBMemory::field<uintptr_t>(fb,0x4A08) && !pipeMap[0] &&
            !Display13FBMemory::field<uint32_t>(path,0x3644) && !Display13FBMemory::field<uintptr_t>(path,0x32B0) &&
            !Display13FBMemory::field<uintptr_t>(path,0x3648) && !Display13FBMemory::field<uintptr_t>(plane,0x68) &&
            freedScaler(scaler) && freedScaler(planeScaler);
    }
    record[8]=removed;record[9]=Display13FBMemory::field<uint32_t>(fb,0x49E8);
    record[10]=Display13FBMemory::field<uint32_t>(fb,0x4A00);record[11]=Display13FBMemory::field<uint32_t>(path,0x3644);
    IOLockUnlock(c.lock);
    if(removed) {
        removed=releaseDSIFixedMode(fb);
        if(removed) {
            IOLockLock(c.lock);
            removed=c.dsiPort==port;
            if(removed)c.dsiPort=nullptr;
            IOLockUnlock(c.lock);
            if(removed)port->release();
        }
    }
    record[8]=removed;
    if(acquired)reinterpret_cast<void (*)(IOWorkLoop *)>(adlnWorkLoopOpen)(loop);
    loop->release();adlnPublishMemory("N97FBDSIPathDispose",0,record,sizeof(record));return removed;
}

// Host/IRQ/PLL retirement; the native DDI reference follows the stopped clock.
// Keep the real stopped source separate from Session cleanup: it is not a full
// Session StopProof. The one-shot journal retains a partial stop for diagnosis.

bool XE::quiesceDSIPath(IOService *controller,IOService *fb,OSObject *path,bool retain) {
    auto &c=display13FBPower;auto &clock=comboClockTransaction;auto &irq=display13FBIRQ;
    if(!c.lock || !clock.lock || !controller || controller->getMetaClass()->getClassSize()<0x1C20 ||
       !fb || fb->getMetaClass()->getClassSize()<0x4B90 || !path || path->getMetaClass()->getClassSize()<0x3730 ||
       !adlnWorkLoopInGate || !adlnWorkLoopTryClose || !adlnWorkLoopOpen)return false;
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);if(!mutex)return false;
    IORecursiveLockLock(mutex);
    IOLockLock(c.lock);
    auto loop=controller==c.controller ? c.workLoop : nullptr;
    if(loop)loop->retain();
    IOLockUnlock(c.lock);
    const bool boundLoop=loop && Display13FBMemory::field<IOWorkLoop *>(controller,0xE00)==loop;
    const bool inGate=boundLoop && reinterpret_cast<bool (*)(const IOWorkLoop *)>(adlnWorkLoopInGate)(loop);
    const bool acquired=boundLoop && !inGate && reinterpret_cast<bool (*)(IOWorkLoop *)>(adlnWorkLoopTryClose)(loop);
    if(!inGate && !acquired) {if(loop)loop->release();IORecursiveLockUnlock(mutex);return false;}
    IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
    uint64_t record[51] {6};record[38]=c.dsiNativeWriters;bool masked=false,maskOK=false,parked=false,restored=false,enabled=false,modeWithdrawn=false;uint32_t master=0;
    const auto qualified=[&]() {
        if(adlnOutputWiring.dsi!=1 || !dsiResourcesReady || !dsiNativeWriterHooksReady || c.dsiNativeWriters || (dsiPendingTarget(fb) && !dsiArmedBackingOwned(fb,path)) || !dsiProfile.valid() ||
           controller!=c.controller || controller!=adlnTopologyController || c.workLoop!=loop ||
           Display13FBMemory::field<IOWorkLoop *>(controller,0xE00)!=loop ||
           c.pipe[0].memoryFramebuffer!=fb || Display13FBMemory::singlePath<OSObject *>(fb)!=path ||
           c.transcoders.dsi0Pipe!=0 || c.bridge.state.faulted || c.bridge.state.suspended || c.clockFaulted ||
           c.pipe[0].destroyingPath || c.dbuf.updating || c.pipe[0].wmProgramming || c.pipe[0].wmCommitting ||
           Display13FBMemory::field<uint32_t>(path,0x35F0) || !adlnWriterMappingBound() ||
           !c.dsiPort || Display13FBMemory::field<OSObject *>(path,0x3648)!=c.dsiPort ||
           Display13FBMemory::field<uint32_t>(c.dsiPort,0x550)!=1 ||
           Display13FBMemory::field<uint32_t>(path,0x3644)!=2 ||
           clock.thread || clock.allocation.external[0]!=reinterpret_cast<uintptr_t>(controller) ||
           clock.allocation.binding[0]!=dsiBoot.source.identity.pll+1 ||
           !c.bootDSI.sameSource(dsiBoot.source))return false;
        const auto binding=adlnInspectPathBinding(fb,path,adlnPlatform,adlnOutputWiring);
        Display13FBBootIO io{c.map};
        return binding.status==TGLFBBinding::Status::Complete && binding.pipe==0 && binding.ddi==0 &&
            c.bridge.outputHeld(io,0,0);
    };
    struct IO : Display13FBBootIO {
        decltype(qualified) &owns;IOSimpleLock *irqLock;bool panel,retain;
        IO(IOMemoryMap *m,decltype(qualified) &q,IOSimpleLock *l,bool p,bool r):Display13FBBootIO{m},owns(q),irqLock(l),panel(p),retain(r) {}
        bool ready(){return owns();}
        void write(uint32_t reg,uint32_t value) {
            if(readable(reg) && (reg==0x70080 || reg==0x70084 || reg==0x70088 || reg==0x70180 || reg==0x7019C ||
               reg==0x7B008 || reg==0x6B0D8 || reg==0x6B400 || reg==0x164280 || reg==0x64000 ||
               reg==0x46010+4*display13FBPower.bootDSI.identity.pll ||
               (retain && XELP::DSI::Restart::writable(reg,display13FBPower.bootDSI.identity.pll)) ||
               (panel && (reg==0x6B100 || reg==0x6B104 || reg==0xC4030 || reg==0xC7204 || reg==0xC7304))))
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+reg)=value;
        }
        bool gpio(unsigned role,unsigned value) {
            if(!panel || !irqLock)return false;
            const auto saved=IOSimpleLockLockDisableInterrupt(irqLock);
            const auto r=XELP::DSI::Panel::gpio(*this,role,value);
            IOSimpleLockUnlockEnableInterrupt(irqLock,saved);return r.complete;
        }
        void delayUs(unsigned us){if(us>=1000)IOSleep((us+999)/1000);else IODelay(us);}
    } io{c.map,qualified,irq.lock,dsiStopTest || dsiPowerTest || retain,retain};
    auto &power=dsiRuntimePower;
    record[1]=qualified();
    bool snapshot=!retain;
    if(retain && record[1] && !dsiStopAttempted && !power.sleeping && !c.memoryFaulted && !c.dbuf.faulted && !c.watermarkFaulted &&
       dsiPublishedTarget(fb) && dsiPendingBacking.modeReady && dsiArmedBackingOwned(fb,path)) {
        auto &p=power.plane;
        p.control=io.read(0x70180);p.surface=io.read(0x7019C);p.stride=io.read(0x70188);p.size=io.read(0x70190);
        p.position=io.read(0x7018C);p.offset=io.read(0x701A4);p.color=io.read(0x701CC);
        power.cursorControl=io.read(0x70080);power.cursorPosition=io.read(0x70088);power.cursorBase=io.read(0x70084);
        // The published aperture is not the current native flip surface.
        // As in NativeCache::readActive, retain the native mode/display pipe
        // and its transaction ownership; do not free/rebind it or substitute
        // the initial backing. Writers are excluded through wake. Restore only
        // the latched native plane image, with the supported fixed geometry.
        snapshot=XELP::DSI::Surface::shape(p,dsiProfile) && XELP::DSI::Surface::matches(io,p,true) &&
            power.cursorControl!=UINT32_MAX && power.cursorBase!=UINT32_MAX && power.cursorPosition!=UINT32_MAX &&
            Display13Cursor::controlWrite(0x70080,power.cursorControl)==power.cursorControl;
        if(snapshot){power.host=XELP::DSI::Restart::State{};power.panel=XELP::DSI::Panel::Result{};dsiPanelStop={};dsiStop={};}
    }
    record[1]=record[1] && snapshot;
    if(record[1] && !dsiStopAttempted && adlnIRQOwner(controller) && irq.lock &&
       irq.lock==Display13FBMemory::field<IOSimpleLock *>(controller,0x90) && irq.base==c.map->getVirtualAddress()) {
        Display13FBIRQIO irqIO{irq.base};
        auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        const auto queued=[&](unsigned offset) {
            return __atomic_load_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+offset),__ATOMIC_ACQUIRE);
        };
        master=irqIO.read(Display13FBIRQ::Master);enabled=irq.state.enabled;
        record[2]=irq.handlers;record[3]=irq.scopes.display;record[4]=irq.softwareHandlers;
        record[5]=queued(0xE08);record[6]=queued(0xE0C);record[7]=queued(0xE10);
        const bool quiet=irq.scopes.total==irq.handlers && !irq.scopes.display && !irq.softwareHandlers &&
            !(record[5]&Display13FBIRQ::pipeEvents(0)) && !record[6] && !(record[7]&3);
        const bool ready=quiet && !irq.quiescing && !irq.blockedPipes && !irq.state.faulted &&
            irq.state.begun && (irq.state.configured&1) && (irq.admittedPipes&1) && irq.state.transcoders.dsi0Pipe==0 &&
            master!=UINT32_MAX && bool(master&Display13FBIRQ::Enable)==enabled;
        if(ready) {
            // DE permission is assigned on actual HW-handler entry. New shared
            // GT-only handlers can still run but cannot consume display banks.
            irq.quiescing=true;irq.blockedPipes=1;irq.state.enabled=false;masked=true;
            irqIO.write(Display13FBIRQ::Master,0);
            const auto after=irqIO.read(Display13FBIRQ::Master);
            maskOK=after!=UINT32_MAX && !(after&Display13FBIRQ::Enable);
            if(!maskOK)irq.state.faulted=true;
        }
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        if(maskOK) {
            dsiStopAttempted=true;
            if(!retain)dsiPanelStop={};
            if(dsiStopTest || dsiPowerTest || retain)dsiStop=XELP::DSI::Quiesce::run(io,c.bootDSI,dsiProfile,dsiPanelStop);
            else dsiStop=XELP::DSI::Quiesce::run(io,c.bootDSI,dsiProfile);
        }
        if(masked) {
            saved=IOSimpleLockLockDisableInterrupt(irq.lock);
            record[8]=irq.handlers;record[9]=irq.scopes.display;record[10]=irq.softwareHandlers;
            record[11]=queued(0xE08);record[12]=queued(0xE0C);record[13]=queued(0xE10);
            if(dsiStop.complete() && irq.scopes.total==irq.handlers && !irq.scopes.display &&
               !irq.softwareHandlers && !record[12] && !(record[13]&3)) {
                // Pass the real DE-permitted scope count. A GT-only stack does
                // not own a display consumer, even when it spans this stop.
                const auto status=Display13FBIRQ::parkStoppedPipe(irqIO,irq.state,0,irq.scopes.display,
                    irq.softwareHandlers,static_cast<uint32_t>(record[11]));
                record[14]=static_cast<uint32_t>(status);parked=status==Display13FBIRQ::Status::Complete;
            }
            IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
            if(parked) {
                if(retain)XELP::DSI::Restart::stopQuiesced(io,c.bootDSI,dsiProfile,dsiStop,clock.allocation,
                    reinterpret_cast<uintptr_t>(controller),power.host);
                else dsiClockStop=XELP::DSI::Clock::retire(io,c.bootDSI,dsiStop,true,clock.allocation,
                    reinterpret_cast<uintptr_t>(controller));
            }
            saved=IOSimpleLockLockDisableInterrupt(irq.lock);
            if(!retain && dsiClockStop.complete()) {
                // The host and its PLL are now stopped. Withdraw both maps at
                // the same masked IRQ boundary, so an external clock client
                // no longer tries to re-adopt the obsolete running DSI source.
                c.transcoders.dsi0Pipe=UINT32_MAX;irq.state.transcoders=c.transcoders;c.dbuf.transcoders=c.transcoders;
                __atomic_fetch_and(&irq.admittedPipes,~1U,__ATOMIC_RELEASE);
                __atomic_store_n(&dsiResourcesReady,false,__ATOMIC_RELEASE);
            }
            irq.quiescing=false;irq.blockedPipes=0;
            const auto wells=irqIO.read(Display13FBIRQ::Driver);
            if(wells==UINT32_MAX || (wells&3)!=3)irq.state.faulted=true;
            if(!irq.state.faulted) {
                irqIO.write(Display13FBIRQ::Master,master&Display13FBIRQ::Enable);
                const auto after=irqIO.read(Display13FBIRQ::Master);
                restored=after!=UINT32_MAX && bool(after&Display13FBIRQ::Enable)==enabled;
                irq.state.enabled=restored && enabled;
                if(!restored) {irq.state.faulted=true;irqIO.write(Display13FBIRQ::Master,0);}
            }
            adlnIRQCache(controller,irqIO);IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        }
    }
    if(masked)dsiIRQParked=parked && restored;
    record[15]=masked;record[16]=parked;record[17]=restored;record[18]=dsiStopAttempted;
    record[19]=static_cast<uint32_t>(dsiStop.stage);record[20]=static_cast<uint32_t>(dsiStop.error);
    record[21]=dsiStop.writes;record[22]=dsiStop.waitUs;record[23]=dsiIRQParked;
    record[24]=static_cast<uint32_t>(dsiClockStop.status);record[25]=dsiClockStop.reg;record[26]=dsiClockStop.after;
    record[27]=dsiClockStop.writes;record[28]=dsiClockStop.waitUs;record[29]=dsiClockStop.complete();
    // The donor's disableClocks(port,peer) puts this DDI reference at 6db04;
    // PG1 belongs to freeDisplayPathResources and must remain until memory /
    // DDB / path destruction. Match that ownership without running DDI/DP code.
    const bool stopped=!retain && parked && restored && dsiClockStop.complete();
    record[30]=c.bridge.ddiRefs[0];
    if(stopped && c.bridge.bootAdopted && c.bridge.bootPath==reinterpret_cast<uintptr_t>(path) &&
       c.bridge.bootPort==0 && !c.bridge.bootDDIProtected && c.bridge.ddiRefs[0]==1 && c.power) {
        auto power=c.power;
        IOLockUnlock(c.lock);const bool put=adlnPowerReference(power,4,0);IOLockLock(c.lock);
        dsiDDIReleased=put && c.power==power && !c.bridge.ddiRefs[0] && !c.bridge.ddiLease[0].owner;
    }
    record[31]=c.bridge.ddiRefs[0];record[32]=dsiDDIReleased;
    const bool stoppedPath=stopped && dsiDDIReleased;
    if(stoppedPath && !c.memoryFaulted && !c.dbuf.faulted) {
        // Keep the real FB mutex and workloop gate while the shared native
        // retirement path acquires its own allocator serializer. Neither the
        // Combo mutex nor the owner lock may span native allocator callbacks.
        // PG1 remains held for PTE/DDB validation; the stopped DSI PLL is free.
        IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
        const bool released=retireDSINativeBacking(fb,path) && adlnFreeStoppedPipe(fb);
        IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
        Display13FBDBUFIO dbufIO{c.map};
        // A native no-resource return can precede path destruction. Retire
        // that path's DDB consumers too, even if no allocator call was needed.
        const auto dbufStatus=released && !c.memoryFaulted ? Display13DBUF::stopPipe(dbufIO,c.dbuf,0) : Display13DBUF::Status::Unavailable;
        record[35]=released;record[36]=static_cast<uint32_t>(dbufStatus);
        const bool dbufStopped=dbufStatus==Display13DBUF::Status::Complete;
        bool irqRestored=false;
        if(released && irq.controller==controller && irq.lock && irq.base) {
            Display13FBIRQIO irqIO{irq.base};const auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
            const auto wells=irqIO.read(Display13FBIRQ::Driver);
            const bool powered=wells!=UINT32_MAX && (wells&3)==3;
            const auto after=powered ? irqIO.read(Display13FBIRQ::Master) : UINT32_MAX;
            irqRestored=!irq.state.faulted && !irq.quiescing && !irq.blockedPipes && !(irq.state.active&1) &&
                after!=UINT32_MAX && bool(after&Display13FBIRQ::Enable)==irq.state.enabled;
            if(!irqRestored){irq.state.faulted=true;irq.state.enabled=false;if(powered)irqIO.write(Display13FBIRQ::Master,0);}
            adlnIRQCache(controller,irqIO);IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        }
        record[37]=irqRestored;
        dsiMemoryReleased=dbufStopped && irqRestored && c.controller==controller && c.pipe[0].memoryFramebuffer==fb &&
            Display13FBMemory::singlePath<OSObject *>(fb)==path && !c.memoryFaulted &&
            Display13FBMemory::field<uint8_t>(fb,0x4288)==0xFF && !Display13FBMemory::field<uintptr_t>(fb,0x4348) &&
            !c.pipe[0].scanout.record && !__atomic_load_n(&c.pipe[0].publishedScanout,__ATOMIC_ACQUIRE) &&
            !c.dbuf.pipe[0].consumers && !c.dbuf.pipe[0].unretired;
    }
    record[39]=dsiStop.reg;record[40]=dsiStop.value;
    record[41]=dsiPanelStop.stage;record[42]=dsiPanelStop.complete;
    record[43]=static_cast<uint32_t>(dsiPanelStop.host.error);record[44]=dsiPanelStop.host.sequenceId;
    record[45]=dsiPanelStop.host.operationOffset;record[46]=dsiPanelStop.host.headers;
    record[47]=dsiPanelStop.host.payloadWords;record[48]=dsiPanelStop.host.completedOperations;
    record[49]=dsiPanelStop.host.waitedUs;record[50]=dsiPanelStop.host.pending;
    record[33]=dsiMemoryReleased;record[34]=c.memoryFaulted;
    const bool complete=retain ? (parked && restored && power.host.stopped && !power.host.started &&
        power.host.error==XELP::DSI::Restart::Error::None && dsiPanelStop.complete && qualified() &&
        dsiArmedBackingOwned(fb,path) && !c.memoryFaulted && !c.dbuf.faulted) : (stoppedPath && dsiMemoryReleased);
    if(retain && complete) {
        power.sleeping=true;
        // These are pipe A / DSI-owned registers. A peer may still be on at
        // this point: its later power callback must not veto our snapshot.
        dsiSleepImage.captured=(c.dbuf.selected&1) && !(irq.state.active&1);
        if(dsiSleepImage.captured) {
            Display13FBDBUFIO dbuf{c.map};
            dsiSleepImage.captured=Display13DBUF::captureCredits(dbuf,c.dbuf)==Display13DBUF::Status::Complete;
            for(unsigned i=0;i<XELP::DSI::SystemSleepImage::count;++i)
                dsiSleepImage.regs[i]=io.read(XELP::DSI::SystemSleepImage::config[i]);
            for(unsigned i=0;i<XELP::DSI::SystemSleepImage::fieldCount;++i) {
                const auto &field=XELP::DSI::SystemSleepImage::fields[i];
                dsiSleepImage.savedFields[i]=io.read(field.reg)&field.mask;
            }
        }
    }
    if(complete && !retain) {
        // Exact donor disableDisplay publishes path state 1 only after its
        // clock-disable call (4dbba -> 4dbc6). Mirror that CPU completion now,
        // never on a partial host/IRQ/PLL stop or by replaying the donor body.
        *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(path)+0x3644)=1;
        *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(path)+0x170)=0;
        *reinterpret_cast<uint8_t *>(reinterpret_cast<uint8_t *>(fb)+0x4270)=0;
        if(dsiModeTarget(fb)){dsiFixedMode.ready=false;modeWithdrawn=true;}
    }
    // Native backing and the GOP pool have been retired before a full stop
    // leaves PG/path disposal to releaseDisplay13Path; only partial stops
    // need the global retention guard. Never clear a pre-existing real fault.
    if(masked && !complete){if(retain)power.failed=true;adlnFault(c.memoryFaulted,__LINE__);}
    IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
    if(modeWithdrawn)fb->setProperty("WEXDSIFixedModeReady",false);
    if(acquired)reinterpret_cast<void (*)(IOWorkLoop *)>(adlnWorkLoopOpen)(loop);
    loop->release();IORecursiveLockUnlock(mutex);
    adlnPublishMemory("N97FBDSIHostStop",0,record,sizeof(record));
    if(retain) {
        const auto &h=power.host;
        uint64_t receipt[] {1,0,complete,power.cycles,power.sleeping,snapshot,
            power.plane.control,power.plane.surface,power.cursorControl,power.cursorBase,
            static_cast<uint32_t>(h.stage),static_cast<uint32_t>(h.error),h.reg,h.value,h.writes,h.waitUs,
            parked,restored,dsiPanelStop.complete,dsiMemoryReleased,dsiDDIReleased};
        IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIRuntimePower",receipt,sizeof(receipt));
    }
    return complete;
}

// Runtime display wake keeps the native scanout allocation and every display
// lease from the matching off transaction. A captured system-sleep image also
// restores collapsed shared power before native peer mode-setting resumes.
bool XE::resumeDSIPath(IOService *controller,IOService *fb,OSObject *path) {
    auto &c=display13FBPower;auto &clock=comboClockTransaction;auto &irq=display13FBIRQ;auto &power=dsiRuntimePower;
    if(!c.lock || !clock.lock || !controller || controller->getMetaClass()->getClassSize()<0x1C20 ||
       !fb || fb->getMetaClass()->getClassSize()<0x4B90 || !path || path->getMetaClass()->getClassSize()<0x3730 ||
       !adlnWorkLoopInGate || !adlnWorkLoopTryClose || !adlnWorkLoopOpen)return false;
    auto mutex=Display13FBMemory::field<IORecursiveLock *>(fb,0x4220);if(!mutex)return false;
    IORecursiveLockLock(mutex);IOLockLock(c.lock);
    auto loop=controller==c.controller ? c.workLoop : nullptr;if(loop)loop->retain();IOLockUnlock(c.lock);
    const bool boundLoop=loop && Display13FBMemory::field<IOWorkLoop *>(controller,0xE00)==loop;
    const bool inGate=boundLoop && reinterpret_cast<bool (*)(const IOWorkLoop *)>(adlnWorkLoopInGate)(loop);
    const bool acquired=boundLoop && !inGate && reinterpret_cast<bool (*)(IOWorkLoop *)>(adlnWorkLoopTryClose)(loop);
    if(!inGate && !acquired){if(loop)loop->release();IORecursiveLockUnlock(mutex);return false;}
    IORecursiveLockLock(clock.lock);IOLockLock(c.lock);
    const auto bindingOwned=[&]() {
        if(!power.sleeping || power.failed || !dsiStopAttempted || !dsiIRQParked || !dsiResourcesReady ||
           !dsiStop.complete() || !dsiPanelStop.complete || !dsiNativeWriterHooksReady || !dsiProfile.valid() ||
           controller!=c.controller || controller!=adlnTopologyController || c.workLoop!=loop ||
           Display13FBMemory::field<IOWorkLoop *>(controller,0xE00)!=loop || adlnOutputWiring.dsi!=1 ||
           c.pipe[0].memoryFramebuffer!=fb || Display13FBMemory::singlePath<OSObject *>(fb)!=path ||
           c.transcoders.dsi0Pipe!=0 || c.dsiNativeWriters || c.memoryFaulted || c.clockFaulted || c.watermarkFaulted ||
           c.bridge.state.faulted || c.dbuf.faulted || c.dbuf.updating ||
           c.pipe[0].destroyingPath || c.pipe[0].wmProgramming || c.pipe[0].wmCommitting ||
           !c.dsiPort || Display13FBMemory::field<OSObject *>(path,0x3648)!=c.dsiPort ||
           Display13FBMemory::field<uint32_t>(c.dsiPort,0x550)!=1 || Display13FBMemory::field<uint32_t>(path,0x3644)!=2 ||
           Display13FBMemory::field<uint32_t>(path,0x35F0) || !adlnWriterMappingBound() ||
           clock.thread || clock.allocation.external[0]!=reinterpret_cast<uintptr_t>(controller) ||
           clock.allocation.binding[0]!=dsiBoot.source.identity.pll+1 || !c.bootDSI.sameSource(dsiBoot.source) ||
           !dsiPublishedTarget(fb) || !dsiPendingBacking.modeReady || !dsiArmedBackingOwned(fb,path))return false;
        return true;
    };
    const auto owned=[&]() {
        Display13FBBootIO io{c.map};return bindingOwned() && c.bridge.outputHeld(io,0,0);
    };
    struct IO : Display13FBBootIO {
        decltype(owned) &owns;IOSimpleLock *lock;unsigned pll;
        IO(IOMemoryMap *m,decltype(owned) &o,IOSimpleLock *l,unsigned p):Display13FBBootIO{m},owns(o),lock(l),pll(p) {}
        bool ready(){return owns();}
        void write(uint32_t r,uint32_t v) {
            if(readable(r) && (XELP::DSI::Restart::writable(r,pll) || r==0x6B100 || r==0x6B104 ||
               r==0xC4030 || r==0xC7204 || r==0xC7304 || r==0x70180 || r==0x7019C || r==0x7B008 ||
               r==0x70080 || r==0x70088 || r==0x70084 || r==XELP::DSI::Backlight::Duty))
                *reinterpret_cast<volatile uint32_t *>(map->getVirtualAddress()+r)=v;
        }
        bool gpio(unsigned role,unsigned value) {
            const auto saved=IOSimpleLockLockDisableInterrupt(lock);const auto r=XELP::DSI::Panel::gpio(*this,role,value);
            IOSimpleLockUnlockEnableInterrupt(lock,saved);return r.complete;
        }
        void delayUs(unsigned us){if(us>=1000)IOSleep((us+999)/1000);else IODelay(us);}
    } io{c.map,owned,irq.lock,dsiBoot.source.identity.pll};
    uint64_t receipt[24] {1,1,0,power.cycles,power.sleeping},irqReceipt[24] {1};
    bool masked=false,restored=false,rearmed=false,cursor=false,complete=false;uint32_t master=0;
    auto stoppedPlane=power.plane;stoppedPlane.control&=~(1U<<31);
    // A system sleep may clear even PW1. Restore held references before
    // reading powered pipe banks. Display-only wake follows the retained path.
    uint32_t coldStage=0,coldReg=0,coldValue=0;
    uint32_t dbox[3]={},phyPower[4]={};
    const auto restoreLostDisplay=[&]() {
        if(!bindingOwned())return false;
        if(!restoreDisplay13ResourcesLocked(c.power,true))return false;
        if(c.restoreEpoch==dsiRestoredEpoch)return true;
        if(!dsiSleepImage.captured)return false;
        auto store=[&](uint32_t reg,uint32_t v) {
            coldReg=reg;
            *reinterpret_cast<volatile uint32_t *>(c.map->getVirtualAddress()+reg)=v;
            coldValue=io.read(reg);return coldValue==v;
        };
        if(!owned() || !c.engineEnabled || c.clockStopped)return false;
        phyPower[0]=1;phyPower[3]=io.read(0x6B094);
        if(phyPower[3]==UINT32_MAX || !(phyPower[3]&1))return false;
        coldStage=4;dbox[0]=c.dbuf.credit[0];dbox[1]=io.read(0x7003C);
        for(unsigned i=0;i<XELP::DSI::SystemSleepImage::fieldCount;++i) {
            const auto &field=XELP::DSI::SystemSleepImage::fields[i];
            const auto before=io.read(field.reg),value=dsiSleepImage.savedFields[i];
            if((before&field.mask)!=value) {
                coldReg=field.reg;
                *reinterpret_cast<volatile uint32_t *>(c.map->getVirtualAddress()+field.reg)=(before&~field.mask)|value;
                coldValue=io.read(field.reg);if((coldValue&field.mask)!=value)return false;
            }
        }
        for(unsigned i=0;i<XELP::DSI::SystemSleepImage::count;++i) {
            const auto reg=XELP::DSI::SystemSleepImage::config[i],value=dsiSleepImage.regs[i];
            if(io.read(reg)!=value && !store(reg,value))return false;
        }
        dbox[2]=io.read(0x7003C);
        // Only the internal clock select/gate belongs to this path.
        auto mux=io.read(0x164280);
        if(mux==UINT32_MAX || !store(0x164280,(mux&~0x403U)|0x400U|power.host.pll))return false;
        coldStage=5;
        return true;
    };
    const bool domainReady=restoreLostDisplay();
    if(coldStage)IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIWakePHYPower",phyPower,sizeof(phyPower));
    receipt[5]=domainReady && owned() && power.host.stopped && !power.host.started && !power.panel.attempted &&
        power.host.error==XELP::DSI::Restart::Error::None && XELP::DSI::Surface::matches(io,stoppedPlane,false);
    if(receipt[5] && adlnIRQOwner(controller) && irq.lock && irq.lock==Display13FBMemory::field<IOSimpleLock *>(controller,0x90) &&
       irq.base==c.map->getVirtualAddress()) {
        Display13FBIRQIO irqIO{irq.base};auto saved=IOSimpleLockLockDisableInterrupt(irq.lock);
        const auto queued=[&](unsigned offset) {
            return __atomic_load_n(reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(controller)+offset),__ATOMIC_ACQUIRE);
        };
        master=irqIO.read(Display13FBIRQ::Master);
        const bool quiet=irq.scopes.total==irq.handlers && !irq.scopes.display && !irq.softwareHandlers &&
            !(queued(0xE08)&Display13FBIRQ::pipeEvents(0)) && !queued(0xE0C) && !(queued(0xE10)&3);
        if(quiet && !irq.quiescing && !irq.blockedPipes && !irq.state.faulted && irq.state.begun && (irq.state.enabled || coldStage==5) &&
           !(irq.state.active&1) && (irq.state.configured&1) && (irq.admittedPipes&1) && irq.state.transcoders.dsi0Pipe==0 &&
           master!=UINT32_MAX && ((master&Display13FBIRQ::Enable) || coldStage==5)) {
            if(coldStage==5)master|=Display13FBIRQ::Enable;
            irq.quiescing=true;irq.blockedPipes=1;irq.state.enabled=false;masked=true;
            irqIO.write(Display13FBIRQ::Master,0);
            const auto after=irqIO.read(Display13FBIRQ::Master);
            if(after==UINT32_MAX || (after&Display13FBIRQ::Enable))irq.state.faulted=true;
        }
        const bool canStart=masked && !irq.state.faulted;
        IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
        if(canStart) {
            struct Lifecycle {
                XELPComboClock::ClockAllocation &allocation;uintptr_t owner;XELP::DSI::Restart::State &state;bool modeSelected;
                bool stop(IO &,const XELP::DSI::Readout &,const XELP::DSI::Profile &){return false;}
                bool start(IO &io,XELP::DSI::Readout &source) {
                    if(!XELP::DSI::Restart::start(io,allocation,owner,state,modeSelected))return false;
                    source=XELP::DSI::Restart::expected(source,state);return source.complete();
                }
            } lifecycle{clock.allocation,reinterpret_cast<uintptr_t>(controller),power.host,phyPower[0]!=0};
            XELP::DSI::Panel::cycle(io,c.bootDSI,dsiProfile,power.plane.control,power.plane.surface,power.panel,lifecycle,&dsiPanelStop,
                dsiBacklight.initialized?&dsiBacklight:nullptr,coldStage==5);
            if(power.panel.complete() && owned() && XELP::DSI::Surface::matches(io,power.plane,true)) {
                io.write(0x70080,power.cursorControl);io.write(0x70088,power.cursorPosition);io.write(0x70084,power.cursorBase);
                const auto before=io.read(0x70040);
                for(unsigned us=0;us<=50000;us+=1000) {
                    const auto after=io.read(0x70040);
                    if(before!=UINT32_MAX && after!=UINT32_MAX && after!=before) {
                        cursor=XELP::DSI::Surface::word(io,0x70080,UINT32_MAX,power.cursorControl) &&
                            XELP::DSI::Surface::word(io,0x70088,UINT32_MAX,power.cursorPosition) &&
                            XELP::DSI::Surface::word(io,0x70084,UINT32_MAX,power.cursorBase);break;
                    }
                    if(us<50000)io.delayUs(1000);
                }
                if(cursor){dsiBoot.source=power.panel.source;c.bootDSI=power.panel.source;}
            }
        }
        if(masked) {
            saved=IOSimpleLockLockDisableInterrupt(irq.lock);
            const auto wells=irqIO.read(Display13FBIRQ::Driver);
            if(wells==UINT32_MAX || (wells&3)!=3)irq.state.faulted=true;
            if(!irq.state.faulted) {
                if(coldStage==5 && !(irqIO.read(Display13FBIRQ::GfxMaster)&Display13FBIRQ::Enable))
                    irqIO.write(Display13FBIRQ::GfxMaster,Display13FBIRQ::Enable);
                irqIO.write(Display13FBIRQ::Master,master&Display13FBIRQ::Enable);
                const auto after=irqIO.read(Display13FBIRQ::Master);
                restored=after!=UINT32_MAX && (after&Display13FBIRQ::Enable);irq.state.enabled=restored;
                if(!restored)irq.state.faulted=true;
                if(restored && cursor && owned()) {
                    const auto actual=Display13FBIRQ::readActivePipes(irqIO,irq.admittedPipes,irq.state.transcoders);
                    irqReceipt[1]=irq.admittedPipes;irqReceipt[2]=irq.state.active;irqReceipt[3]=actual.active;
                    irqReceipt[4]=static_cast<uint32_t>(actual.status);irqReceipt[5]=wells;
                    for(unsigned p=0;p<3;++p)if(Display13FBIRQ::powered(wells,p)) {
                        irqReceipt[6+3*p]=Display13Transcoder::control(irqIO,p,irq.state.transcoders);
                        irqReceipt[7+3*p]=irqIO.read(Display13FBIRQ::PipeIIR(p)+4);
                        irqReceipt[8+3*p]=irqIO.read(Display13FBIRQ::PipeIIR(p)-4);
                    }
                    const auto status=irq.powerLost ?
                        Display13FBIRQ::restoreAfterPowerLoss(irqIO,irq.state,irq.admittedPipes) :
                        Display13FBIRQ::extendActivePipes(irqIO,irq.state,irq.admittedPipes);
                    if(status==Display13FBIRQ::Status::Complete)irq.powerLost=false;
                    irqReceipt[15]=static_cast<uint32_t>(status);irqReceipt[16]=irq.state.active;
                    irqReceipt[17]=static_cast<uint32_t>(irq.state.firstFailure);
                    irqReceipt[18]=irq.state.failureRegister;irqReceipt[19]=irq.state.failureBits;
                    irqReceipt[20]=irq.state.enabled;irqReceipt[21]=irq.state.faulted;
                    rearmed=status==Display13FBIRQ::Status::Complete && (irq.state.active&1);
                }
            }
            irq.quiescing=false;irq.blockedPipes=0;
            adlnIRQCache(controller,irqIO);IOSimpleLockUnlockEnableInterrupt(irq.lock,saved);
            complete=restored && rearmed && cursor && power.panel.complete() && owned();
            if(complete){power.sleeping=false;++power.cycles;dsiStopAttempted=false;dsiIRQParked=false;dsiFirstWakeLatch=coldStage==5;dsiRestoredEpoch=c.restoreEpoch;}
            else{power.failed=true;adlnFault(c.memoryFaulted,__LINE__);}
        }
    }
    uint64_t cadence[6]={};
    if(complete && coldStage==5) {
        // Sample while this FB still owns the restored modeset. Distinguish
        // an actual slow port from a sticky PIPESTATUS bit or sample jitter.
        const auto &mode=dsiProfile.mode;
        const uint64_t period=(uint64_t(mode.htotal())*mode.vtotal()*1000+mode.clockKHz-1)/mode.clockKHz;
        if(period>=1000 && period<=100000) {
            const auto first=io.read(0x70040);
            const auto t=mach_absolute_time();
            IOSleep(static_cast<unsigned>((period*8+999)/1000));
            const auto last=io.read(0x70040),port=io.read(0x70058);
            uint64_t ns=0;absolutetime_to_nanoseconds(mach_absolute_time()-t,&ns);
            cadence[0]=period;cadence[1]=ns/1000;cadence[2]=first;cadence[3]=last;cadence[4]=port;
            const bool bad=first!=UINT32_MAX && last!=UINT32_MAX && port!=UINT32_MAX &&
                (port&(1U<<26)) && cadence[1]>=period*6 &&
                uint64_t(uint32_t(last-first)+1)*period*2<cadence[1];
            cadence[5]=bad;
            __atomic_store_n(&dsiWakeDegraded,bad?1U:0U,__ATOMIC_RELEASE);
        }
    }
    const auto &h=power.host;const auto &p=power.panel;
    receipt[2]=complete;receipt[3]=power.cycles;receipt[4]=power.sleeping;
    receipt[6]=power.plane.control;receipt[7]=power.plane.surface;receipt[8]=power.cursorControl;receipt[9]=power.cursorBase;
    receipt[10]=static_cast<uint32_t>(h.stage);receipt[11]=static_cast<uint32_t>(h.error);
    receipt[12]=h.reg;receipt[13]=h.value;receipt[14]=h.writes;receipt[15]=h.waitUs;
    receipt[16]=masked;receipt[17]=restored;receipt[18]=rearmed;receipt[19]=cursor;
    receipt[20]=static_cast<uint32_t>(p.stage);receipt[21]=static_cast<uint32_t>(p.error);receipt[22]=p.reg;receipt[23]=p.value;
    const auto &commands=p.host;
    uint64_t commandReceipt[] {1,static_cast<uint32_t>(commands.error),commands.pending,commands.faulted,
        commands.sequenceId,commands.operationOffset,commands.headers,commands.payloadWords,
        commands.completedOperations,commands.waitedUs};
    IOLockUnlock(c.lock);IORecursiveLockUnlock(clock.lock);
    if(acquired)reinterpret_cast<void (*)(IOWorkLoop *)>(adlnWorkLoopOpen)(loop);
    loop->release();IORecursiveLockUnlock(mutex);
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIRuntimePower",receipt,sizeof(receipt));
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIResumeIRQ",irqReceipt,sizeof(irqReceipt));
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIResumeCommands",commandReceipt,sizeof(commandReceipt));
    if(complete && coldStage==5){dsiSystemWakeNotify=true;IORegistryEntry::getRegistryRoot()->setProperty("WEXDSIWakeCadence",cadence,sizeof(cadence));}
    uint32_t systemWake[]={coldStage,coldReg,coldValue,dsiSleepImage.captured,domainReady,p.frameBefore,p.frameAfter,p.waitUs,display13FramebufferEvent!=0,dbox[0],dbox[1],dbox[2]};
    IORegistryEntry::getRegistryRoot()->setProperty("WEXDSISystemWake",systemWake,sizeof(systemWake));
    publishDSIBacklight();
    return complete;
}
