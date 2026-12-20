// DSI attachment owners and identity predicates. Included inside the
// existing anonymous namespace; no new owner, lock or initialization phase.

static void dsiPublishIRQLive();

// The FB mutex serializes prepare/discard/publication. Native allocation also
// publishes GPU-pipe references before this record becomes the FB scanout.
// Keep both owners retained, including on partial failure, until proven free.
struct DSIPendingBackingOwner {
    IOService *framebuffer {},*accelerator {};
    OSObject *pipe {},*pinnedMap {},*pinnedMemory {};
    XELP::DSI::NativeBacking::Record *record {};
    uintptr_t thread {};
    bool allocating {},freeing {},allocated {},freed {},armed {},published {},modeReady {};
    uint32_t nativeResult {};
    Display13FBMemory::SurfaceReadout proof;
    bool initialized {};
};
static DSIPendingBackingOwner dsiPendingBacking;
static bool dsiPendingTarget(IOService *fb) {
    return fb && __atomic_load_n(&dsiPendingBacking.framebuffer,__ATOMIC_ACQUIRE)==fb;
}

static bool dsiPublishedTarget(IOService *fb) {
    return dsiPendingTarget(fb) && dsiPendingBacking.published && dsiPendingBacking.record &&
        Display13FBMemory::field<void *>(fb,0x4348)==dsiPendingBacking.record;
}


// One DSI0 panel. Publish only after native path/pipe association; the FB and
// immutable timing array remain retained until a quiesced DSI stop can detach
// them. A donor property failure must never leave its raw array pointer dangling.
struct DSIFixedModeOwner {
    IOService *framebuffer {};
    OSArray *array {};
    OSData *data {};
    XELP::DSI::Mode mode;
    XELP::DSI::AppleAdapter::Timing timing;
    XELP::DSI::AppleAdapter::Timing presentation,requested;
    OSData *offeredData {};
    const XELP::DSI::AppleAdapter::Timing *offered {};
    unsigned offerCount {};
    uint32_t activeMode {XELP::DSI::AppleAdapter::FixedModeID};
    uintptr_t changingThread {},logical {};
    bool presentationReady {},presentationFault {};
    uint32_t clientMode {XELP::DSI::AppleAdapter::FixedModeID};
    bool ready {};
};
static DSIFixedModeOwner dsiFixedMode;
static bool dsiModeTarget(IOService *fb) {
    return fb && __atomic_load_n(&dsiFixedMode.framebuffer,__ATOMIC_ACQUIRE)==fb;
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
static bool dsiGateStrictTarget(IOService *fb,OSObject *path) {
    auto &c=display13FBPower;
    if(!fb || fb->getMetaClass()->getClassSize()<0x4B90)return false;
    if(XE::callbackXE->adlnOutputWiring.dsi!=1)return false;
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
static uintptr_t dsiLogicalSurface(const void *fb) {
    const auto &o=dsiFixedMode;
    return fb && __atomic_load_n(&o.framebuffer,__ATOMIC_ACQUIRE)==fb ?
        __atomic_load_n(&o.logical,__ATOMIC_ACQUIRE) : 0;
}
static const XELP::DSI::AppleAdapter::Timing *dsiPresentation(uint32_t mode) {
    auto &o=dsiFixedMode;
    if(o.changingThread && o.presentationReady && mode==o.activeMode)return &o.presentation;
    const XELP::DSI::AppleAdapter::Timing *selected=nullptr;
    for(unsigned i=0;i<o.offerCount;++i)if(o.offered[i].reservedA[0]==mode){selected=&o.offered[i];break;}
    if(!selected && XELP::DSI::AppleAdapter::acceptsMode(mode,o.clientMode))selected=&o.timing;
    if(!selected && o.presentationReady && mode==o.activeMode)selected=&o.presentation;
    if(!selected)return nullptr;
    // UI orientation is not a request for driver-side scaling/rotation.
    // Preserve the timing actually supplied by CoreDisplay. Fabricating a
    // landscape logical buffer here changes the compositor's target geometry.
    return selected;
}
// The DSI adapter now accepts actual OS quarter-turn timings and allocates
// their scaled GPU source. Expose that support when CoreDisplay builds modes.
static void dsiAdvertisePresentation(IOService *fb) {
    auto data=OSDynamicCast(OSData,fb->getProperty("IOFBScalerInfo"));
    if(!data || data->getLength()!=48)return;
    uint32_t scaler[12];memcpy(scaler,data->getBytesNoCopy(),sizeof(scaler));
    if(!(scaler[4]&0x20)){scaler[4]|=0x20;fb->setProperty("IOFBScalerInfo",scaler,sizeof(scaler));}
}
struct DSIModeScope {
    IORecursiveLock *lock;
    explicit DSIModeScope(IOService *fb):lock(Display13FBMemory::field<IORecursiveLock *>(fb,0x4220)) {
        if(lock)IORecursiveLockLock(lock);
    }
    ~DSIModeScope(){release();}
    // G12: explicit early release so diagnostic publication can run
    // after this scope's recursive level is dropped, not inside it.
    void release(){if(lock){IORecursiveLockUnlock(lock);lock=nullptr;}}
};
static bool dsiModeCoherent(IOService *fb) {
    const auto &o=dsiFixedMode;
    return o.ready && o.array && o.data && o.array->getCount()==1 && o.array->getObject(0)==o.data &&
        o.data->getLength()==sizeof(o.timing) && !memcmp(o.data->getBytesNoCopy(),&o.timing,sizeof(o.timing)) &&
        Display13FBMemory::field<OSArray *>(fb,0x4260)==o.array && fb->getProperty("IOFBDetailedTimings")==o.array;
}
