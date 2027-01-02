#!/usr/bin/env python3
"""Execute DSI cache hooks with real binding/boot helpers and bounded fake objects."""
from pathlib import Path
from production_source import read_source
import hashlib,re,subprocess,sys,tempfile
root=Path(__file__).resolve().parents[1]
s=read_source(root/'WhateverXe/kern_xe.cpp')
names=['publishDSIUpdateCacheReceipt','updateDSIBootCache','wrapDSIUpdateCache','wrapDSIGetCRTC']
functions='\n'.join(re.search(r'(?:bool|void) XE::'+n+r'\([^;{]*\{.*?\n\}',s,re.S)[0] for n in names)
functions=re.search(r'static bool dsiCachePath\([^;{]*\{.*?\n\}',s,re.S)[0]+'\n'+functions
binding=re.search(r'static TGLFBBinding::Readout adlnInspectPathBinding\([^;{]*\{.*?\n\}',s,re.S)[0]
boot=(root/'tests/dsi_boot.cpp').read_text();io=boot[boot.index('struct IO {'):boot.index('Boot capture(')]
# Non-source cache-word drift must be caught by the two snapshots as well.
assert 'bool driftOnWrite=false,driftOnce=false,strict=false,ignoreWrites=false;' in io
io=io.replace('bool driftOnWrite=false,driftOnce=false,strict=false,ignoreWrites=false;','bool driftOnWrite=false,driftOnce=false,strict=false,ignoreWrites=false,cacheDrift=false;unsigned cacheReads=0;')
assert 'cacheDrift=false' in io
assert 'reads.push_back(reg);auto v=regs[reg];' in io
io=io.replace('reads.push_back(reg);auto v=regs[reg];','reads.push_back(reg);if(cacheDrift && reg==0x701CC && ++cacheReads==2)++regs[reg];auto v=regs[reg];')
if len(sys.argv)>1:
 b=Path(sys.argv[1]).read_bytes();assert hashlib.sha256(b).hexdigest()=='c004fc1ac9ee4157e2e12736f40fa6639bde025a279326beeb9dd48c9b445731'
 install=re.search(r'bool XE::processDisplay13DSICache\([^;{]*\{.*?\n\}',s,re.S)[0]
 offsets=[int(x,0) for x in re.search(r'offsets\[\]=\{([^}]+)',install)[1].split(',')]
 entries=re.search(r'entries\[\]\[16\]=\{(.*?)\};',install,re.S)[1]
 for offset,row in zip(offsets,re.findall(r'\{([^}]+)\}',entries)):
  assert b[offset:offset+16]==bytes(int(x,0) for x in row.split(','))
 # Native path+34 is pipe CSC mode, not DDI_BUF_CTL. Scaler tables use -10/-C.
 assert b[0x91315:0x9131e]==bytes.fromhex('8d9080a40400895734')
 import struct
 assert struct.unpack_from('<2I',b,0x99f30)==(0x68180,0x68280)
 assert struct.unpack_from('<2I',b,0x99f48)==(0x68170,0x68270)
 assert struct.unpack_from('<2I',b,0x99f60)==(0x68174,0x68274)
code=r'''
#include "kern_dsi_native_cache.hpp"
#include "kern_dsi_gate.hpp"
#include "kern_tgl_fb_binding.hpp"
#include "kern_display13_power_bridge.hpp"
#include "kern_display13_transcoder.hpp"
#include <cassert>
#include <cstdio>
#include <map>
#include <vector>
using namespace XELP::DSI;
IO_FIXTURE
struct OSObject {alignas(8) uint8_t bytes[0x4B90]{};unsigned size=sizeof(bytes);
 OSObject *getMetaClass(){return this;}unsigned getClassSize(){return size;}};
using IOService=OSObject;
unsigned level=0,faults=0,nativeCache=0,nativeCRTC=0;
struct IOLock{};struct IORecursiveLock{};
void IOLockLock(IOLock*){assert(level==0 || level==1);level+=2;}void IOLockUnlock(IOLock*){assert(level>=2);level-=2;}
void adlnFault(bool &flag,unsigned){assert(level>=2);flag=true;++faults;}
struct DSIModeScope {IORecursiveLock *lock;explicit DSIModeScope(IOService *fb):lock(Display13FBMemory::field<IORecursiveLock*>(fb,0x4220)){assert(level==0);if(lock)level=1;}
 ~DSIModeScope(){release();}
 void release(){if(lock){assert(level==1);level=0;lock=nullptr;}}};
struct Display13FBBootIO {IO *map;bool readable(uint32_t r){return map && map->readable(r);}uint32_t read(uint32_t r){return map->read(r);}};
struct {IOLock *lock;IOService *controller;OSObject *access,*dsiPort;IO *map;
 Display13Transcoder::Bindings transcoders;Readout bootDSI;Display13Power::NativeBridge bridge;
 bool memoryFaulted=false,clockFaulted=false;} display13FBPower;
uintptr_t display13FBExpectedOwner(IOService*){return 0;}
uintptr_t dsiLogicalSurface(const void*){return 0;}
BINDING
XELPMemory::Layout xelpMemory;bool display13Offline=false;
void originalCache(IOService*,IOService*,OSObject*){++nativeCache;}
void originalCRTC(IOService*,IOService*,OSObject*){++nativeCRTC;}
#define FunctionCast(f,p) reinterpret_cast<decltype(&f)>(p)
bool publishedBacking=false;bool dsiPublishedTarget(IOService*){return publishedBacking;}
unsigned propertyWrites=0;
struct IORegistryEntry {static IORegistryEntry *getRegistryRoot(){static IORegistryEntry root;return &root;}
 // G12: publication must run with c.lock and the DSIModeScope level dropped.
 void setProperty(const char*,const void*,unsigned n){assert(level==0 && n==112*8);++propertyWrites;}};
bool dsiGateStrictTarget(IOService*,OSObject*){return true;}
struct XE {
 // G14 gate stub: dual=false admits everything (pre-G13 behavior);
 // the gate contract itself is covered by tests/dsi_gate.cpp.
 uint32_t dsiGateLevel=6;bool dsiGateBlocked=false;
 volatile uint32_t dsiGateHeartbeatStopped=0;
 uint64_t dsiGateReceipt[16]{};uint64_t dsiGateReceiptExt[80]{};
 bool dsiGateDual()const{return false;}
 uint32_t dsiGateEffectiveLevel()const{return XELP::DSI::Gate::effectiveLevel(dsiGateLevel);}
 bool dsiGateEnter(XELP::DSI::Gate::Action a,bool t=true){return XELP::DSI::Gate::enter(dsiGateReceipt,dsiGateReceiptExt,dsiGateLevel,false,a,dsiGateBlocked,t);}
 void dsiGateComplete(XELP::DSI::Gate::Action a,bool t=true){XELP::DSI::Gate::complete(dsiGateReceipt,false,a,t);}
 void dsiGateFail(XELP::DSI::Gate::Action a,uint64_t c,bool t=true){XELP::DSI::Gate::fail(dsiGateReceipt,false,a,c,t);}
 void dsiGateNoop(uint32_t=0){}
 void flushDSIGateReceipt(){}
 void dsiG15Mark(XELP::DSI::Gate::Stage,uint32_t=0,uint32_t=0){}
 void dsiG15Own(uint32_t){}
 void dsiG15Word(unsigned,uint64_t){}
 void dsiG15CaptureClock(unsigned,XELP::DSI::Gate::Stage){}
 template<class T> void dsiGateTxnEntry(uint32_t,T*){}
 void dsiGateTxnExit(uint32_t,uint32_t){}
 void dsiGateTxnOrg(uint32_t){}
 void dsiGateCaptureRegs(uintptr_t){}
 template<class T> void dsiGateWMShadow(const T&,const T&){}
 template<class T> bool dsiGateHeartbeat(T*){return true;}

 bool dsiCacheHooksReady=true,dsiResourcesReady=true;IOService *adlnTopologyController;
 struct {uint32_t transport=0;} dsiProfile;
 uint64_t dsiUpdateCacheReceipt[112]{},dsiUpdateCacheFirstFail[112]{},dsiUpdateCacheHardFail[112]{};
 uint64_t dsiUpdateCacheCalls=0,dsiUpdateCacheFailures=0,dsiUpdateCacheSuccesses=0,
  dsiUpdateCacheSoft=0,dsiUpdateCacheHard=0,dsiUpdateCacheFirstFailCall=0,
  dsiUpdateCacheFirstHardCall=0,dsiUpdateCacheFirstSuccessCall=0;
 bool dsiUpdateCacheEverSucceeded=false;
 uint32_t dsiUpdateCacheClass=0;volatile uint32_t dsiUpdateCacheReceiptLock=0;
 uint64_t dsiUpdateCachePublish[3][112]{};volatile uint32_t dsiUpdateCachePublishLock=0;
 uint64_t dsiUpdateCacheScratch[112]{};
 uint64_t dsiG70BootCacheLast{}; // stage70 publish-ring aux source
 NativeCache::Detail dsiUpdateCacheDetail;NativeCache::View dsiUpdateCacheView;
 void publishDSIUpdateCacheReceipt(unsigned mask);
 Display13OutputWiring adlnOutputWiring;alignas(8) uint8_t adlnPlatform[0x1C0]{};
 uintptr_t orgDSICache[2]{reinterpret_cast<uintptr_t>(originalCache),reinterpret_cast<uintptr_t>(originalCRTC)};Boot dsiBoot;
 bool updateDSIBootCache(IOService *,IOService *,OSObject *);
 static void wrapDSIUpdateCache(IOService *,IOService *,OSObject *);
 static void wrapDSIGetCRTC(IOService *,IOService *,OSObject *);
} xe,*callbackXE=&xe;
FUNCTIONS
template<class T>void put(void *p,unsigned off,T value){memcpy(static_cast<uint8_t*>(p)+off,&value,sizeof(value));}
int main(){
 IOLock lock;IORecursiveLock fbLock;IO io;IOService controller,fb;OSObject path,plane,port,scaler,access;
 auto &c=display13FBPower;c.lock=&lock;c.map=&io;c.controller=xe.adlnTopologyController=&controller;
 c.access=&access;c.dsiPort=&port;c.transcoders.dsi0Pipe=0;
 xe.adlnOutputWiring.valid=true;xe.adlnOutputWiring.dsi=1;xe.adlnOutputWiring.hdmi=2;xe.adlnOutputWiring.ddc[1]=2;
 xe.adlnPlatform[0x12]=9;uint32_t panel[]={0,0,0,0,2,0x18};memcpy(xe.adlnPlatform+0x20,panel,sizeof(panel));
 uint32_t hdmi[]={1,2,2,0,0x800,0x202};memcpy(xe.adlnPlatform+0x38,hdmi,sizeof(hdmi));
 put(&port,0x548,reinterpret_cast<uint32_t*>(xe.adlnPlatform+0x20));put(&port,0x550,1U);
 put(&controller,0xD5C,1U);put(&controller,0xD60,&fb);put(&controller,0xC40,&access);put(&controller,0xF58,&plane);
 put(&fb,0x1D0,&controller);put(&fb,0x4A40,&access);put(&fb,0x4220,&fbLock);
 put(&path,0x32B0,&fb);put(&path,0x32C8,&plane);put(&path,0x3648,&port);put(&path,0x32C0,&scaler);put(&path,0x34,0x4A480U);
 put(&plane,0x68,&fb);put(&plane,0x70,&path);put(&plane,0x90,&access);put(&plane,0xA0,0x7027CU);put(&plane,0xA4,0x7017CU);
 for(unsigned i=0;i<6;++i)put(&plane,NativeCache::PlaneAddressFields[i],NativeCache::PlaneRegisters[i]);
 put(&scaler,0x28,&access);put(&scaler,0x30,0x68180U);put(&scaler,0x34,0x68170U);put(&scaler,0x38,0x68174U);
 xelpMemory=io.memory;xe.dsiBoot=captureBoot(io,AlderLakeN::readDisplay(io,true),profile(),io.memory,true);
 assert(verifyBootPrefix(io,xe.dsiBoot,io.memory));c.bootDSI=xe.dsiBoot.source;
 io.regs[0x45454]=3;io.regs[0x42000]=0x8E380000;
 io.regs[0x6B010]=c.bootDSI.vtotal;io.regs[0x6001C]=0x0437077F;io.regs[0x70030]=0x20;
 io.regs[0x4A480]=0x1234;io.regs[0x701CC]=0x5000;io.regs[0x68170]=0x11;io.regs[0x68174]=0x22;
 auto &b=c.bridge;auto &s=b.state;b.begun=true;b.selectedPorts=3;s.ready=true;s.allowed=Display13Power::All;
 const auto pg=Display13Power::dependencies(Display13Power::nativeScope(1));
 const auto ddi=Display13Power::dependencies(Display13Power::ddiDomain(0));s.borrowed=pg|ddi;
 for(unsigned i=0;i<Display13Power::Count;++i)if(s.borrowed&(1U<<i))s.refs[i]=2;
 b.pgRefs[0]=1;b.pgLease[0].owner=&s;b.pgLease[0].domains=pg;
 b.ddiRefs[0]=1;b.ddiLease[0].owner=&s;b.ddiLease[0].domains=ddi;
 const auto unchanged=[&]{auto before=path,oldPlane=plane,oldScaler=scaler;
  assert(!xe.updateDSIBootCache(&controller,&fb,&path));
  assert(!memcmp(path.bytes,before.bytes,sizeof(path.bytes)) && !memcmp(plane.bytes,oldPlane.bytes,sizeof(plane.bytes)) &&
   !memcmp(scaler.bytes,oldScaler.bytes,sizeof(scaler.bytes)) && !level && !c.memoryFaulted);};
 b.ddiRefs[0]=0;unchanged();b.ddiRefs[0]=1;
 assert(xe.dsiUpdateCacheReceipt[4]==22 && xe.dsiUpdateCacheReceipt[5]==2);
 assert(xe.dsiUpdateCacheFirstFail[4]==22 && xe.dsiUpdateCacheFirstFail[1]==1);
 xe.dsiResourcesReady=false;unchanged();xe.dsiResourcesReady=true;
 assert(xe.dsiUpdateCacheReceipt[4]==4 && (xe.dsiUpdateCacheReceipt[55]&(1<<5)) && !(xe.dsiUpdateCacheReceipt[55]&(3<<3))); // G12 capture skipped on bound failure
 assert(xe.dsiUpdateCacheFirstFail[4]==22); // frozen root cause
 put(&path,0x34,0x64000U);unchanged();put(&path,0x34,0x4A480U);
 put(&plane,0x9C,0x70184U);unchanged();put(&plane,0x9C,0x701CCU);
 put(&scaler,0x34,0x68190U);unchanged();put(&scaler,0x34,0x68170U);
 io.regs[0x6001C]^=1;unchanged();io.regs[0x6001C]^=1;
 assert(xe.dsiUpdateCacheReceipt[4]==29);
 assert((xe.dsiUpdateCacheReceipt[65]>>32)==0x0437077F);
 assert((xe.dsiUpdateCacheReceipt[65]&0xFFFFFFFF)==0x0437077E);
 io.regs[0x6B010]^=1;unchanged();io.regs[0x6B010]^=1;
 io.missing=0x701CC;unchanged();io.missing=UINT32_MAX;
 assert(xe.dsiUpdateCacheReceipt[4]==28 && (xe.dsiUpdateCacheReceipt[56]&(1U<<14)));
 io.cacheDrift=true;unchanged();io.cacheDrift=false;
 assert(xe.dsiUpdateCacheReceipt[4]==35 && (xe.dsiUpdateCacheReceipt[82]&(1U<<14)));
 assert(xe.updateDSIBootCache(&controller,&fb,&path));
 assert(Display13FBMemory::field<uint32_t>(&path,0x138)==c.bootDSI.htotal && Display13FBMemory::field<uint32_t>(&path,0x144)==c.bootDSI.vtotal);
 assert(!Display13FBMemory::field<uint32_t>(&path,0x13C) && !Display13FBMemory::field<uint32_t>(&path,0x12C) && !Display13FBMemory::field<uint32_t>(&path,0x168));
 assert(Display13FBMemory::field<uint32_t>(&path,0x18C)==0x1234 && Display13FBMemory::field<uint32_t>(&plane,0x104)==0x5001);
 assert(Display13FBMemory::field<uint32_t>(&scaler,0x48)==0x11 && Display13FBMemory::field<uint32_t>(&scaler,0x4C)==0x22);
 XE::wrapDSIGetCRTC(&controller,&fb,&path);assert(!nativeCache && !nativeCRTC && !faults);
 auto originalRegs=io.regs;publishedBacking=true;
 io.regs[0x7019C]=0x40400000;io.regs[0x70180]=0x94001008;io.regs[0x70188]=34;io.regs[0x70080]=0x27;
 assert(xe.updateDSIBootCache(&controller,&fb,&path));
 assert(Display13FBMemory::field<uint32_t>(&plane,0x120)==0x40400000 && Display13FBMemory::field<uint32_t>(&path,0x170)==0x27);
 io.regs[0x6B000]^=1;unchanged();io.regs=originalRegs;publishedBacking=false;
 assert(xe.updateDSIBootCache(&controller,&fb,&path));
 b.ddiRefs[0]=0;XE::wrapDSIGetCRTC(&controller,&fb,&path);assert(faults==1 && c.memoryFaulted);b.ddiRefs[0]=1;c.memoryFaulted=false;
 put(&path,0x3640,1U);put(&port,0x120,1U);XE::wrapDSIGetCRTC(&controller,&fb,&path);XE::wrapDSIUpdateCache(&controller,&fb,&path);
 assert(nativeCRTC==1 && nativeCache==1);
 put(&path,0x3640,3U);XE::wrapDSIGetCRTC(&controller,&fb,&path);
 assert(nativeCRTC==1 && c.memoryFaulted && faults==2);c.memoryFaulted=false;
 XE::wrapDSIUpdateCache(&controller,&fb,nullptr);assert(nativeCache==1 && c.memoryFaulted && faults==3);
 xe.adlnOutputWiring.dsi=0;
 XE::wrapDSIGetCRTC(&controller,&fb,nullptr);assert(nativeCRTC==2);
 // G11 dual-link soft/hard classification (transport==1 only).
 xe.adlnOutputWiring.dsi=1;xe.dsiProfile.transport=1;
 put(&path,0x3640,0U);put(&port,0x120,0U);
 xe.dsiUpdateCacheEverSucceeded=false;xe.dsiUpdateCacheFirstFailCall=0;
 xe.dsiUpdateCacheFirstHardCall=0;c.memoryFaulted=false;
 const unsigned faultsBefore=faults;
 xe.dsiResourcesReady=false;
 XE::wrapDSIUpdateCache(&controller,&fb,&path);
 assert(faults==faultsBefore && !c.memoryFaulted);
 assert(xe.dsiUpdateCacheReceipt[5]==1 && xe.dsiUpdateCacheFirstFail[4]==4);
 xe.dsiResourcesReady=true;
 assert(xe.updateDSIBootCache(&controller,&fb,&path));
 // Success once: later bound failure is hard even on dual-link.
 b.ddiRefs[0]=0;XE::wrapDSIUpdateCache(&controller,&fb,&path);
 assert(faults==faultsBefore+1 && c.memoryFaulted);
 b.ddiRefs[0]=1;c.memoryFaulted=false;
 // Exact mismatch is hard before any success; receipt exp/obs recorded.
 xe.dsiUpdateCacheEverSucceeded=false;io.regs[0x6001C]^=1;
 XE::wrapDSIUpdateCache(&controller,&fb,&path);
 assert(faults==faultsBefore+2 && c.memoryFaulted);
 assert(xe.dsiUpdateCacheReceipt[4]==29 && xe.dsiUpdateCacheHardFail[4]==22);
 io.regs[0x6001C]^=1;c.memoryFaulted=false;
 // Null plane is a guarded shape failure, not a dereference.
 xe.dsiUpdateCacheEverSucceeded=false;
 put(&path,0x32C8,(OSObject*)nullptr);
 assert(!xe.updateDSIBootCache(&controller,&fb,&path));
 assert(!(xe.dsiUpdateCacheReceipt[40]&1) && xe.dsiUpdateCacheReceipt[5]==1);
 put(&path,0x32C8,&plane);
 assert(propertyWrites>0);
 assert(io.writes.empty() && !level);for(auto reg:io.reads)assert(reg<0xC7200 || reg>0xC8258);
 // G12 publish isolation: logarithmic throttle, trylock drops, mask 0.
 xe.dsiProfile.transport=1;xe.dsiResourcesReady=false;c.memoryFaulted=false;
 xe.dsiUpdateCacheCalls=xe.dsiUpdateCacheFailures=xe.dsiUpdateCacheSuccesses=0;
 xe.dsiUpdateCacheSoft=xe.dsiUpdateCacheHard=0;
 xe.dsiUpdateCacheFirstFailCall=xe.dsiUpdateCacheFirstHardCall=0;
 xe.dsiUpdateCacheFirstSuccessCall=0;xe.dsiUpdateCacheEverSucceeded=false;
 const unsigned expectWrites[10]={2,1,0,1,0,0,0,1,0,0}; // calls 1..10
 for(unsigned i=0;i<10;++i){const unsigned before=propertyWrites;
  assert(!xe.updateDSIBootCache(&controller,&fb,&path));
  assert(propertyWrites-before==expectWrites[i]);}
 assert(xe.dsiUpdateCacheReceipt[4]==4 && (xe.dsiUpdateCacheReceipt[55]&(1<<5)));
 // Commit trylock contention: copy/publish dropped, counters/class intact.
 xe.dsiUpdateCacheReceipt[1]=777;xe.dsiUpdateCacheReceiptLock=1;
 {const unsigned before=propertyWrites;
  assert(!xe.updateDSIBootCache(&controller,&fb,&path));
  assert(propertyWrites==before && xe.dsiUpdateCacheReceipt[1]==777);}
 assert(xe.dsiUpdateCacheCalls==11 && xe.dsiUpdateCacheFailures==11 &&
  xe.dsiUpdateCacheClass==1);
 xe.dsiUpdateCacheReceiptLock=0;
 // Publish trylocks: contended publish/receipt locks drop, never spin.
 xe.dsiUpdateCachePublishLock=1;
 {const unsigned before=propertyWrites;xe.publishDSIUpdateCacheReceipt(1);
  assert(propertyWrites==before && xe.dsiUpdateCachePublishLock==1);}
 xe.dsiUpdateCachePublishLock=0;xe.dsiUpdateCacheReceiptLock=1;
 {const unsigned before=propertyWrites;xe.publishDSIUpdateCacheReceipt(7);
  assert(propertyWrites==before && !xe.dsiUpdateCachePublishLock);}
 xe.dsiUpdateCacheReceiptLock=0;
 // mask==0: no lock, no staging copy, no registry write.
 xe.dsiUpdateCachePublish[0][0]=999;
 {const unsigned before=propertyWrites;xe.publishDSIUpdateCacheReceipt(0);
  assert(propertyWrites==before && xe.dsiUpdateCachePublish[0][0]==999 &&
   !xe.dsiUpdateCachePublishLock && !xe.dsiUpdateCacheReceiptLock);}
 // First success publishes even off a power of two; the next success not.
 xe.dsiResourcesReady=true;xe.dsiUpdateCacheCalls=10;
 xe.dsiUpdateCacheFirstSuccessCall=0;xe.dsiUpdateCacheEverSucceeded=false;
 {const unsigned before=propertyWrites;
  assert(xe.updateDSIBootCache(&controller,&fb,&path));
  assert(propertyWrites-before==1 && (xe.dsiUpdateCacheReceipt[55]&(1<<4)));}
 {const unsigned before=propertyWrites;
  assert(xe.updateDSIBootCache(&controller,&fb,&path));
  assert(propertyWrites==before);}
 // First hard failure publishes (last+hard) off a power of two.
 xe.dsiProfile.transport=0;xe.dsiResourcesReady=false;
 xe.dsiUpdateCacheCalls=20;xe.dsiUpdateCacheFirstHardCall=0;
 xe.dsiUpdateCacheEverSucceeded=false;
 {const unsigned before=propertyWrites;
  assert(!xe.updateDSIBootCache(&controller,&fb,&path));
  assert(propertyWrites-before==2 && xe.dsiUpdateCacheClass==2);}
 xe.dsiProfile.transport=1;xe.dsiResourcesReady=true;
 // G13 active-branch classification: volatile memcmp/word failures
 // are soft record-only even after success; exact stable mismatch
 // stays hard and latches.
 publishedBacking=true;xe.dsiUpdateCacheEverSucceeded=true;c.memoryFaulted=false;
 {const unsigned before=faults;io.cacheReads=0;io.cacheDrift=true;
  XE::wrapDSIUpdateCache(&controller,&fb,&path);io.cacheDrift=false;
  assert(faults==before && !c.memoryFaulted);
  assert(xe.dsiUpdateCacheReceipt[4]==35 && xe.dsiUpdateCacheReceipt[5]==1);}
 {const unsigned before=faults;io.missing=0x701CC;
  XE::wrapDSIUpdateCache(&controller,&fb,&path);io.missing=UINT32_MAX;
  assert(faults==before && !c.memoryFaulted);
  assert(xe.dsiUpdateCacheReceipt[4]==28 && xe.dsiUpdateCacheReceipt[5]==1);}
 {const unsigned before=faults;io.regs[0x6001C]^=1;
  XE::wrapDSIUpdateCache(&controller,&fb,&path);io.regs[0x6001C]^=1;
  assert(faults==before+1 && c.memoryFaulted);
  assert(xe.dsiUpdateCacheReceipt[4]==29 && xe.dsiUpdateCacheReceipt[5]==2);
  c.memoryFaulted=false;}
 publishedBacking=false;
 puts("PASS production DSI cache: native object binding, split timing/pipe fields, coherent snapshots, no partial publication, no PWM, failure latch and external fallback");
}
'''.replace('IO_FIXTURE',io).replace('BINDING',binding).replace('FUNCTIONS',functions)
with tempfile.TemporaryDirectory(prefix='dsi-native-cache-') as directory:
 p=Path(directory);(p/'test.cpp').write_text(code)
 subprocess.run(['clang++','-std=c++17','-O1','-fsanitize=address,undefined','-I'+str(root/'WhateverXe'),str(p/'test.cpp'),'-o',str(p/'test')],check=True)
 subprocess.run([str(p/'test')],check=True)
