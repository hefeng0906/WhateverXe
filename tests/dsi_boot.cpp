#include "kern_dsi_boot.hpp"
#include "kern_dsi_restart.hpp"
#include "kern_display13_boot.hpp"
#include <cassert>
#include <cstdio>
#include <map>
#include <fstream>
#include <vector>
using namespace XELP::DSI;
struct IO {
 std::map<uint32_t,uint32_t> regs;
 std::vector<uint32_t> reads,writes;
 XELPMemory::Layout memory=XELPMemory::decode(0x03C1,0x7A800000,0);
 uint32_t ptes=0,scanPos=0,badPTE=UINT32_MAX,missing=UINT32_MAX,changeAt=UINT32_MAX,changeReg=0;
 uint32_t flipOnceAt=UINT32_MAX,flipOnceReg=0;bool flipArmed=false,flipDone=false;
 bool driftOnWrite=false,driftOnce=false,strict=false,ignoreWrites=false;
 std::vector<std::pair<uint32_t,uint32_t>> writeLog;
 uint32_t corruptWriteReg=0,corruptWriteValue=0;
 IO(){
  assert(XELPMemory::reservation(memory,memory.base+memory.bytes-0x100000));
  regs={{0x7B008,0xC0000000},{0x6B400,0x80030006},{0x45404,0xFC0F},{0x70008,0},
   {0x6B030,0x20130300},{0x6B094,1},{0x6B404,0},{0x6B034,0},{0x64000,0x80000000},{0x164280,0x1E07801},
   {0x46014,0xCC000000},{0x16428C,0x3001FB},{0x164290,0xE84},
   {0x6B000,0x04650437},{0x6B008,0x044F044D},{0x6B00C,0x07D1077F},{0x6B014,0x07A907A7},
   {0x51004,0x40000000},{0x70180,0x94000008},{0x70188,68},{0x70190,0x077F0437}};
 }
 bool readable(uint32_t reg){return reg<0x1000000 && reg!=missing && (!strict || regs.count(reg) || reg>=0x800000);}
 uint32_t read(uint32_t reg){
  assert(readable(reg));reads.push_back(reg);auto v=regs[reg];
  if(flipArmed && reg==flipOnceReg){flipArmed=false;flipDone=true;v^=1;} // one transient flip
  return v;
 }
 uint64_t readPTE(uint32_t reg){
  if(reg==0x800000)scanPos=0; // bounded retry rescans from page 0
  assert(reg==0x800000+8*scanPos);const auto index=scanPos++;++ptes;
  if(index==changeAt)regs[changeReg]^=1;
  if(index==flipOnceAt && !flipDone)flipArmed=true;
  return memory.pte(uint64_t(index)*4096)^(index==badPTE?4096:0);
 }
 void write(uint32_t reg,uint32_t v){writes.push_back(reg);writeLog.emplace_back(reg,v);
  if(!ignoreWrites)regs[reg]=reg==corruptWriteReg?corruptWriteValue:v;
  if(driftOnWrite){regs[0x6B000]^=1;if(driftOnce)driftOnWrite=false;}}
};
Profile profile(){Profile p;p.status=ProfileStatus::Valid;p.lanes=4;p.mode={135255,1080,46,22,2,1920,82,40,2,86,154};return p;}
Boot capture(IO &io){return captureBoot(io,AlderLakeN::readDisplay(io,true),profile(),io.memory,true);}
// G5 dual-link fixture: G1 snapshot values, periodic bit selectable.
Profile dualProfile(){Profile p;p.status=ProfileStatus::Valid;p.lanes=4;p.transport=1;
 p.mode={397550,2560,1500,1000,12,1600,32,20,4,271,170};return p;}
IO dualIO(bool periodic){
 IO io;io.regs[0x7B808]=0xC0000000;io.regs[0x6BC00]=0x80030006;io.regs[0x6B894]=1;
 io.regs[0x6B030]=0x18160300;io.regs[0x6B404]=0x10;
 io.regs[0x6B034]=periodic?0x20000001:0x20000000;io.regs[0x6B834]=periodic?1:0;
 io.regs[0x78000]=0x80000500;io.regs[0x78004]=0x80008500;
 io.regs[0x48400]=0x80080000;io.regs[0x48408]=0xC0000000;
 io.regs[0x164280]=0x01E07005;io.regs[0x16428C]=0x00F001F0;io.regs[0x164290]=0x1A84;
 io.regs[0x6B000]=0x059F04FF;io.regs[0x6B008]=0x02530251;
 io.regs[0x6B00C]=0x0681063F;io.regs[0x6B014]=0x06570653;
 io.regs[0x70188]=160;io.regs[0x70190]=0x063F09FF;io.regs[0x6001C]=0x09FF063F;
 io.regs[0x6C10C]=12345;return io;
}
int main(int argc,char **argv){
 // The pre-handoff audit reports real qualification failures without writes
 // or promoting its scratch certificate into an active owner.
 {
  IO observed;auto normal=AlderLakeN::readDisplay(observed,true);Boot scratch;BootAudit audit;
  observed.reads.clear();auditBoot(observed,normal,profile(),observed.memory,false,scratch,audit);
  assert(audit.words[0]==1 && audit.words[1]==uint32_t(BootStatus::Unavailable));
  assert(observed.reads.empty() && !observed.ptes && observed.writes.empty());
  Profile invalid;
  auditBoot(observed,normal,invalid,observed.memory,true,scratch,audit);
  assert(observed.reads.empty() && !observed.ptes);
  auditBoot(observed,normal,profile(),observed.memory,true,scratch,audit);
  assert(scratch.complete() && audit.words[12]==observed.memory.bytes/4096);
  assert(audit.words[22]==1080 && audit.words[23]==1920 && audit.words[24]==4352);
  assert(audit.words[29]==1 && audit.words[30]==811500 && observed.writes.empty());
 }
 for(bool dsb:{false,true}) {
  IO observed;auto normal=AlderLakeN::readDisplay(observed,true);Boot scratch;BootAudit audit;
  if(dsb)observed.regs[0x70B08]=1;else observed.badPTE=17;
  auditBoot(observed,normal,profile(),observed.memory,true,scratch,audit);
  if(dsb)assert(audit.words[1]==uint32_t(BootStatus::Peers) && audit.words[7]==0x70B08 && audit.words[8]==1 && !observed.ptes);
  else assert(audit.words[1]==uint32_t(BootStatus::PTE) && audit.words[9]==0x800000+8*17 &&
      audit.words[12]==17 && audit.words[10]!=audit.words[11] && audit.words[11]==observed.memory.pte(17*4096));
  assert(observed.writes.empty());
 }
 {
  IO observed;auto normal=AlderLakeN::readDisplay(observed,true);Boot scratch;BootAudit audit;
  observed.changeAt=4;observed.changeReg=0x45404;
  auditBoot(observed,normal,profile(),observed.memory,true,scratch,audit);
  assert(audit.words[1]==uint32_t(BootStatus::Changed) && observed.reads.back()==0x45404 && observed.writes.empty());
 }

 // G2 dual-link command DSC certificate from the DRR-WXX G1 snapshot.
 {
  IO io;Profile p;p.status=ProfileStatus::Valid;p.lanes=4;p.transport=1;
  p.mode={397550,2560,1500,1000,12,1600,32,20,4,271,170};
  auto plan=linkPlan(p);assert(plan.valid && plan.afeKHz==397550 && !plan.escapeDivider && !plan.clockTiming);
  assert(!Restart::plan(p,38400).valid); // adopt-preserve, never reprogram
  io.regs[0x7B808]=0xC0000000;io.regs[0x6BC00]=0x80030006;io.regs[0x6B894]=1;
  io.regs[0x6B030]=0x18160300;io.regs[0x6B404]=0x10;io.regs[0x6B034]=0x20000001;
  io.regs[0x78000]=0x80000500;io.regs[0x78004]=0x80008500;
  io.regs[0x48400]=0x80080000;io.regs[0x48408]=0x1234;
  io.regs[0x164280]=0x01E07005;io.regs[0x16428C]=0x00F001F0;io.regs[0x164290]=0x1A84;
  io.regs[0x6B000]=0x059F04FF;io.regs[0x6B008]=0x02530251;
  io.regs[0x6B00C]=0x0681063F;io.regs[0x6B014]=0x06570653;
  io.regs[0x70188]=160;io.regs[0x70190]=0x063F09FF;io.regs[0x6001C]=0x09FF063F;
  auto b=captureBoot(io,AlderLakeN::readDisplay(io,true),p,io.memory,true);
  assert(b.usable() && b.source.complete() && b.source.afeKHz==397550);
  assert(b.geometry.width==2560 && b.geometry.height==1600 && b.geometry.pitch==10240);
  assert(verifyBootPrefix(io,b,io.memory) && b.complete() && io.writes.empty());
  for(auto change:std::map<uint32_t,uint32_t>{{0x6B404,0},{0x6B034,0},{0x78000,0},
   {0x7B808,0},{0x6B894,0},{0x6B000,0x059F04FE},{0x78200,0x80000500}}){
   IO bad=io;bad.ptes=0;bad.regs[change.first]=change.second;
   assert(!captureBoot(bad,AlderLakeN::readDisplay(bad,true),p,bad.memory,true).usable());
  }
 }
 // G5: periodic-bit restore. Good boot zero-write; cleared bit restored
 // on both links only after the hypothetical decode proves the rest of
 // the certificate; every other drift is zero-write fail-closed.
 {
  const auto p=dualProfile();
  { // already-good
   IO io=dualIO(true);PeriodicReceipt r;
   assert(restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(io.writes.empty() && r.words[0]==1 && r.words[1]==1 && !r.words[7]);
   assert(r.words[3]==0x20000001 && r.words[5]==1 && r.words[11]==12345);
  }
  { // both links cleared: exact two writes, then capture passes
   IO io=dualIO(false);PeriodicReceipt r;
   auto normal=AlderLakeN::readDisplay(io,true);
   assert(!captureBoot(io,normal,p,io.memory,true).usable()); // gate intact
   assert(restorePeriodic(io,normal,p,true,r));
   assert((io.writeLog==std::vector<std::pair<uint32_t,uint32_t>>{{0x6B834,1},{0x6B034,0x20000001}}));
   assert(r.words[1]==2 && r.words[7]==3 && r.words[3]==0x20000000 && r.words[4]==0x20000001);
   assert(!r.words[5] && r.words[6]==1 && r.words[8]==uint32_t(ReadoutStatus::Complete));
   assert(r.words[9]==uint32_t(ReadoutStatus::Complete) && r.words[10]==(1|(1ULL<<32)));
   auto b=captureBoot(io,normal,p,io.memory,true);
   assert(b.usable() && verifyBootPrefix(io,b,io.memory) && b.complete());
  }
  { // secondary already set: primary only
   IO io=dualIO(false);io.regs[0x6B834]=1;PeriodicReceipt r;
   assert(restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert((io.writeLog==std::vector<std::pair<uint32_t,uint32_t>>{{0x6B034,0x20000001}}));
   assert(r.words[1]==2 && r.words[7]==2);
  }
  for(auto bad:{0U,1U,0x20000002U}){ // unknown primary state
   IO io=dualIO(false);io.regs[0x6B034]=bad;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(io.writes.empty() && r.words[1]==3 && r.words[2]==0x6B034);
  }
  { // garbage secondary
   IO io=dualIO(false);io.regs[0x6B834]=2;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(io.writes.empty() && r.words[1]==3 && r.words[2]==0x6B834);
  }
  for(auto change:std::map<uint32_t,uint32_t>{{0x78000,0},{0x6B404,0},{0x6B000,0x059F04FE},
   {0x7B808,0},{0x45404,0}}){ // side drift: peers/hypothetical blocks writes
   IO io=dualIO(false);io.regs[change.first]=change.second;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(io.writes.empty() && (r.words[1]==3 || r.words[1]==4));
  }
  { // single-link profile and not-admitted/invalid: not applicable
   IO io;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),profile(),true,r));
   assert(io.writes.empty() && !r.words[1]);
   IO dual=dualIO(false);
   assert(!restorePeriodic(dual,AlderLakeN::readDisplay(dual,true),p,false,r));
   Profile invalid;invalid.transport=1;
   assert(!restorePeriodic(dual,AlderLakeN::readDisplay(dual,true),invalid,true,r));
   assert(dual.writes.empty() && !r.words[1]);
  }
  { // write does not stick: readback fail, no rollback of a third state
   IO io=dualIO(false);io.ignoreWrites=true;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(r.words[1]==5 && r.words[2]==0x6B834 && io.writes.size()==1 && !(r.words[7]&4));
  }
  { // corrupted secondary readback: third value, never touched again
   IO io=dualIO(false);io.corruptWriteReg=0x6B834;io.corruptWriteValue=2;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(r.words[1]==5 && io.regs[0x6B834]==2 && io.writes.size()==1);
  }
  { // post-write drift: rolled back to the boot's original values
   IO io=dualIO(false);io.driftOnWrite=io.driftOnce=true;PeriodicReceipt r;
   assert(!restorePeriodic(io,AlderLakeN::readDisplay(io,true),p,true,r));
   assert(r.words[1]==7 && (r.words[7]&4) && io.regs[0x6B034]==0x20000000 && !io.regs[0x6B834]);
   assert(io.writes.size()==4);
  }
 }
 IO io;auto boot=capture(io);assert(boot.status==BootStatus::Candidate && !boot.complete());
 assert(boot.geometry.width==1080 && boot.geometry.height==1920 && boot.geometry.pitch==4352 && boot.dpt==0);
 assert(verifyBootPrefix(io,boot,io.memory) && boot.complete() && boot.verifiedPages==io.memory.bytes/4096);
 assert(io.writes.empty() && io.ptes==boot.verifiedPages);
 // Candidate capture accepts no unsupported active peer or scaler/DSC path.
 for(auto change:std::map<uint32_t,uint32_t>{{0x7B808,0x80000000},{0x71008,0x80000000},{0x61400,0x80000000},
  {0x70080,1},{0x70280,0x80000000},{0x70780,0x80000000},{0x71180,0x80000000},
  {0x68180,0x80000000},{0x78000,0x80000000},{0x70B08,1},{0x71D08,0x80000000},
  {0x70180,0x94000408},{0x7018C,1},{0x701A4,1},{0x701AC,4096},{0x7019C,1},{0x70188,16},
  {0x6B000,0x04650438},{0x51004,0},{0x42084,UINT32_MAX}}){
  IO bad;bad.regs[change.first]=change.second;assert(!capture(bad).usable() && !bad.ptes && bad.writes.empty());
 }
 for(unsigned index:{0U,8191U,24575U}){
  IO bad;auto b=capture(bad);bad.badPTE=index;assert(!verifyBootPrefix(bad,b,bad.memory));
  assert(b.status==BootStatus::PTE && b.verifiedPages==index && bad.ptes==index+1 && bad.writes.empty());
 }
 for(auto reg:{0x70180U,0x70188U,0x70190U,0x7019CU,0x701ACU,0x42084U,0x6B000U,0x164280U,0x45404U}){
  IO bad;auto b=capture(bad);bad.changeAt=4;bad.changeReg=reg;bad.reads.clear();
  assert(!verifyBootPrefix(bad,b,bad.memory) && b.status==BootStatus::Changed && bad.writes.empty());
  if(reg==0x45404)assert(bad.reads.back()==0x45404); // no DSI/pipe read after power loss
 }
 // G4: one transient flip in the post-PTE window retries the full proof
 // and passes; a permanent change fails all 3 attempts. Receipt names
 // phase/sub/register and snapshots the failure state either way.
 {
  IO io;auto b=capture(io);io.flipOnceAt=4;io.flipOnceReg=0x70180;PrefixReceipt r;
  assert(verifyBootPrefix(io,b,io.memory,&r) && b.complete());
  assert(r.words[0]==1 && r.words[1]==2 && r.words[2]==uint32_t(BootStatus::Complete));
  assert(r.words[3]==io.memory.bytes/4096 && r.words[4]==1);
  assert(r.words[5]==3 && r.words[6]==4 && r.words[7]==0x70180);
  assert(r.words[8]==b.control && r.words[9]==(b.control^1));
  assert((r.words[10]&0xFFFF)==(3|(4<<8)) && r.words[12]==io.regs[0x45404]);
  assert(io.writes.empty());
 }
 {
  IO io;auto b=capture(io);io.changeAt=4;io.changeReg=0x70180;PrefixReceipt r;
  assert(!verifyBootPrefix(io,b,io.memory,&r) && b.status==BootStatus::Changed);
  assert(r.words[1]==3 && r.words[4]==3 && r.words[3]==io.memory.bytes/4096);
  assert(r.words[5]==1 && r.words[6]==4 && r.words[7]==0x70180); // retries die at pre-check
  assert(r.words[8]==b.control && r.words[9]==(b.control^1));
  assert(io.writes.empty());
 }
 {
  IO io;auto b=capture(io);io.badPTE=9;PrefixReceipt r;
  assert(!verifyBootPrefix(io,b,io.memory,&r) && b.status==BootStatus::PTE);
  assert(r.words[1]==1 && r.words[5]==2 && r.words[6]==7 && r.words[7]==0x800000+8*9);
  assert(r.words[8]==io.memory.pte(9*4096) && r.words[9]==(io.memory.pte(9*4096)^4096));
 }
 for(auto reg:{0x70B08U,0x7B808U,0x701ACU,0x51004U}){IO bad;bad.missing=reg;assert(!capture(bad).usable());}
 IO invalid;invalid.memory.reservationKnown=false;assert(capture(invalid).status==BootStatus::Memory);
 IO changed;auto b=capture(changed);auto m=changed.memory;m.allocationEnd-=4096;
 assert(!verifyBootPrefix(changed,b,m) && !changed.ptes);
 // The existing unused-TC cleanup must also retain a DSI source witness.
 for(bool drift:{false,true}){
  IO tc;Display13OutputWiring w;w.valid=true;w.dsi=1;w.hdmi=8;w.ddc[3]=9;
  tc.regs[0x64300]=0xC0;tc.regs[0x161500]=0xC;tc.regs[0x46110]=0;
  auto b=capture(tc);assert(b.usable());auto normal=AlderLakeN::readDisplay(tc,true);
  tc.driftOnWrite=drift;auto result=Display13Boot::releaseUnusedTC(tc,normal,true,w,&b.source);
  if(drift)assert(result.status==Display13Boot::Status::Readback && tc.writes.size()==1);
  else assert(result.status==Display13Boot::Status::Complete && result.cleared==8 && tc.regs[0x64300]==0x80);
  assert(tc.regs[0x70180]==b.control && tc.regs[0x7019C]==b.surface && tc.regs[0x164280]==b.source.mux);
 }
 if(argc==2){
  IO saved;saved.regs.clear();saved.strict=true;std::ifstream f(argv[1]);assert(f);uint32_t a,v;
  while(f>>std::hex>>a>>v)assert(saved.regs.emplace(a,v).second);assert(f.eof());
  // The saved report omits DSB CTRL and real PTEs. Supply explicit synthetic
  // idle DSBs/PTEs for this geometry replay; never call it a live certificate.
  for(unsigned p=0;p<3;++p)for(unsigned d=0;d<3;++d)saved.regs.emplace(0x70B08+0x1000*p+0x100*d,0);
  auto actual=capture(saved);assert(actual.usable());
  assert(actual.geometry.width==1080 && actual.geometry.height==1920 && actual.geometry.pitch==4352);
  assert(verifyBootPrefix(saved,actual,saved.memory));
  puts("saved GOP register geometry accepted; DSB idle and stolen PTEs are synthetic, not collected evidence");
 }
 puts("PASS DSI GOP certificate: native portrait pitch, full prefix, peer exclusion, source drift, unused TC isolation; no scanout/PTE writes");
}
