#include "kern_backlight_profile.hpp"
#include <cassert>
#include <cstdio>
int main() {
 using namespace XeBacklightProfile;
 // The native T profile is a big-endian count followed by that many levels.
 const unsigned count=(curve[0]<<8)|curve[1];
 assert(sizeof(curve)==2+2*count);
 unsigned previous=0;
 for(unsigned i=0;i<count;++i) {
  const unsigned value=(curve[2+2*i]<<8)|curve[3+2*i];
  assert(i ? value>previous : value==0);previous=value;
 }
 assert(previous>65000 && previous<=65535);
 // Stage120: uid is no longer an eligibility gate (119 proved it was the
 // sole blocker); internal + full 16-bit range remain required.
 assert(eligible(0,65535,true));
 assert(!eligible(0,65535,false));
 assert(!eligible(1,65535,true));
 assert(!eligible(0,0,true));assert(!eligible(0,65536,true));
 unsigned uid=777;
 assert(parseUid("19",uid) && uid==19);
 assert(parseUid("16",uid) && uid==16);
 assert(parseUid("5",uid) && uid==5);
 assert(parseUid("0",uid) && uid==0);
 assert(!parseUid("",uid));
 assert(!parseUid(nullptr,uid));
 assert(!parseUid("PNLF",uid));
 assert(!parseUid("19x",uid));
 assert(!parseUid(" 19",uid));
 assert(!parseUid("10000",uid));
 assert(packText8("16")==0x3631);
 assert(packText8("PNLF")==0x464c4e50);
 assert(packText8("")==0);
 assert(packText8(nullptr)==0);
 assert(packText8("123456789")==0x3837363534333231ULL);
 puts("PASS: profile shape, monotonic levels, range/internal eligibility, uid parse/pack");
}
