// Generic 16-bit PWM curve from WhateverGreen (BSD-3-Clause), F19Txxxx.
// PNLF UID 19 selects a software brightness profile, not a panel identity.
#pragma once
#include <stdint.h>
namespace XeBacklightProfile {
constexpr uint8_t curve[] = {
 0x00,0x11,0x00,0x00,0x02,0x8F,0x03,0x53,0x04,0x5A,0x05,0xA1,
 0x07,0xAE,0x0A,0x3D,0x0E,0x14,0x13,0x74,0x1A,0x5E,0x24,0x18,
 0x31,0xA9,0x44,0x59,0x5E,0x76,0x83,0x11,0xB6,0xC7,0xFF,0x7B
};
// Stage120: uid==19 is no longer a gate. Stage119 proved owned/internal/
// product/pwm-range all pass and only uid!=19 kept eligible false, so the
// profile is injected under both F19T<product> and F<actual uid>T<product>
// instead of depending on ACPI publishing _UID as 19.
inline bool eligible(unsigned minimum,unsigned maximum,bool internal) {
 return internal && minimum==0 && maximum==65535;
}
// Parse a decimal _UID string ("19", "16", "5"); digits only, no sign,
// no spaces, value capped so the F<uid>T key stays sane.
inline bool parseUid(const char *text,unsigned &uid) {
 if(!text || !*text)return false;
 unsigned value=0;
 for(const char *p=text;*p;++p) {
  if(*p<'0' || *p>'9')return false;
  value=value*10+unsigned(*p-'0');
  if(value>9999)return false;
 }
 uid=value;
 return true;
}
// Pack first 8 bytes of a string little-endian for the receipt.
inline uint64_t packText8(const char *text) {
 uint64_t packed=0;
 if(text)for(unsigned i=0;i<8 && text[i];++i)
  packed|=uint64_t(uint8_t(text[i]))<<(i*8);
 return packed;
}
// Stage120 match receipt, written by wrapPanelSetDisplay (kern_host.cpp),
// published flush-only in WEX123BkltReceipt [51..56]:
// [51]=matchCalls [52]=owned|internal<<1|uidForm<<2|uidValue<<8|
//   productPresent<<24|rangeOk<<25|productId<<32
//   (uidForm 0=absent 1=OSString 2=OSNumber 3=other;
//    uidValue is the parsed decimal for OSString (0 when unparseable),
//    raw value for OSNumber)
// [53]=pwmMin|pwmMax<<32 (~0|0 when range query failed)
// [54]=eligible|profileInjected<<1|setDisplayResult<<2|
//   applePanelsPresent<<3|applePanelPresent<<4|keyExists<<5
//   (panels/panel/key recorded unconditionally since stage120)
// [55]=_UID text first 8 bytes LE (OSNumber formatted decimal)
// [56]=provider name (fallback _HID) first 8 bytes LE
extern uint64_t matchCalls,matchInputs,matchRange,matchOutcome,
 matchUidText,matchProviderText;
}
