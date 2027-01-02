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
inline bool eligible(unsigned uid,unsigned minimum,unsigned maximum,bool internal) {
 return internal && uid==19 && minimum==0 && maximum==65535;
}
// Stage119 match receipt, written by wrapPanelSetDisplay (kern_host.cpp),
// published flush-only in WEX119BkltReceipt [51..54]:
// [51]=matchCalls [52]=owned|internal<<1|uidForm<<2|uidValue<<8|
//   productPresent<<24|rangeOk<<25|productId<<32
//   (uidForm 0=absent 1=OSString 2=OSNumber 3=other;
//    uidValue is 19/0 for OSString, raw value for OSNumber)
// [53]=pwmMin|pwmMax<<32 (~0|0 when range query failed)
// [54]=eligible|profileInjected<<1|setDisplayResult<<2|
//   applePanelsPresent<<3|applePanelPresent<<4|keyExists<<5
extern uint64_t matchCalls,matchInputs,matchRange,matchOutcome;
}
