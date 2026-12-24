#include <stdint.h>

#include "adsb.h"

const uint8_t ADSB_PacketBytes =   14;
const uint8_t ADSB_PacketBits  = 8*14;

// CRC syndrome for every packet bit flipped
const uint32_t ModeS_LongSyndrome[ADSB_PacketBits] =
{ 0x3935EA, 0x1C9AF5, 0xF1B77E, 0x78DBBF, 0xC397DB, 0x9E31E9, 0xB0E2F0, 0x587178,
  0x2C38BC, 0x161C5E, 0x0B0E2F, 0xFA7D13, 0x82C48D, 0xBE9842, 0x5F4C21, 0xD05C14,
  0x682E0A, 0x341705, 0xE5F186, 0x72F8C3, 0xC68665, 0x9CB936, 0x4E5C9B, 0xD8D449,
  0x939020, 0x49C810, 0x24E408, 0x127204, 0x093902, 0x049C81, 0xFDB444, 0x7EDA22,
  0x3F6D11, 0xE04C8C, 0x702646, 0x381323, 0xE3F395, 0x8E03CE, 0x4701E7, 0xDC7AF7,
  0x91C77F, 0xB719BB, 0xA476D9, 0xADC168, 0x56E0B4, 0x2B705A, 0x15B82D, 0xF52612,
  0x7A9309, 0xC2B380, 0x6159C0, 0x30ACE0, 0x185670, 0x0C2B38, 0x06159C, 0x030ACE,
  0x018567, 0xFF38B7, 0x80665F, 0xBFC92B, 0xA01E91, 0xAFF54C, 0x57FAA6, 0x2BFD53,
  0xEA04AD, 0x8AF852, 0x457C29, 0xDD4410, 0x6EA208, 0x375104, 0x1BA882, 0x0DD441,
  0xF91024, 0x7C8812, 0x3E4409, 0xE0D800, 0x706C00, 0x383600, 0x1C1B00, 0x0E0D80,
  0x0706C0, 0x038360, 0x01C1B0, 0x00E0D8, 0x00706C, 0x003836, 0x001C1B, 0xFFF409,
  0x800000, 0x400000, 0x200000, 0x100000, 0x080000, 0x040000, 0x020000, 0x010000,
  0x008000, 0x004000, 0x002000, 0x001000, 0x000800, 0x000400, 0x000200, 0x000100,
  0x000080, 0x000040, 0x000020, 0x000010, 0x000008, 0x000004, 0x000002, 0x000001 };

// for short packets: is the second half of the table for the long packets
const uint32_t *ModeS_ShortSyndrome = ModeS_LongSyndrome+ADSB_PacketBits/2;

// bbSSSSSS: bb = corrupted bit, SSSSSS = PI Syndrome sorted in accending order of SSSSSS for a quick search
static const uint32_t ModeS_LongSyndromeSorted[ADSB_PacketBits] =
{ 0x0000016F, 0x0000026E, 0x0000046D, 0x0000086C, 0x0000106B, 0x0000206A, 0x00004069, 0x00008068,
  0x00010067, 0x00020066, 0x00040065, 0x00080064, 0x00100063, 0x001C1B56, 0x00200062, 0x00383655,
  0x00400061, 0x00706C54, 0x00800060, 0x00E0D853, 0x0100005F, 0x01856738, 0x01C1B052, 0x0200005E,
  0x030ACE37, 0x03836051, 0x0400005D, 0x049C811D, 0x06159C36, 0x0706C050, 0x0800005C, 0x0939021C,
  0x0B0E2F0A, 0x0C2B3835, 0x0DD44147, 0x0E0D804F, 0x1000005B, 0x1272041B, 0x15B82D2E, 0x161C5E09,
  0x18567034, 0x1BA88246, 0x1C1B004E, 0x1C9AF501, 0x2000005A, 0x24E4081A, 0x2B705A2D, 0x2BFD533F,
  0x2C38BC08, 0x30ACE033, 0x34170511, 0x37510445, 0x38132323, 0x3836004D, 0x3935EA00, 0x3E44094A,
  0x3F6D1120, 0x40000059, 0x457C2942, 0x4701E726, 0x49C81019, 0x4E5C9B16, 0x56E0B42C, 0x57FAA63E,
  0x58717807, 0x5F4C210E, 0x6159C032, 0x682E0A10, 0x6EA20844, 0x70264622, 0x706C004C, 0x72F8C313,
  0x78DBBF03, 0x7A930930, 0x7C881249, 0x7EDA221F, 0x80000058, 0x80665F3A, 0x82C48D0C, 0x8AF85241,
  0x8E03CE25, 0x91C77F28, 0x93902018, 0x9CB93615, 0x9E31E905, 0xA01E913C, 0xA476D92A, 0xADC1682B,
  0xAFF54C3D, 0xB0E2F006, 0xB719BB29, 0xBE98420D, 0xBFC92B3B, 0xC2B38031, 0xC397DB04, 0xC6866514,
  0xD05C140F, 0xD8D44917, 0xDC7AF727, 0xDD441043, 0xE04C8C21, 0xE0D8004B, 0xE3F39524, 0xE5F18612,
  0xEA04AD40, 0xF1B77E02, 0xF526122F, 0xF9102448, 0xFA7D130B, 0xFDB4441E, 0xFF38B739, 0xFFF40957 } ;

/* older version, different packing
{ 0x6F000001, 0x6E000002, 0x6D000004, 0x6C000008, 0x6B000010, 0x6A000020, 0x69000040, 0x68000080,
  0x67000100, 0x66000200, 0x65000400, 0x64000800, 0x63001000, 0x56001C1B, 0x62002000, 0x55003836,
  0x61004000, 0x5400706C, 0x60008000, 0x5300E0D8, 0x5F010000, 0x38018567, 0x5201C1B0, 0x5E020000,
  0x37030ACE, 0x51038360, 0x5D040000, 0x1D049C81, 0x3606159C, 0x500706C0, 0x5C080000, 0x1C093902,
  0x0A0B0E2F, 0x350C2B38, 0x470DD441, 0x4F0E0D80, 0x5B100000, 0x1B127204, 0x2E15B82D, 0x09161C5E,
  0x34185670, 0x461BA882, 0x4E1C1B00, 0x011C9AF5, 0x5A200000, 0x1A24E408, 0x2D2B705A, 0x3F2BFD53,
  0x082C38BC, 0x3330ACE0, 0x11341705, 0x45375104, 0x23381323, 0x4D383600, 0x003935EA, 0x4A3E4409,
  0x203F6D11, 0x59400000, 0x42457C29, 0x264701E7, 0x1949C810, 0x164E5C9B, 0x2C56E0B4, 0x3E57FAA6,
  0x07587178, 0x0E5F4C21, 0x326159C0, 0x10682E0A, 0x446EA208, 0x22702646, 0x4C706C00, 0x1372F8C3,
  0x0378DBBF, 0x307A9309, 0x497C8812, 0x1F7EDA22, 0x58800000, 0x3A80665F, 0x0C82C48D, 0x418AF852,
  0x258E03CE, 0x2891C77F, 0x18939020, 0x159CB936, 0x059E31E9, 0x3CA01E91, 0x2AA476D9, 0x2BADC168,
  0x3DAFF54C, 0x06B0E2F0, 0x29B719BB, 0x0DBE9842, 0x3BBFC92B, 0x31C2B380, 0x04C397DB, 0x14C68665,
  0x0FD05C14, 0x17D8D449, 0x27DC7AF7, 0x43DD4410, 0x21E04C8C, 0x4BE0D800, 0x24E3F395, 0x12E5F186,
  0x40EA04AD, 0x02F1B77E, 0x2FF52612, 0x48F91024, 0x0BFA7D13, 0x1EFDB444, 0x39FF38B7, 0x57FFF409 } ;
*/

// same as above for short 56-bit packets
static const uint32_t ModeS_ShortSyndromeSorted[ADSB_PacketBits/2] =
{ 0x00000137, 0x00000236, 0x00000435, 0x00000834, 0x00001033, 0x00002032, 0x00004031, 0x00008030,
  0x0001002F, 0x0002002E, 0x0004002D, 0x0008002C, 0x0010002B, 0x001C1B1E, 0x0020002A, 0x0038361D,
  0x00400029, 0x00706C1C, 0x00800028, 0x00E0D81B, 0x01000027, 0x01856700, 0x01C1B01A, 0x02000026,
  0x03836019, 0x04000025, 0x0706C018, 0x08000024, 0x0DD4410F, 0x0E0D8017, 0x10000023, 0x1BA8820E,
  0x1C1B0016, 0x20000022, 0x2BFD5307, 0x3751040D, 0x38360015, 0x3E440912, 0x40000021, 0x457C290A,
  0x57FAA606, 0x6EA2080C, 0x706C0014, 0x7C881211, 0x80000020, 0x80665F02, 0x8AF85209, 0xA01E9104,
  0xAFF54C05, 0xBFC92B03, 0xDD44100B, 0xE0D80013, 0xEA04AD08, 0xF9102410, 0xFF38B701, 0xFFF4091F } ;

/*
{ 0x37000001, 0x36000002, 0x35000004, 0x34000008, 0x33000010, 0x32000020, 0x31000040, 0x30000080,
  0x2F000100, 0x2E000200, 0x2D000400, 0x2C000800, 0x2B001000, 0x1E001C1B, 0x2A002000, 0x1D003836,
  0x29004000, 0x1C00706C, 0x28008000, 0x1B00E0D8, 0x27010000, 0x00018567, 0x1A01C1B0, 0x26020000,
  0x19038360, 0x25040000, 0x180706C0, 0x24080000, 0x0F0DD441, 0x170E0D80, 0x23100000, 0x0E1BA882,
  0x161C1B00, 0x22200000, 0x072BFD53, 0x0D375104, 0x15383600, 0x123E4409, 0x21400000, 0x0A457C29,
  0x0657FAA6, 0x0C6EA208, 0x14706C00, 0x117C8812, 0x20800000, 0x0280665F, 0x098AF852, 0x04A01E91,
  0x05AFF54C, 0x03BFC92B, 0x0BDD4410, 0x13E0D800, 0x08EA04AD, 0x10F91024, 0x01FF38B7, 0x1FFFF409 } ;
*/

uint8_t ADSB_FindLongSyndrome(uint32_t Syndr)
{ uint16_t Bot=0;
  uint16_t Top=ADSB_PacketBits;
  uint32_t MidSyndr=0;
  for( ; ; )
  { uint16_t Mid=(Bot+Top)>>1;
    MidSyndr = ModeS_LongSyndromeSorted[Mid]>>8;
    if(Syndr==MidSyndr) return (uint8_t)ModeS_LongSyndromeSorted[Mid];
    if(Mid==Bot) break;
    if(Syndr< MidSyndr) Top=Mid;
                   else Bot=Mid; }
  return 0xFF; }

/* older version: different packing
uint8_t ADSB_FindSyndrome(uint32_t Synd)               // call with the PI syndrome (thus when parity returns non-zero)
{ uint8_t Bot=0;
  uint8_t Top=ADSB_PacketBits;
  for( ; ; )
  { uint8_t Mid=(Bot+Top)>>1; if(Mid==Bot) break;     // quick search for the single-bit PI Syndrome
    uint32_t MidSynd = ModeS_LongSyndromeSorted[Mid]&0xFFFFFF;
    if(Synd==MidSynd) return ModeS_LongSyndromeSorted[Mid]>>24;
    if(Synd<MidSynd) Top=Mid;
                else Bot=Mid;
  }
  if(Synd==(ModeS_LongSyndromeSorted[Bot]&0xFFFFFF)) return ModeS_LongSyndromeSorted[Bot]>>24; // return the most likely corrupted bit
  return 0xFF; }                                                                    // if Syndrome not found: return 0xFF
*/

uint32_t ADSB_checkPI(const uint8_t *Packet)
{ uint32_t PI=0;
  uint8_t Mask=0x00;
  uint8_t ByteIdx=0;
  uint8_t Byte=0;
  for(int Bit=0; Bit<ADSB_PacketBits; Bit++)
  { if(Mask==0) { Mask=0x80; Byte=Packet[ByteIdx]; }
    if(Byte&Mask) PI^=ModeS_LongSyndrome[Bit];
    Mask>>=1; if(Mask==0) ByteIdx++; }
  return PI; }

/*
int ADSB_CorrectPacket(uint8_t *Packet, const uint8_t *LowConfid)                   // for DF17/18/19 packets
{ uint8_t DF = Packet[0]>>3;
  // uint32_t PI = ADSB_Packet::checkPI(Packet, ADSB_PacketBytes);
  uint32_t PI = ADSB_checkPI(Packet);
  if(PI==0 && (DF>=17 && DF<=19)) return 0;                                         // if PI good and DF17/18/19 then done

  uint8_t ErrBit = ADSB_FindSyndrome(PI);                                           // search single bit syndrome
  bool CorrOK=ErrBit<ADSB_PacketBits;                                               // found the flipped bit ?
  if(CorrOK)                                                                        // if found
  { uint8_t CorrIdx = ErrBit>>3;                                                    // which byte to correct
    uint8_t CorrBit = (ErrBit&7)^7;                                                 // which bit to correct
    uint8_t CorrMask = 1<<CorrBit;                                                  // correction mask
    uint8_t DF=Packet[0];
    if(ErrBit<5) DF ^= CorrMask;                                                    // if DF field would be corrected
    DF>>=3;
    if(DF<17 || DF>19) CorrOK=0;                                                    // DF must be 17,18 or 19
    if(CorrOK) { Packet[CorrIdx]^=CorrMask; return 1; }                             // if DF fine then correct and return 1 corrected bit
  }
  if(LowConfid==0) return -1;                                                       // if no bit confidence not supplied then give up

  static uint8_t LowConfidBit[ADSB_PacketBits];                                     // list of low-confidence bits
  int LowConfidBits=0;                                                              // number of low-confidence bits
  uint8_t Mask=0x00;
  uint8_t ByteIdx=0;
  uint8_t Confid=0;
  for(int Bit=0; Bit<ADSB_PacketBits; Bit++)                                        // loop over bits in LowConfid
  { if(Mask==0) { Mask=0x80; Confid=LowConfid[ByteIdx]; }
    if(Confid&Mask)                                                                 // when bit is set = low confidence
    { LowConfidBit[LowConfidBits++]=Bit;                                            // add it to the list (for later)
      uint32_t Syndr = PI ^ ModeS_LongSyndrome[Bit];                                     // PI syndrome if we flipped this bit
      ErrBit = ADSB_FindSyndrome(Syndr);                                            // search for single bit syndrome
      CorrOK = ErrBit<ADSB_PacketBits;                                              // found ?
      if(CorrOK)                                                                    // if found
      { uint8_t CorrIdx = ErrBit>>3;
        uint8_t CorrBit = (ErrBit&7)^7;
        uint8_t CorrMask = 1<<CorrBit;
        uint8_t DF=Packet[0];
        if(ErrBit<5) DF^=CorrMask;
        if(   Bit<5) DF^=    Mask;
        DF>>=3;
        if(DF<17 || DF>19) CorrOK=0;
        if(CorrOK)
        { Packet[CorrIdx]^=CorrMask;
          Packet[ByteIdx]^=Mask;
          return 2; }
      }
    }
    Mask>>=1; if(Mask==0) ByteIdx++; }
  if(LowConfidBits<2) return -1;

  for(int BitIdx1=0; BitIdx1<(LowConfidBits-1); BitIdx1++)
  { uint8_t Bit1 = LowConfidBit[BitIdx1];
    uint32_t Syndr1 = PI ^ ModeS_LongSyndrome[Bit1];
    for(int BitIdx2=BitIdx1+1; BitIdx2<LowConfidBits; BitIdx2++)
    { uint8_t Bit2 = LowConfidBit[BitIdx2];
      uint32_t Syndr2 = Syndr1 ^ ModeS_LongSyndrome[Bit2];
      ErrBit = ADSB_FindSyndrome(Syndr2);                                           // search for single bit syndrome
      CorrOK = ErrBit<ADSB_PacketBits;                                              // found ?
      if(CorrOK)                                                                    // if found
      { uint8_t CorrIdx = ErrBit>>3;
        uint8_t CorrBit = (ErrBit&7)^7;
        uint8_t CorrMask = 1<<CorrBit;
        uint8_t ByteIdx1 = Bit1>>3;
        uint8_t    Mask1 = 1<<((Bit1&7)^7);
        uint8_t ByteIdx2 = Bit2>>3;
        uint8_t    Mask2 = 1<<((Bit2&7)^7);
        uint8_t DF=Packet[0];
        if(ErrBit <5) DF^=CorrMask;
        if(   Bit1<5) DF^=    Mask1;
        if(   Bit2<5) DF^=    Mask2;
        DF>>=3;
        if(DF<17 || DF>19) CorrOK=0;
        if(CorrOK)
        { Packet[CorrIdx]^=CorrMask;
          Packet[ByteIdx1]^=Mask1;
          Packet[ByteIdx2]^=Mask2;
          return 3; }
      }
    }
  }
  if(LowConfidBits<3) return -1;

  for(int BitIdx1=0; BitIdx1<(LowConfidBits-2); BitIdx1++)
  { uint8_t Bit1 = LowConfidBit[BitIdx1];
    uint32_t Syndr1 = PI ^ ModeS_LongSyndrome[Bit1];
    for(int BitIdx2=BitIdx1+1; BitIdx2<(LowConfidBits-1); BitIdx2++)
    { uint8_t Bit2 = LowConfidBit[BitIdx2];
      uint32_t Syndr2 = Syndr1 ^ ModeS_LongSyndrome[Bit2];
      for(int BitIdx3=BitIdx2+1; BitIdx3<LowConfidBits; BitIdx3++)
      { uint8_t Bit3 = LowConfidBit[BitIdx3];
        uint32_t Syndr3 = Syndr2 ^ ModeS_LongSyndrome[Bit3];
        ErrBit = ADSB_FindSyndrome(Syndr3);                                           // search for single bit syndrome
        CorrOK = ErrBit<ADSB_PacketBits;                                              // found ?
        if(CorrOK)                                                                    // if found
        { uint8_t CorrIdx = ErrBit>>3;
          uint8_t CorrBit = (ErrBit&7)^7;
          uint8_t CorrMask = 1<<CorrBit;
          uint8_t ByteIdx1 = Bit1>>3;
          uint8_t    Mask1 = 1<<((Bit1&7)^7);
          uint8_t ByteIdx2 = Bit2>>3;
          uint8_t    Mask2 = 1<<((Bit2&7)^7);
          uint8_t ByteIdx3 = Bit3>>3;
          uint8_t    Mask3 = 1<<((Bit3&7)^7);
          uint8_t DF=Packet[0];
          if(ErrBit <5) DF^=CorrMask;
          if(   Bit1<5) DF^=    Mask1;
          if(   Bit2<5) DF^=    Mask2;
          if(   Bit3<5) DF^=    Mask3;
          DF>>=3;
          if(DF<17 || DF>19) CorrOK=0;
          if(CorrOK)
          { Packet[CorrIdx]^=CorrMask;
            Packet[ByteIdx1]^=Mask1;
            Packet[ByteIdx2]^=Mask2;
            Packet[ByteIdx3]^=Mask3;
            return 4; }
        }
      }
    }
  }

  return -1; }

*/
