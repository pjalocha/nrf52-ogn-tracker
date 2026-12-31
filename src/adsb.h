#pragma once

#ifdef ARDUINO  // Arduino defines PI as a macro thus it gets replaced everywhere
#undef PI
#endif

#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include <map>

#include "format.h"
#include "intmath.h"
#include "bitcount.h"
#include "manchester.h"

extern const uint32_t  ModeS_LongSyndrome[8*14];
extern const uint32_t *ModeS_ShortSyndrome;
uint8_t ADSB_FindLongSyndrome(uint32_t Synd);

// =========================================================================================================

class ADSB_Packet
{ public:
   static const uint8_t DataBytes =          14;       // some packets are 7 bytes long, we don't treat them yet
   static const uint8_t DataBits  = DataBytes*8;
   // static const uint32_t Poly     = 0xFFFA0480;     // polynomial for PI calculation: in fact: 0x1FFF40900

   static const uint16_t Preamble = 0xA140;            // 1010 0001 0100 0000 preamble for ADS-B PPM modulation
   static const uint8_t  PreambleChips = 16;           // number of chips in the preamble: chip = 0.5usec

   union
   { uint8_t Data[DataBytes];
     struct
     { uint8_t   DF   ;                                // Downlink Format and CA/CF/AF
       uint8_t   AA[3];                                // Aircraft Address: ICAO or other
       uint8_t   ME[7];                                // MEssage: 7 bytes
       uint8_t   PI[3];                                // Parity Integrity
/*
        int8_t   RSSI;                                 // [dBm]
       union
       { uint8_t   Flags;
         struct
         { uint8_t CorrErr :3;                         // number of corrected bits
           uint8_t SNR     :5; } __attribute__((packed)) ; // [dB]
       } ;
*/
     } __attribute__((packed)) ;
   } ;

  public:
   void clear(void)                                    // clear the whole packet
   { for(uint8_t Idx=0; Idx<DataBytes; Idx++) Data[Idx]=0; }

   void clearME(void)                                  // clear the message part
   { for(uint8_t Idx=0; Idx<7; Idx++) ME[Idx]=0; }

   void clrMEbit(uint8_t Bit) { uint8_t Idx=Bit>>3; Bit&=7; uint8_t Mask=0x80>>Bit; ME[Idx]&=(~Mask); }
   void setMEbit(uint8_t Bit) { uint8_t Idx=Bit>>3; Bit&=7; uint8_t Mask=0x80>>Bit; ME[Idx]|=  Mask ; }

   uint8_t getBit(uint8_t Idx) const                   // get given bit (for creating the PPM signal)
   { uint8_t ByteIdx = Idx>>3; Idx&=7; return (Data[ByteIdx]>>(Idx^7))&1; }

   void flipBit(uint8_t Bit)                           // flip a single bit of the packet, for error correction
   { uint8_t Idx=Bit>>3; Bit=(Bit&7)^7;                // bits are counted MSB first
     uint8_t Mask = 1<<Bit;
     Data[Idx]^=Mask; }

   void HexDump(void) const                            // dump the packet in hex
   { printf("ADSB_Packet:");
     uint8_t Bytes = DF&0x80 ? DataBytes:DataBytes/2;  // short or long packet ?
     for(uint8_t Idx=0; Idx<Bytes; Idx++)
     { printf(" %02X", Data[Idx]); }
     printf("\n"); }

   uint8_t WriteAVR(char *Msg) const
   { uint8_t Len=0;
     Msg[Len++]='*';
     uint8_t Bytes = DF&0x80 ? DataBytes:DataBytes/2;
     for(uint8_t Idx=0; Idx<Bytes; Idx++)                         // 7 or 14 bytes, each two hex digit
       Len+=Format_Hex(Msg+Len, Data[Idx]);
     Msg[Len++]=';'; Msg[Len]=0; return Len; }

   uint8_t WriteAVR(char *Msg, double Time) const
   { uint32_t Sec = floor(Time);
     uint32_t nSec = (uint32_t)floor(1e9*(Time-Sec)+0.5);
     return WriteAVR(Msg, Sec, nSec); }

   uint8_t WriteAVR(char *Msg, uint32_t Time, uint32_t nsTime=0) const
   { uint8_t Len=0;
     Time%=86400;                                                 // remove the day number thus only leave HHMMSS
     uint64_t TimeStamp=Time; TimeStamp<<=30; TimeStamp|=nsTime;  // upper 18bits = HHMMSS, lower 30bits = nsTime
     uint8_t Bytes = DF&0x80 ? DataBytes:DataBytes/2;
     Msg[Len++]='@';
     Len+=Format_Hex(Msg+Len, TimeStamp, 12);                     // 48bits = 12 hex digits
     for(uint8_t Idx=0; Idx<Bytes; Idx++)                         // 7 or 14 bytes, each two hex digit
       Len+=Format_Hex(Msg+Len, Data[Idx]);
     Msg[Len++]=';'; Msg[Len]=0; return Len; }

   int8_t ReadHex(const char *Inp)                                // read from ASCII string: 14 hex bytes
   { uint8_t Len=0;
     for( ; Len<DataBytes; )
     { int8_t Upp=Read_Hex1(*Inp++); if(Upp<0) break;
       int8_t Low=Read_Hex1(*Inp++); if(Low<0) break;
       Data[Len++] = (Upp<<4) | Low; }
     return 2*Len; }

   int8_t ReadAVR(const char *AVR)
   { if(AVR[0]=='*')
     { int8_t Len=ReadHex(AVR+1); if(Len<=0) return Len;
       if(AVR[Len+1]!=';') return -2;
            if(Len==14) { Data[0]&=0x7F; return Len+2; }
       else if(Len==28) { Data[0]|=0x80; return Len+2; }
       return -2; }
     if(AVR[0]=='@')
     { int8_t Len=ReadHex(AVR+13); if(Len<=0) return Len;
       if(AVR[Len+13]!=';') return -2;
            if(Len==14) { Data[0]&=0x7F; return Len+14; }
       else if(Len==28) { Data[0]|=0x80; return Len+14; }
       return -2; }
     return -2; }

   uint8_t WriteBytePPM(uint8_t *Out) const           // produce bit stream for PPM modulation a transmitter
   { Out[0] = (uint8_t)(Preamble>>8);
     Out[1] = (uint8_t) Preamble;
     uint8_t Len=2;
     uint8_t Bytes = DF&0x80 ? DataBytes:DataBytes/2;
     for(uint8_t Idx=0; Idx<Bytes; Idx++)
     { uint8_t Byte = Data[Idx];
       Out[Len++] = ~ManchesterEncode[Byte>>4];
       Out[Len++] = ~ManchesterEncode[Byte&0x0F]; }
     return Len; }

   template <class OutType, class AmplType>           // produce a single pulse on the envelope
    void EncodePulse(OutType *Out, const AmplType *Shape, int ShapeLen, AmplType Ampl=1)
   { for(int Idx=0; Idx<ShapeLen; Idx++)
     { Out[Idx] += Ampl*Shape[Idx]; }
   }

   template <class OutType, class AmplType>           // produce the PPM modulation, including the preamble
    int EncodePPM(OutType *Out, int ChipLen, const AmplType *Shape, int ShapeLen, AmplType Ampl=1)
   { uint16_t Word = Preamble;
     for( uint8_t Idx=0; Idx<PreambleChips; Idx++)
     { if(Word&0x8000) EncodePulse(Out, Shape, ShapeLen, Ampl);
       Out += ChipLen; Word<<=1; }
     uint8_t Byte=0;
     for(uint8_t Bit=0; Bit<DataBits; Bit++)
     { if((Bit&7)==0) Byte=Data[Bit>>3];
       if(Byte&0x80) EncodePulse(Out        , Shape, ShapeLen, Ampl);
                else EncodePulse(Out+ChipLen, Shape, ShapeLen, Ampl);
       Out += 2*ChipLen; Byte<<=1; }
     return (PreambleChips+2*DataBits)*ChipLen+(ShapeLen-ChipLen); }  // return the total number of samples written to output

   template <class OutType>                           // produce the PPM modulation, including the preamble
    uint8_t EncodePPM(OutType *Out, OutType Ampl)
   { uint8_t Idx=0;
     uint16_t Word = Preamble;
     for(   ; Idx<PreambleChips; Idx++)
     { Out[Idx] = Word&0x8000 ? Ampl:0;
       Word<<=1; }
     uint8_t Byte=0;
     for(uint8_t Bit=0; Bit<DataBits; Bit++)
     { if((Bit&7)==0) Byte=Data[Bit>>3];
       uint8_t Level = Byte>>7;
       Out[Idx+ Level   ] = Ampl;
       Out[Idx+(Level^1)] =    0;
       Idx+=2; Byte<<=1; }
     return Idx; }

   static uint32_t Pack4bytes(const uint8_t *Byte) { return ((uint32_t)(Byte[0])<<24) | ((uint32_t)(Byte[1])<<16) | ((uint16_t)(Byte[2])<<8) | Byte[3]; }
   static uint32_t Pack3bytes(const uint8_t *Byte) { return ((uint32_t)(Byte[0])<<16) | ((uint16_t)(Byte[1])<<8) | Byte[2]; }
   static void     Unpack3bytes(uint8_t *Byte, uint32_t Packed) { Byte[0]=Packed>>16; Byte[1]=Packed>>8; Byte[2]=Packed; }

   void Clear(void) { for(uint8_t Idx=0; Idx<DataBytes; Idx++) Data[Idx]=0; }

   uint32_t getHead(void) const { return Pack4bytes(Data); } // the first 4 bytes of the packet: DF+AA

   void     setDF  (uint8_t newDF) { DF = (DF&0x07) | (newDF<<3); }
   uint8_t  getDF  (void) const { return DF>>3; }      // Downlink Format:
                                                       // 00 = (short) ACAS
                                                       // 04 = (short) surv. altitude
                                                       // 05 = (short) surv. identity
                                                       // 16 = long ACAS
                                                       // 17 = from mode-S transpoder  (ADS-B)
                                                       // 18 = from non-transponder    (TIS-B)
                                                       // 19 = military
                                                       // 20 = EHS Altitude Code
                                                       // 21 = EHS Identity
                                                       // 22 = military
                                                       // 24 = ELM = Extended Length Message
   void     setCA(uint8_t newCA) { DF = (DF&0xF8) | (newCA&0x07); }
   uint8_t  getCA   (void) const { return DF&7;  }      // responder CApability for DF=17 (mode-S)
   uint8_t  getCF   (void) const { return DF&7;  }      // Code Format for DF=18 (non mode-S)
   uint8_t  getAF   (void) const { return DF&7;  }      // for DF=19 (military) only AF=0 is the normal ME

   void     setAA(uint32_t newAA) { Unpack3bytes(AA, newAA); } // set ICAO address
   uint32_t getAA(void) const { return Pack3bytes(AA); }       // get ICAO address
   uint8_t  isICAO(void) const                                 // is the address ICAO or other ?
   { if(getDF()!=18) return 1;
     uint8_t CF=getCF(); if((CF==1)||(CF==5)) return 0;
     return 1; }
   bool isADSB(void) const { uint8_t DF=getDF(); return DF==17 || DF==18; }

   void     setTC  (uint8_t newTC) { ME[0] = (ME[0]&0x07) | (newTC<<3); }
   uint8_t  getTC  (void) const { return ME[0]>>3; }   // Type Code: on top od the MEssage
                                                       //  0     = no airborne position, only baro alitude
                                                       //  1.. 4 = ident.
                                                       //  5.. 8 = surface position,
                                                       //  9..18 = airborne position (Baro altitude)
                                                       // 19     = velocities
                                                       // 20..22 = airborne position (GNSS HAE)
                                                       // 23     = test message
                                                       // 24     = surface system status
                                                       // 25     =
                                                       // 26     =
                                                       // 27     =
                                                       // 28     = aircraft status & emergency
                                                       // 29     = target state & status
                                                       // 30     =
                                                       // 31     = aircraft operational status
   uint8_t  getST  (void) const { return ME[0]&7;  }   // Sub-Type Code: after the Type Code
   void     setST(uint8_t ST)   { ME[0] = (ME[0]&0xF8) | (ST&0x07); }

   // uint8_t DF=getDF(); if( (DF!=17) && (DF!=18) ) return 0;
   // uint8_t DF=getDF(); if( (DF!=17) && (DF!=18) ) return 0;

   // Aircraft Status & Emergency: TC=28
   bool  isAcftStatus(void) const        { return getTC()==28; }                                           //
   void setAcftStatus(uint8_t ST=1)      { clearME(); ME[0] = (28<<3) | ST; }                              // set packet type to Status & Emergency

   void     setAcftStatus_State(uint8_t State)  { ME[1] = (ME[1]&0x1F) | (State<<5); }                            // Emergency state: 3 bits
   uint8_t  getAcftStatus_State(void) const     { return ME[1]>>5; }
   void     setAcftStatus_CodeA(uint16_t Code)  { ME[1] = (Code>>8) | (ME[1]&0xE0); ME[2] = Code; }               // Mode-A code, 13 bits, including X bit
   uint16_t getAcftStatus_CodeA(void) const     { uint16_t Code=ME[1]&0x1F; Code<<=8; Code|=ME[2]; return Code; }

   void setAcftStatus_Press (uint16_t Pressure) { Pressure-=800; ME[3]=Pressure; }                                // [hPa]
   void setAcftStatus_Temp  (int8_t   Temp)     { Temp+=50; ME[4] = (ME[4]&0x01) | (Temp<<1); }                   // [degC]
   void setAcftStatus_Hum   (uint8_t  Hum)      { ME[5] = (ME[5]&0x03) | (Hum<<2);                                // [%]
                                                  ME[4] = (ME[4]&0xFE) | (Hum>>6); }
   void setAcftStatus_Fix   (uint8_t  Fix)      { ME[5] = (ME[5]&0xFC) |  Fix; }                                  // [0..3]
   void setAcftStatus_NumSat(uint8_t  NumSat)   { if(NumSat>15) NumSat=15; ME[6] = (ME[6]&0x0F) | (NumSat<<4); }  // [1..15]
   void setAcftStatus_DOP   (uint8_t  DOP)      { if(DOP   >15) DOP   =15; ME[6] = (ME[6]&0xF0) |  DOP;        }  // [0.25]

   void setAcftStatus_CodeAhex(uint16_t Hex)
   { const uint16_t Mask[13] = { 0x0040, 0x4000, 0x0020, 0x2000, 0x0010, 0x1000, 0x0000, 0x0400, 0x0004, 0x0200, 0x0002, 0x0100, 0x0001 } ;
     uint16_t Code=0;
     for( uint8_t Bit=0; Bit<13; Bit++)
     { Code<<=1; if(Hex&Mask[Bit]) Code|=1; }
     setAcftStatus_CodeA(Code); }
/*
   void setStatState(uint8_t State)      { ME[1] = (ME[1]&0x1F) | (State<<5); }                            // Emergency state: 3 bits
   uint8_t getStatState(void) const      { return ME[1]>>5; }
   void setStatCodeA(uint16_t Code)      { ME[1] = (Code>>8) | (ME[1]&0xE0); ME[2] = Code; }               // Mode-A code, 13 bits, including X bit
   uint16_t getStatCodeA(void) const     { uint16_t Code=ME[1]&0x1F; Code<<=8; Code|=ME[2]; return Code; }

   void setStatPress (uint16_t Pressure) { Pressure-=800; ME[3]=Pressure; }                                // [hPa]
   void setStatTemp  (int8_t   Temp)     { Temp+=50; ME[4] = (ME[4]&0x01) | (Temp<<1); }                   // [degC]
   void setStatHum   (uint8_t  Hum)      { ME[5] = (ME[5]&0x03) | (Hum<<2);                                // [%]
                                           ME[4] = (ME[4]&0xFE) | (Hum>>6); }
   void setStatFix   (uint8_t  Fix)      { ME[5] = (ME[5]&0xFC) |  Fix; }                                  // [0..3]
   void setStatNumSat(uint8_t  NumSat)   { if(NumSat>15) NumSat=15; ME[6] = (ME[6]&0x0F) | (NumSat<<4); }  // [1..15]
   void setStatDOP   (uint8_t  DOP)      { if(DOP   >15) DOP   =15; ME[6] = (ME[6]&0xF0) |  DOP;        }  // [0.25]
*/
   // Target State and Status: TC=29
   void  setTargetState(uint8_t ST) { clearME(); ME[0] = (29<<3) | (ST<<1); } // note: SubType is only 2-bits
   uint8_t  TargetState_getNACp(void)  const { return (ME[5]>>5) | ((ME[4]&0x01)<<3); }
   void     TargetState_setNACp(uint8_t NACp) { ME[5] = (ME[5]&0x1F) | (NACp<<5); ME[4] = (ME[4]&0xFE) | (NACp>>3); }
   uint8_t  TargetState_getSIL(void)  const { return (ME[5]>>2)&0x03; }
   void     TargetState_setSIL(uint8_t SIL) { ME[5] = (ME[5]&0xF3) | (SIL<<2); }

   // Aircraft Operational Status: TC=31
   bool   isOperStatus(void) const { return getTC()==31; }
   uint8_t  OperStat_getVerNum(void)  const { return ME[5]>>5; }
   void     OperStat_setVerNum(uint8_t VerNum) { ME[5] = (ME[5]&0x1F) | VerNum<<5; }
   uint8_t  OperStat_getNACp(void)  const { return ME[5]&0x0F; }                  // 11: <3m, 10: <10m, 9: <30m, 8: <0.05nm, 7: <0.1nm
   void     OperStat_setNACp(uint8_t NACp) { ME[5] = (ME[5]&0xF0) | NACp; }
   uint8_t  OperStat_getNIC(void)  const { return (ME[5]>>4)&0x01; }              // NIC implement / supplement A
   void     OperStat_setNIC(uint8_t NIC) { ME[5] = (ME[5]&0xEF) | (NIC<<4); }
   uint8_t  OperStat_getSIL(void)  const { return (ME[6]>>4)&0x03; }              // Source Integrity Level 1: <=1e-3, 2: <=1e-5, 3: <=1e-7
   void     OperStat_setSIL(uint8_t SIL) { ME[6] = (ME[6]&0xCF) | (SIL<<4); }
   uint8_t  OperStat_getGVA(void)  const { return (ME[6]>>6); }                   // Geometric Vertical Accuracy 1: <=150, 2:<=45, 3: reserved
   void     OperStat_setGVA(uint8_t GVA) { ME[6] = (ME[6]&0x3F) | (GVA<<6); }

   void setOperAirStatus (uint8_t VerNum=2) { clearME(); ME[0] = (31<<3)    ; OperStat_setVerNum(VerNum); }
   void setOperSurfStatus(uint8_t VerNum=2) { clearME(); ME[0] = (31<<3) | 1; OperStat_setVerNum(VerNum); }

   bool   isAcftIdent(void) const { uint8_t TC=getTC(); return (TC>=1) && (TC<=4); } // is Aircraft Identification packet
   uint8_t getAcftCat(void) const { return ((14-getTC())<<4) | getST(); }            // 0x[A-D][0-7] aircraft category
   void    setAcftCat(uint8_t Cat) { setTC(14-(Cat>>4)); setST(Cat&0x07); }

   char PackChar(char ch)
   { if(ch< ' ') return 0;
     if(ch==' ') return 32;
     if(ch< '0') return 0;
     if(ch<='9') return ch+48-'0';
     if(ch< 'A') return 0;
     if(ch<='Z') return ch+ 1-'A';
     return 0; }

   char UnackChar(char ch)
   { if(ch<  1) return 0;
     if(ch<=26) return 'A'+ch-1;
     if(ch< 32) return 0;
     if(ch==32) return ' ';
     if(ch< 48) return 0;
     if(ch< 58) return '0'+ch-48;
     return 0; }

   void getCallSign(char *CallSign) const                                  // extract ASCII callsign
   { static const char *Map = "#ABCDEFGHIJKLMNOPQRSTUVWXYZ#####_###############0123456789######";
     uint32_t Packed = Pack3bytes(ME+1);                                   // pack 3 bytes into 24-bit
     for(uint8_t Idx=4; Idx>0; )                                           // unpack four 6-bit chars
     { CallSign[--Idx]=Map[Packed&0x3F]; Packed>>=6; }
     Packed = Pack3bytes(ME+4);                                            // pack 3 bytes into 24-bit
     for(uint8_t Idx=8; Idx>4; )                                           // unpack four 6-bit chars
     { CallSign[--Idx]=Map[Packed&0x3F]; Packed>>=6; }
     for(uint8_t Idx=8; Idx>0; )
     { Idx--;
       if(CallSign[Idx]=='_') CallSign[Idx]=0;
                        else  break; }
     CallSign[8]=0; }
   void getAcftCall(char *Call) const { getCallSign(Call); }

   void setAcftAddr(uint32_t Addr) { setAA(Addr); }
   void setAcftCall(const char *Call) { setCallSign(Call); }
   void setCallSign(const char *CallSign)
   { uint32_t Packed=0;
     for(uint8_t Idx=0; Idx<4; Idx++)
     { Packed<<=6;
       char ch=(*CallSign);
       if(ch) CallSign++;
       ch=PackChar(ch); if(ch==0) ch=' ';
       Packed|=ch; }
     Unpack3bytes(ME+1, Packed);
     Packed=0;
     for(uint8_t Idx=0; Idx<4; Idx++)
     { Packed<<=6;
       char ch=(*CallSign);
       if(ch) CallSign++;
       ch=PackChar(ch); if(ch==0) ch=' ';
       Packed|=ch; }
     Unpack3bytes(ME+4, Packed); }

   // surface position
   uint8_t  isSurfPos(void)       const { uint8_t TC=getTC(); return (TC>=5) && (TC<=8); }   // TC=5..8
   uint8_t  getSurfMovement(void) const { return ((ME[0]&7)<<4) | (ME[1]>>4); }              // encoded speed
   void     setSurfMovement(uint8_t Move) { ME[0] = (ME[0]&0xF8) | (Move>>4); ME[1] = (ME[1]&0x0F) | (Move<<4); }
   uint8_t encodeSurfSpeed(uint16_t Speed)                   // [0.125kt] encode surface speed
   { if(Speed<   8) return      Speed;                       // <1kt: 0..7, 0.125kt step
     if(Speed<  16) return   8+(Speed-  8)/ 2;            // <2kt: 8..11, 0.25kt stp
     if(Speed< 120) return  12+(Speed- 16)/ 4;            // <15kt: 12..37, 0.5kt step
     if(Speed< 560) return  38+(Speed-120)/ 8;            // <70kt: 38..92, 1kt step
     if(Speed< 800) return  93+(Speed-560)/16;            // <100kt: 93..107, 2kt steps
     if(Speed<1400) return 108+(Speed-800)/40;            // <175kt: 108..122, 5kt steps
                    return 123; }
   uint16_t decodeSurfSpeed(uint16_t Move) const
   { if(Move<  8) return       Move           ;
     if(Move< 12) return    8+(Move-  8)* 2+ 1;
     if(Move< 38) return   16+(Move- 12)* 4+ 2;
     if(Move< 93) return  120+(Move- 38)* 8+ 4;
     if(Move<108) return  560+(Move- 93)*16+ 8;
     if(Move<123) return  800+(Move-108)*40+20;
                  return 1400; }
   void     setSurfSpeed(uint16_t Speed) { setSurfMovement(encodeSurfSpeed(Speed)+1); }      // [0.125kt] encode the speed
   void     clrSurfSpeed(void)          { setSurfMovement(0); }                              // set "invalid" surface speed
   uint16_t getSurfSpeed(void)    const { uint8_t Move=getSurfMovement(); return Move?decodeSurfSpeed(Move-1):0; }
   uint8_t  getSurfHeading(void)  const { return (ME[1]<<4) | ME[2]>>4; }                    // heading, highest bit is validity
   void     clrSurfHeading(void)        { ME[1]&=0xF0; ME[2]&=0x0F; }                        // set heading as invalid
   void     setSurfHeading(uint8_t Heading) { ME[1] = (ME[1]&0xF0) | 0x08 | (Heading>>4);
                                              ME[2] = (ME[2]&0x0F) | (Heading<<4); }         // [360/128deg]

   // airborne position
   uint8_t  isAirNoPos(void)  const { uint8_t TC=getTC(); return TC==0; }               // is no-airborne-position, but possibly presure altitude
   uint8_t  isAirPosPress(void) const { uint8_t TC=getTC(); return TC>=9 && TC<=18; }   // is airborne position with pressure altitude ?
   uint8_t  isAirPosHAE(void) const { uint8_t TC=getTC(); return TC>=20 && TC<=22; }    // is airborne position with GPS (HAE) altitude ?
   uint8_t  isAirPos(void)    const { return isAirPosPress() || isAirPosHAE(); }        // is airborne position: any of the above ?
   uint8_t  getSS(void)       const { return (ME[0]>>1)&3; }               // Surveillance Status: 1=Emergency, 2=Temporary alert, 3=Special Position Identification
     void   setSS(uint8_t SS)       { ME[0] = (ME[0]&0xF9) | ((SS&0x03)<<1); }

   uint8_t  getNICsb(void)    const { return  ME[0] &0x01; }               // Navigation Integrity Category supplement-B
     void   setNICsb(void)          {         ME[0]|=0x01; }
     void   clrNICsb(void)          {         ME[0]&=0xFE; }

    uint8_t hasAirAlt(void)   const { if(ME[2]>>4) return 1; return ME[1]!=0; } // is altitude valid ?
   int32_t  getAirAlt(void)   const                                        // [feet] pressure (or HAE ?) altitude
   { uint16_t AltCode = ((uint16_t)ME[1]<<4) | (ME[2]>>4);
     if(AltCode&0x10)                                                      // Q=1 means linear 25ft encoding
     { int32_t Altitude = ((AltCode&0xFE0)>>1) | (AltCode&0x00F);          // Q bit needs to be removed
       return Altitude*25-1000; }                                          // [feet] 25-feet encoding
     AltCode = ((AltCode&0xFC0)<<1) | (AltCode&0x03F);                     // inject M/=0
     return GillhamToAltitude(ACtoGillham(AltCode)); }                     // [feet] if 100 feet encoding
    void    encodeAirAlt(int32_t Alt)
   { uint8_t Q=0;                                                          // Q = code altitude in 100 or 25 feet steps
     if(Alt>=50175)
     { Alt=(Alt+50)/100; if(Alt>2047) Alt=2047; }
     else
     { if(Alt<(-1000)) Alt=(-1000);
       Alt=(Alt+1000+12)/25;
       Q=1; }
     ME[2] =  (Alt<<4)     | (ME[2]&0x0F);                                 // pack 4 lower bits into ME[2] upper half
     ME[1] = ((Alt>>4)<<1) | Q; }                                          // pack upper bits and Q into ME[1]

   static uint16_t GrayToBinary(uint16_t num)
   { uint16_t temp;
     temp = num ^ (num>>8);
     temp ^= (temp>>4);
     temp ^= (temp>>2);
     temp ^= (temp>>1);
     return temp; }

// http://www.ccsinfo.com/forum/viewtopic.php?p=140960#140960
   static int32_t GillhamToAltitude( uint16_t DABC )
// Data must be in following order (MSB to LSB)
// D1 D2 D4 A1 A2 A4 B1 B2 B4 C1 C2 C4
   {
   // Convert Gillham value using gray code to binary conversion algorithm.
   // Get rid of Hundreds (lower 3 bits).
   uint16_t FiveHundreds = DABC >> 3;

   // Strip off Five Hundreds leaving lower 3 bits.
   uint16_t OneHundreds = DABC & 0x07;

   FiveHundreds = GrayToBinary(FiveHundreds);
   OneHundreds  = GrayToBinary(OneHundreds);

   // Check for invalid codes.
   if(OneHundreds==5 || OneHundreds==6 || OneHundreds==0) return -2000;

   // Remove 7s from OneHundreds.
   if(OneHundreds==7) OneHundreds = 5;

   // Correct order of OneHundreds.
   if(FiveHundreds&1) OneHundreds = 6 - OneHundreds;

   // Convert to feet and apply altitude datum offset.
   return (int32_t)(((int32_t)FiveHundreds * 500) + ((int32_t)OneHundreds *100)) - 1300; }

   static uint16_t ACtoGillham(uint16_t AltCode) // convert/rearrange altitude code from DF0/4/16/20 to Gillham code
   { uint16_t DABC=0;
     if(AltCode&0x1000) DABC|=0x004; // C1
     if(AltCode&0x0800) DABC|=0x100; // A1
     if(AltCode&0x0400) DABC|=0x002; // C2
     if(AltCode&0x0200) DABC|=0x080; // A2
     if(AltCode&0x0100) DABC|=0x001; // C4
     if(AltCode&0x0080) DABC|=0x040; // A4
     // if(AltCode&0x0040) DABC|=0x1000; // X (or M) should be zero anyway
     if(AltCode&0x0020) DABC|=0x020; // B1
     if(AltCode&0x0010) DABC|=0x800; // D1 (or Q) it is zero anyway for Gillham-type altitude
     if(AltCode&0x0008) DABC|=0x010; // B2
     if(AltCode&0x0004) DABC|=0x400; // D2
     if(AltCode&0x0002) DABC|=0x008; // B4
     if(AltCode&0x0001) DABC|=0x200; // D4
     return DABC; }

   static uint16_t ModeSsquawk(uint16_t AltCode)  // convert/rearrange ID code from DF5 and DF21
   { uint16_t ABCD=0;
     if(AltCode&0x1000) ABCD|=0x0010; // C1
     if(AltCode&0x0800) ABCD|=0x1000; // A1
     if(AltCode&0x0400) ABCD|=0x0020; // C2
     if(AltCode&0x0200) ABCD|=0x2000; // A2
     if(AltCode&0x0100) ABCD|=0x0040; // C4
     if(AltCode&0x0080) ABCD|=0x4000; // A4
     // if(AltCode&0x0040) ABCD|=0x000; // X (or M) should be zero anyway
     if(AltCode&0x0020) ABCD|=0x0100; // B1
     if(AltCode&0x0010) ABCD|=0x0001; // D1 (or Q) it is one for squawks
     if(AltCode&0x0008) ABCD|=0x0200; // B2
     if(AltCode&0x0004) ABCD|=0x0002; // D2
     if(AltCode&0x0002) ABCD|=0x0400; // B4
     if(AltCode&0x0001) ABCD|=0x0004; // D4
     return ABCD; }                      // return Squawk ready for 4-digit hex printout

   static int ModeSalt(int32_t &Alt, uint16_t AltCode)    // Decode Altitude Code from DF0/4/16/20
   { bool M=AltCode&0x0040;  // M-bit: 1=>meters, 0=>feet
     bool Q=AltCode&0x0010;  // Q-bit: 1=>25ft unit, 0=>Mode-C encoding
     if(M)              // altitude in meters
     { Alt = ((AltCode&0x1F80)>>1) | (AltCode&0x003F);    // remove the M-it
       Alt = (Alt*6719+1024)>>11; return 1; }
     if(!Q)             // Mode-C altitude encoding
     { int ModeCalt = GillhamToAltitude(ACtoGillham(AltCode));
       // printf("DecodeModeSalt( %dft, AltCode:0x%04X) Q:%d, M:%d => %dft\n", Alt, AltCode, Q, M, ModeCalt); // return 0;
       if(ModeCalt<=-2000) return 0;
       Alt=ModeCalt; return 1; }
     AltCode = ((AltCode&0x1F80)>>2) | ((AltCode&0x0020)>>1) | (AltCode&0x000F);   // remove Q and M bits
     Alt = (int32_t)AltCode*25-1000; return 1; }

   uint16_t getAltCode(void) const { uint16_t AltCode=Data[2]&0x1F; AltCode<<=8; AltCode|=Data[3]; return AltCode; } // get Altitude-Code from DF0/4/5/16/20 or Squawk-Code DF5/21

   // these apply to both airborne and surface position encoding/decoding
   void     setUTCsync(uint8_t TS) { ME[2] = (ME[2]&0xF7) | ((TS&1)<<3); }
   uint8_t   isUTCsync(void) const { return (ME[2]>>3)&1; }               // is Time synced to UTC time 0.2sec intervals ?

   uint8_t   isOddCPR(void)  const { return (ME[2]>>2)&1; }               // CPR Even/Odd frame
   void     setOddCPR(uint8_t Odd) { if(Odd&1) ME[2] |= 0x04; else ME[2] &= 0xFB; }

   uint32_t getLatCPR17b(void)   const { return ((uint32_t)(ME[2]&3)<<15) | ((uint16_t)(ME[3])<<7) | (ME[4]>>1); }
   uint32_t getLonCPR17b(void)   const { return ((uint32_t)(ME[4]&1)<<16) | ((uint16_t)(ME[5])<<8) |  ME[6]; }

   void setLatCPR17b(uint32_t Lat)                                         // set the Latitude field in the airborne position
   { ME[4] = (ME[4]&0x01) | (Lat<<1);
     ME[3] = Lat>>7;
     ME[2] = (ME[2]&0xFC) | ((Lat>>15)&3); }
   void setLonCPR17b(uint32_t Lon)                                         // set the Longitude field in the airborne position
   { ME[6] = Lon;
     ME[5] = Lon>>8;
     ME[4] = (ME[4]&0xFE) | ((Lon>>16)&1); }

   static inline uint32_t Modulo(uint32_t Q, uint32_t D) { return Q%D; }

   static uint32_t encodeSurfCoord(uint32_t Coord, uint8_t Zones)
   { uint32_t Size = (getZoneSize(Zones)+2)/4;
     uint32_t modLat = Modulo(Coord, Size);
     return ((((uint64_t)modLat<<17)+Size/2)/Size); }

   static uint32_t decodeSurfCoord(uint32_t Coord, uint32_t Ref, uint8_t Zones)
   {  int32_t Size = (getZoneSize(Zones)+2)/4;
      int32_t Dist = (((int64_t)Size*Coord)>>17) - Modulo(Ref, Size);
     if(Dist<(-Size/2)) Dist+=Size;
     else if(Dist>=(Size/2)) Dist-=Size;
     return Ref+Dist; }

   static uint32_t encodeAirCoord(uint32_t Coord, uint8_t Zones)
   { if(Zones==1) return (uint32_t)(Coord+0x4000)>>15;                     // single zone: then full coordinate, just scaled
     if(Zones==2) return (uint32_t)((Coord<<1)+0x4000)>>15;                // two zones:   one top bit is dropped
     uint32_t Size = getZoneSize(Zones);
     uint32_t modLat = Modulo(Coord, Size);
     return (((uint64_t)modLat<<17)+Size/2)/Size; }

   static uint32_t decodeAirCoord(uint32_t Coord, uint32_t Ref, uint8_t Zones) // relative decoding
   { if(Zones==1) { return Coord<<15; }
     if(Zones==2) { int32_t Dist = (Coord<<15) - (Ref<<1); return Ref + (Dist>>1); }
      int32_t Size = getZoneSize(Zones);
      int32_t Dist = (((int64_t)Size*Coord)>>17) - Modulo(Ref, Size);
     if(Dist<(-Size/2)) Dist+=Size;
     else if(Dist>=(Size/2)) Dist-=Size;
     return Ref+Dist; }

   uint32_t encodeSurfLat(int32_t Lat)                                     // encode surface latitude
   { uint32_t enLat = encodeSurfCoord(Lat, 60-isOddCPR());
     setLatCPR17b(enLat);
     return enLat; }

   uint32_t encodeAirLat(int32_t Lat)                                      // encode airborne latitude
   { uint32_t enLat = encodeAirCoord(Lat, 60-isOddCPR());
     setLatCPR17b(enLat);
     return enLat; }

   int32_t decodeSurfLat(int32_t RefLat) const                              // decode surface latitude
   { return decodeSurfCoord(getLatCPR17b(), RefLat, 60-isOddCPR()); }

   int32_t decodeAirLat(int32_t RefLat) const                              // decode airborne latitude
   { return decodeAirCoord(getLatCPR17b(), RefLat, 60-isOddCPR()); }

   uint32_t encodeAirLon(int32_t Lon, int32_t Lat)
   { uint8_t Zones = getLonZones(Lat);
     if(isOddCPR()) Zones-=1;
     if(Zones==0) Zones=1;
     uint32_t enLon = encodeAirCoord(Lon, Zones);
     setLonCPR17b(enLon);
     return enLon; }

   int32_t decodeAirLon(int32_t RefLon, int32_t Lat) const
   { uint8_t Zones = getLonZones(Lat);
     if(isOddCPR()) Zones-=1;
     if(Zones==0) Zones=1;
     return decodeAirCoord(getLonCPR17b(), RefLon, Zones); }

   static int32_t Mod(int32_t Idx, int32_t Zones)
   { if(Idx<0) return Idx+Zones;
     return Idx; }

   // check coordinated for relatve distance less than given
   static bool checkCoordDist(int32_t pLat, int32_t pLon, int32_t nLat, int32_t nLon, int32_t MaxDist=50000) // [cyclic] 1nm = 12428, 1km=6711
   { int32_t LatDist = nLat-pLat; if(abs(LatDist)>MaxDist) return 0;
     int16_t LatCos  = Icos( (nLat>>17) + (pLat>>17) );
     // int16_t LatCos  = Icos(((nLat+pLat)/2)>>16);
     int32_t LonDist = nLon-pLon; // if(((int64_t)LatCos*abs(LonDist))>((int64_t)MaxDist<<12)) return 0;
     LonDist = ((int64_t)LatCos*LonDist+2048)>>12; if(abs(LonDist)>MaxDist) return 0;
     return 1; }

   // global decoding based on two airborne position packets
   static int decodeAirPos(int32_t &Lat1, int32_t &Lon1, int32_t &Lat2, int32_t &Lon2, const ADSB_Packet *Packet1, const ADSB_Packet *Packet2)
   { bool Odd1 = Packet1->isOddCPR();
     bool Odd2 = Packet2->isOddCPR();
     if(Odd1==Odd2) return 0;
     if(Odd1) { const ADSB_Packet *Tmp=Packet1; Packet1=Packet2; Packet2=Tmp; } // swap when needed so the first packet is Even, second is Odd
     uint32_t LatCPRe = Packet1->getLatCPR17b();
     uint32_t LatCPRo = Packet2->getLatCPR17b();
     int32_t LatIdx = (int32_t)59*LatCPRe - (int32_t)60*LatCPRo;
     LatIdx = (LatIdx+0x10000)>>17;
     uint32_t SizeE = getZoneSize(60);
     uint32_t SizeO = getZoneSize(59);
     int32_t LatE = SizeE*Mod(LatIdx, 60) + (((uint64_t)SizeE*LatCPRe+0x10000)>>17);
     int32_t LatO = SizeO*Mod(LatIdx, 59) + (((uint64_t)SizeO*LatCPRo+0x10000)>>17);
     // printf("DecodeAirLat() %05X %05X %+3d %+10.6f %+10.6f\n", LatCPRe, LatCPRo, LatIdx, LatE/DegUnit, LatO/DegUnit);
     if(Odd1) { Lat1=LatO, Lat2=LatE; }
         else { Lat1=LatE, Lat2=LatO; }
     uint8_t Zones  = getLonZones(LatE);
     uint8_t ZonesO = getLonZones(LatO);
     if(Zones!=ZonesO) return 1;
     uint32_t LonCPRe = Packet1->getLonCPR17b();
     uint32_t LonCPRo = Packet2->getLonCPR17b();
     int32_t LonE, LonO;
     if(Zones==1)
     { // printf("Zones=%d %05X %05X\n", Zones, LonCPRe, LonCPRo);
       LonE = LonCPRe<<15;
       LonO = LonCPRo<<15; }
     else if(Zones==2)
     { LonE = LonCPRe<<14;
       LonO = LonCPRo<<15;
       int32_t Diff = LonE-LonO;
       // printf("Zones=%d %05X %05X %08X %08X %08X\n", Zones, LonCPRe, LonCPRo, LonE, LonO, Diff);
       if(Diff>=0x40000000 || Diff<(-0x40000000)) LonE+=0x80000000; }
     else
     { int32_t LonIdx = (int32_t)(Zones-1)*LonCPRe - (int32_t)Zones*LonCPRo;
       LonIdx = (LonIdx+0x10000)>>17;
       SizeE = getZoneSize(Zones);
       SizeO = getZoneSize(Zones-1);
       LonE = SizeE*Mod(LonIdx, Zones  ) + (((uint64_t)SizeE*LonCPRe+0x10000)>>17);
       LonO = SizeO*Mod(LonIdx, Zones-1) + (((uint64_t)SizeO*LonCPRo+0x10000)>>17); }
     if(Odd1) { Lon1=LonO, Lon2=LonE; }
         else { Lon1=LonE, Lon2=LonO; }
     return 2; }

   uint32_t encodeSurfLon(int32_t Lon, int32_t Lat)
   { uint8_t Zones = getLonZones(Lat);
     if(isOddCPR()) Zones-=1;
     if(Zones==0) Zones=1;
     uint32_t enLon = encodeSurfCoord(Lon, Zones);
     setLonCPR17b(enLon);
     return enLon; }

   int32_t decodeSurfLon(int32_t RefLon, int32_t Lat) const
   { uint8_t Zones = getLonZones(Lat);
     if(isOddCPR()) Zones-=1;
     if(Zones==0) Zones=1;
     return decodeSurfCoord(getLonCPR17b(), RefLon, Zones); }

   // airborne velocities
   uint8_t  isVelocity(void)       const { return getTC()==19; }                     // is velocity packet
   uint8_t  isAirSpeed(void)       const { return getST()==3;  }                     // subsonic air-relative speed
   uint8_t  isGndSpeed(void)       const { return getST()==1;  }                     // subsonic ground-relative speed
   uint8_t  getIntendChange(void)  const { return ME[1]>>7;    }
   void     clrIntendChange(void)        {        ME[1]&=0x7F; }
   uint8_t  getIFRcapability(void) const { return (ME[1]>>6)&1; }
   uint8_t  getVelocityError(void) const { return (ME[1]>>3)&7; }                    // 4=0.3, 3=1.0, 2=3.0, 1=10m/s, 0=any [m/s]
   void     setVelocityError(uint8_t Err) { ME[1] = (ME[1]&0xC7) | ((Err&7)<<3); }
   uint8_t getHeadingSpeed(uint16_t &Heading, uint16_t &Speed) const
   { uint8_t Ret=0;
     if(isAirSpeed())                                           // is speed relative to the air
     { Heading = ((uint8_t)(ME[1]&0x03)<<8) | ME[2]; Heading<<=6; // [cordic]
       Speed  = (((uint8_t)(ME[3]&0x7F)<<8) | ME[4])>>5;        // [kt] ?
       if(Speed!=0) { Speed--; Ret|=0x01; }                     // Speed is valid
       if(ME[1]&0x04) Ret|=0x02;                                // Heading is valid ?
       if(ME[3]&0x80) Ret|=0x04;                                // is this TAS ? (otherwise IAS)
       Ret|=0x08; }                                             // this is the airspeed
     if(isGndSpeed())                                           // is speed relative to the ground
     { int16_t LonVel =  ((uint16_t)(ME[1]&0x03)<<8) | ME[2];   // 2+8bits: longitude speed field
       if(LonVel!=0) Ret|=0x01;                                 // Lon. speed is valid (field is non-zero)
       LonVel--;
       if(ME[1]&0x04) LonVel=(-LonVel);                         // sign
       int16_t LatVel = (((uint16_t)(ME[3]&0x7F)<<8) | ME[4])>>5; // 7+3 bits
       if(LatVel!=0) Ret|=0x02;                                 // Lat. speed is valid (field is non-zero)
       LatVel--;
       if(ME[3]&0x80) LatVel=(-LatVel);                         // sign
       if(Ret==0x03)                                            // if both lon. and lat. speed are valid
       { Speed = IntSqrt((int32_t)LatVel*LatVel+(int32_t)LonVel*LonVel);
         Heading = IntAtan2(LonVel, LatVel); }
       else
       { Heading=0; Speed=0; Ret=0; }
       // printf("getHeadingSpeed() %02x [%+4d,%+4d] %04X\n", Ret, LatVel, LonVel, Heading);
     }
     return Ret; } // bits: #0=speed valid, #1=heading is valid, #2=is TAS, #3=is airspeed (not speed over ground)
   int16_t getLatVel(void) const
   { int16_t LatVel = (((uint16_t)(ME[3]&0x7F)<<8) | ME[4])>>5;             // 7+3 bits
     LatVel--;
     if(ME[3]&0x80) LatVel=(-LatVel);
     return LatVel; }
   void setLatVel(int16_t LatVel)                                          // [kts]
   { if(LatVel<0) { LatVel=(-LatVel); ME[3]|=0x80; }
            else  {                   ME[3]&=0x7F; }
     LatVel++;
     if(LatVel>1023) LatVel=1023;                                          // limit to 10 bits
     ME[3] = (ME[3]&0x80) | (LatVel>>3);                                   // pack upper 7 bits
     ME[4] = (ME[4]&0x1F) | (LatVel<<5); }                                 // pack lower 3 bits
   int16_t getLonVel(void) const
   { int16_t LonVel =  ((uint8_t)(ME[1]&0x03)<<8) | ME[2];                 // 2+8 bits
     LonVel--;
     if(ME[1]&0x04) LonVel=(-LonVel);
     return LonVel; }
   void setLonVel(int16_t LonVel)                                          // [kts]
   { if(LonVel<0) { LonVel=(-LonVel); ME[1]|=0x04; }                       // sign
             else {                   ME[1]&=0xFB; }
     LonVel++;
     if(LonVel>1023) LonVel=1023;                                          // limit to 10 bits
     ME[1] = (ME[1]&0xFC) | (LonVel>>8);                                   // pack upper 2 bits
     ME[2] = LonVel; }                                                     // pack lower 8 bits
   uint8_t   isClimbRateGNSS(void) const { return isClimbRateBaro()^1; }   // climb rate based on GNSS/INS
   uint8_t   isClimbRateBaro(void) const { return (ME[4]>>4)&1; }          // climb rate based on pressure
   void     setClimbRateGNSS(void)       { ME[4]&=0xEF; }                  // set climb rate type: GNSS
   void     setClimbRateBaro(void)       { ME[4]|=0x10; }
   uint8_t  hasClimbRate(void)     const { if(ME[5]>>2) return 1; return (ME[4]&7)!=0; }
   int16_t  getClimbRate    (void) const                                   // get the climb rate [fpm]
   { int16_t Climb = ((int16_t)(ME[4]&7)<<6) | (ME[5]>>2);                 // unpack the 3+6 bits
     Climb--;
     if(ME[4]&0x08) Climb=(-Climb);                                        // read the sign
     // printf("getClimbRate(0x%03X) %02X:%02X\n", Climb, ME[4], ME[5]);
     return Climb<<6; }                                                    // [fpm] scale by 64
   void clrClimbRate(void) { ME[4]&=0xF0; ME[5]&=0x03; }                   // set field to zero, including the sign
   void setClimbRate(int16_t Climb)
   { // printf("setClimbRate(0x%03X)\n", Climb);
     if(Climb<0) { Climb=(-Climb); ME[4]|=0x08; }                          // if negative set the sign
           else  {                 ME[4]&=0xF7; }                          // or clear the sign
     Climb=(Climb+32)>>6; Climb++;                                         // scale by 64
     if(Climb>511) Climb=511;                                              // limit to 9 bits
     ME[4] = (ME[4]&0xF8) | (Climb>>6);                                    // pack upper 3 bits
     ME[5] = (ME[5]&0x03) | (Climb<<2);                                    // pack lower 6 bits
     // printf("setClimbRate(0x%03X) %02X:%02X\n", Climb, ME[4], ME[5]);
   }
   uint8_t  getTurnIndicator(void) const { return  ME[5]&3; }
   void     setTurnIndicator(uint8_t Turn) { ME[5] = (ME[5]&0xFC) | (Turn&3); }
   int16_t  getHeightDiff(void)    const      // return HAE-StdAlt in [ft]
   { int16_t Diff=(ME[6]&0x7F)-1;
     if(ME[6]&0x80) Diff=(-Diff);             // HAE is below baro altitude
     return Diff*25; }                        // if negative: HAE < pressure altitude
   int16_t  hasHeightDiff(void)    const { return ME[6]!=0; }
   void     clrHeightDiff(void)          {        ME[6] =0; }
   void     setHeightDiff(int16_t Diff)       // difference between the geometrical HAE and baro standard pressure altitude
   { if(Diff<0) { Diff=(-Diff); ME[6]=0x80; } // sign=1 for negative difference (Geom<Baro)
          else  {               ME[6]=0x00; } // sign=0 for positive difference (Geom>Baro)
     Diff=(Diff+12)/25;
     Diff++; if(Diff>0x7F) Diff=0x7F;
     ME[6]|=Diff; }

   int Print(char *Line, int32_t RefLat, int32_t RefLon)
   { int Len=sprintf(Line, "DF%2d:%d AA:%06lX TC%02d:%d PI:%06lX", getDF(), getCA(), getAA(), getTC(), getST(), checkPI() );
     uint8_t DF=getDF();
     if( DF==17 || DF==18 )
     { if(isAcftIdent()) { char Call[10]; getCallSign(Call); Len+=sprintf(Line+Len, " %02X %.8s", getAcftCat(), Call); }
       if(isAirNoPos())  { if(hasAirAlt()) Len+=sprintf(Line+Len, " %6ldft", getAirAlt()); }
       if(isAirPos())    { Len+=sprintf(Line+Len, " %c%c", isUTCsync()?'U':' ', isOddCPR()?'o':'e');
                           int32_t Lat = decodeAirLat(RefLat); int32_t Lon = decodeAirLon(RefLon, Lat);
                           Len+=sprintf(Line+Len, " [%8.6f, %8.6f] [%+10.6f, %+11.6f]", 1.0/0x20000*getLatCPR17b(), 1.0/0x20000*getLonCPR17b(),
                                  (90.0/0x40000000)*Lat, (90.0/0x40000000)*Lon);
                           if(hasAirAlt()) Len+=sprintf(Line+Len, " %6ldft", getAirAlt()); }
       if(isSurfPos())   { Len+=sprintf(Line+Len, " %c%c", isUTCsync()?'U':' ', isOddCPR()?'o':'e');
                           int32_t Lat = decodeSurfLat(RefLat); int32_t Lon = decodeSurfLon(RefLon, Lat);
                           Len+=sprintf(Line+Len, " [%8.6f, %8.6f] [%+10.6f, %+11.6f]", 1.0/0x20000*getLatCPR17b(), 1.0/0x20000*getLonCPR17b(),
                                  (90.0/0x40000000)*Lat, (90.0/0x40000000)*Lon);
                           Len+=sprintf(Line+Len, " %03.0f/%4.1fkt\n", (((getSurfHeading()&0x7F)<<1)+1)*(360.0/0x100), 0.125*getSurfSpeed()); }
       if(isVelocity())  { Len+=sprintf(Line+Len, " ST:%d", getST());
                           if(hasClimbRate())  Len+=sprintf(Line+Len, " %+5dfpm(%c)", getClimbRate(), isClimbRateBaro()?'B':'G');
                           if(hasHeightDiff()) Len+=sprintf(Line+Len, " %+6dft", getHeightDiff());
                           uint16_t Heading, Speed; uint8_t Stat=getHeadingSpeed(Heading, Speed);
                           if(Stat&0x01) Len+=sprintf(Line+Len, " %3dkt", Speed);
                           if(Stat&0x02) Len+=sprintf(Line+Len, " %5.1fdeg", 360.0/0x10000*Heading);
                           Len+=sprintf(Line+Len, " %c%c", Stat&0x04?'T':' ', Stat&0x08?'A':'G');
                         }
       if(isOperStatus()) { Len+=sprintf(Line+Len, " ST:%d", getST());
                            Len+=sprintf(Line+Len, " v%d", OperStat_getVerNum());
                            Len+=sprintf(Line+Len, " NACp=%d NIC=%d SIL=%d GVA=%d", OperStat_getNACp(), OperStat_getNIC(), OperStat_getSIL(), OperStat_getGVA());
                          }
       if(isAcftStatus()) { Len+=sprintf(Line+Len, " ST:%d", getST());
                            Len+=sprintf(Line+Len, " Emer:%d", getAcftStatus_State());
                            Len+=sprintf(Line+Len, " CodeA:%03X", getAcftStatus_CodeA());
                          }
     }
     return Len; }

   void Print(int32_t RefLat, int32_t RefLon)
   { printf("DF%2d:%d AA:%06lX TC%02d:%d PI:%06lX", getDF(), getCA(), getAA(), getTC(), getST(), checkPI() );
     uint8_t DF=getDF();
     if( DF==17 || DF==18 )
     { if(isAcftIdent()) { char Call[10]; getCallSign(Call); printf(" %02X %.8s", getAcftCat(), Call); }
       if(isAirPos())    { printf(" %c%c", isUTCsync()?'U':' ', isOddCPR()?'o':'e');
                           int32_t Lat = decodeAirLat(RefLat); int32_t Lon = decodeAirLon(RefLon, Lat);
                           printf(" [%8.6f, %8.6f] [%+10.6f, %+11.6f]", 1.0/0x20000*getLatCPR17b(), 1.0/0x20000*getLonCPR17b(),
                                  (90.0/0x40000000)*Lat, (90.0/0x40000000)*Lon);
                           if(hasAirAlt()) printf(" %6ldft", getAirAlt()); }
       if(isSurfPos())   { printf(" %c%c", isUTCsync()?'U':' ', isOddCPR()?'o':'e');
                           int32_t Lat = decodeSurfLat(RefLat); int32_t Lon = decodeSurfLon(RefLon, Lat);
                           printf(" [%8.6f, %8.6f] [%+10.6f, %+11.6f]", 1.0/0x20000*getLatCPR17b(), 1.0/0x20000*getLonCPR17b(),
                                  (90.0/0x40000000)*Lat, (90.0/0x40000000)*Lon);
                           printf(" %03.0f/%4.1fkt\n", (((getSurfHeading()&0x7F)<<1)+1)*(360.0/0x100), 0.125*getSurfSpeed()); }
       if(isVelocity())  { printf(" ST:%d", getST());
                           if(hasClimbRate())  printf(" %+5dfpm(%c)", getClimbRate(), isClimbRateBaro()?'B':'G');
                           if(hasHeightDiff()) printf(" %+6dft", getHeightDiff());
                           uint16_t Heading, Speed; uint8_t Stat=getHeadingSpeed(Heading, Speed);
                           if(Stat&0x01) printf(" %3dkt", Speed);
                           if(Stat&0x02) printf(" %5.1fdeg", 360.0/0x10000*Heading);
                           printf(" %c%c", Stat&0x04?'T':' ', Stat&0x08?'A':'G');
                         }
       if(isOperStatus()) { printf(" ST:%d", getST());
                            printf(" v%d", OperStat_getVerNum());
                            printf(" NACp=%d NIC=%d SIL=%d GVA=%d", OperStat_getNACp(), OperStat_getNIC(), OperStat_getSIL(), OperStat_getGVA());
                          }
       if(isAcftStatus()) { printf(" ST:%d", getST());
                            printf(" Emer:%d", getAcftStatus_State());
                            printf(" CodeA:%03X", getAcftStatus_CodeA());
                          }
     }
     printf("\n"); }

   uint32_t  getPI(void) const { return Pack3bytes(PI); }     // get parity from the packet

   static uint32_t PolyPass(uint8_t &Rem, uint32_t CRC, uint8_t Byte)
   { const uint32_t Poly = 0xFFFA0480;
     CRC |= Byte; Rem=0;
     for(uint8_t Bit=0; Bit<8; Bit++)
     { Rem<<=1;
       if(CRC&0x80000000) { CRC ^= Poly; Rem|=1; }
       CRC<<=1; }
     return CRC; }

   static uint32_t PolyPass(uint32_t CRC, uint8_t Byte)     // pass a single byte through the CRC polynomial
   { const uint32_t Poly = 0xFFFA0480;
     CRC |= Byte;
     for(uint8_t Bit=0; Bit<8; Bit++)
     { if(CRC&0x80000000) CRC ^= Poly;
       CRC<<=1; }
     return CRC; }

   static uint32_t checkPI(const uint8_t *Byte, uint8_t Bytes) // for Mode-S downlink
   { uint32_t CRC = 0;
     for(uint8_t Idx=0; Idx<Bytes; Idx++)
     { CRC = PolyPass(CRC, Byte[Idx]); }
     return CRC>>8; }                                          // should be all zero for a correct DF17/18 and some DF11 packets

   static uint32_t checkUF(const uint8_t *Byte, uint8_t Bytes) // for Mode-S uplink
   { uint32_t CRC = 0;
     for(uint8_t Idx=0; Idx<Bytes; Idx++)
     { CRC = PolyPass(CRC, Byte[Idx]); }
     uint32_t Ret=CRC;
     uint32_t Addr=0; uint8_t Rem;
     CRC = PolyPass(Rem, CRC, Ret>>16); Addr<<=8; Addr|=Rem;
     CRC = PolyPass(Rem, CRC, Ret>> 8); Addr<<=8; Addr|=Rem;
     CRC = PolyPass(Rem, CRC, Ret    ); Addr<<=8; Addr|=Rem;
     return Addr; }                                            // returns 0xFFFFFF or ICAO address of the interrogated transponder

   void setUF4(uint8_t PC, uint8_t RR, uint8_t DI, uint16_t SD, uint32_t Addr)
   { clear();
     Data[0] = ( 4<<3) | PC;
     Data[1] = (RR<<3) | DI;
     Data[2] =  SD>>8;
     Data[3] =  SD;
     setUF(Addr); }

   void setUF(uint32_t Addr)
   { uint32_t CRC = 0;
     uint8_t Bytes = isLong()?14:7;
     for(uint8_t Idx=0; Idx<(Bytes-3); Idx++)
     { CRC = PolyPass(CRC, Data[Idx]); }
     CRC = PolyPass(CRC, 0x00);
     CRC = PolyPass(CRC, 0x00);
     CRC = PolyPass(CRC, 0x00);
     Addr<<=8;
     uint32_t Tmp  = 0x000000;
     uint32_t Poly = 0xFFFA0480;
     for(uint8_t Bit=0; Bit<24; Bit++)
     { if(Addr&0x80000000) Tmp^=Poly;
       Poly>>=1; Addr<<=1; }
     Unpack3bytes(Data+Bytes-3, (CRC^Tmp)>>8); }

   uint32_t checkPI(void) const                             // check if packet is without transmission errors
   { return checkPI(Data, DataBytes); }

   uint32_t calcLongPI(void) const                            // calculate PI for the given packet data
   { uint32_t CRC = 0;
     for(uint8_t Idx=0; Idx<(DataBytes-3); Idx++)
     { CRC = PolyPass(CRC, Data[Idx]); }
     CRC=PolyPass(CRC, 0); CRC=PolyPass(CRC, 0); CRC=PolyPass(CRC, 0);
     return CRC>>8; }                                      // should be same as returned by getPI()

   bool isLong(void) { return Data[0]&0x80; }

   void setPI(void)                                        // calc. and set new Parity Information
   { if(isLong()) Unpack3bytes(PI, calcLongPI());
             else Unpack3bytes(ME, calcShortPI()); }

   uint32_t calcShortPI(void) const                        // calculate PI for the given packet data
   { uint32_t CRC = 0;
     for(uint8_t Idx=0; Idx<(DataBytes/2-3); Idx++)
     { CRC = PolyPass(CRC, Data[Idx]); }
     CRC=PolyPass(CRC, 0); CRC=PolyPass(CRC, 0); CRC=PolyPass(CRC, 0);
     return CRC>>8; }                                      // should be same as returned by getPI()

   void setShortPI(void)                                   // calc. and set new Parity Information
   { Unpack3bytes(ME, calcShortPI()); }

   static uint8_t getLonZones(int32_t Lat)                 // get the number of zones for CPR longitude encoding/decoding
   {
static const int32_t ZoneLatThres[58] =
{ 124917581, // 59 zones below 10.47047130deg
  176907001, // 58 zones below 14.82817437deg
  216970563, // 57 zones below 18.18626357deg
  250890439, // 56 zones below 21.02939493deg
  280903310, // 55 zones below 23.54504487deg
  308154902, // 54 zones below 25.82924707deg
  333325080, // 53 zones below 27.93898710deg
  356856366, // 52 zones below 29.91135686deg
  379055860, // 51 zones below 31.77209708deg
  400146979, // 50 zones below 33.53993436deg
  420298268, // 49 zones below 35.22899598deg
  439640594, // 48 zones below 36.85025108deg
  458277981, // 47 zones below 38.41241892deg
  476294746, // 46 zones below 39.92256684deg
  493760367, // 45 zones below 41.38651832deg
  510732905, // 44 zones below 42.80914012deg
  527261482, // 43 zones below 44.19454951deg
  543388102, // 42 zones below 45.54626723deg
  559149023, // 41 zones below 46.86733252deg
  574575814, // 40 zones below 48.16039128deg
  589696164, // 39 zones below 49.42776439deg
  604534526, // 38 zones below 50.67150166deg
  619112635, // 37 zones below 51.89342469deg
  633449913, // 36 zones below 53.09516153deg
  647563809, // 35 zones below 54.27817472deg
  661470074, // 34 zones below 55.44378444deg
  675182987, // 33 zones below 56.59318756deg
  688715545, // 32 zones below 57.72747354deg
  702079624, // 31 zones below 58.84763776deg
  715286111, // 30 zones below 59.95459277deg
  728345017, // 29 zones below 61.04917774deg
  741265577, // 28 zones below 62.13216659deg
  754056325, // 27 zones below 63.20427479deg
  766725171, // 26 zones below 64.26616523deg
  779279453, // 25 zones below 65.31845310deg
  791725993, // 24 zones below 66.36171008deg
  804071132, // 23 zones below 67.39646774deg
  816320766, // 22 zones below 68.42322022deg
  828480367, // 21 zones below 69.44242631deg
  840555004, // 20 zones below 70.45451075deg
  852549344, // 19 zones below 71.45986473deg
  864467647, // 18 zones below 72.45884545deg
  876313750, // 17 zones below 73.45177442deg
  888091024, // 16 zones below 74.43893416deg
  899802307, // 15 zones below 75.42056257deg
  911449796, // 14 zones below 76.39684391deg
  923034881, // 13 zones below 77.36789461deg
  934557875, // 12 zones below 78.33374083deg
  946017580, // 11 zones below 79.29428225deg
  957410575, // 10 zones below 80.24923213deg
  968729977, //  9 zones below 81.19801349deg
  979963181, //  8 zones below 82.13956981deg
  991087439, //  7 zones below 83.07199445deg
 1002060378, //  6 zones below 83.99173563deg
 1012796916, //  5 zones below 84.89166191deg
 1023101906, //  4 zones below 85.75541621deg
 1032407116, //  3 zones below 86.53536998deg
 1037950368  //  2 zones below 87.00000000deg
} ;
     if(Lat<0) Lat=(-Lat);
     if(Lat<ZoneLatThres[0]) return 59;
     if(Lat>=ZoneLatThres[57]) return 1;
     uint8_t Idx=((uint64_t)(Lat-ZoneLatThres[0])*57)/(ZoneLatThres[57]-ZoneLatThres[0]); // 0..56
     while(Lat<ZoneLatThres[Idx]) Idx--;
     return 58-Idx; }

   static uint32_t getZoneSize(uint8_t Zones)
   {
static uint32_t ZoneSize[60] =
{        0, //  1 zone
2147483648, //  2 zones
1431655765, //  3 zones
1073741824, //  4 zones
 858993459, //  5 zones
 715827883, //  6 zones
 613566757, //  7 zones
 536870912, //  8 zones
 477218588, //  9 zones
 429496730, // 10 zones
 390451572, // 11 zones
 357913941, // 12 zones
 330382100, // 13 zones
 306783378, // 14 zones
 286331153, // 15 zones
 268435456, // 16 zones
 252645135, // 17 zones
 238609294, // 18 zones
 226050910, // 19 zones
 214748365, // 20 zones
 204522252, // 21 zones
 195225786, // 22 zones
 186737709, // 23 zones
 178956971, // 24 zones
 171798692, // 25 zones
 165191050, // 26 zones
 159072863, // 27 zones
 153391689, // 28 zones
 148102321, // 29 zones
 143165577, // 30 zones
 138547332, // 31 zones
 134217728, // 32 zones
 130150524, // 33 zones
 126322568, // 34 zones
 122713351, // 35 zones
 119304647, // 36 zones
 116080197, // 37 zones
 113025455, // 38 zones
 110127367, // 39 zones
 107374182, // 40 zones
 104755300, // 41 zones
 102261126, // 42 zones
  99882960, // 43 zones
  97612893, // 44 zones
  95443718, // 45 zones
  93368854, // 46 zones
  91382283, // 47 zones
  89478485, // 48 zones
  87652394, // 49 zones
  85899346, // 50 zones
  84215045, // 51 zones
  82595525, // 52 zones
  81037119, // 53 zones
  79536431, // 54 zones
  78090314, // 55 zones
  76695845, // 56 zones
  75350303, // 57 zones
  74051160, // 58 zones
  72796056, // 59 zones
  71582788  // 60 zones
} ;
   return ZoneSize[Zones-1]; } ;

} ;

// =========================================================================================================

#include "ogn1.h"
// #include "ognconv.h"

class ModeS_AcftData
{ public:
   uint32_t UpdTime;        // [ms]
   uint32_t PktCount;       // [packets]
   float    RSSI;           // [dBm]
   uint16_t Track;
   uint16_t Speed;          // [kt]
    int16_t Climb;          // [fpm]
    int16_t HeightDiff;     // [ft]
   uint32_t VelTime;
    int32_t StdAlt;         // [ft]
    int32_t HAE;            // [ft]
    uint32_t AltTime;       // [ms]
    int32_t Lat;
    int32_t Lon;
    int32_t LatDist;
    int32_t LonDist;
   uint32_t HorDist;
   uint32_t PosTime;        // [ms]
   char     Call[11];
   uint8_t  Cat;
   uint16_t SSR;
    int16_t LatCos;
   union
   { uint16_t Flags;
     struct
     { bool hasPos   :1;    // position packets seen
       bool hasNewPos:1;
       bool onGround :1;    // surface position
       bool hasStdAlt:1;
       bool hasHAE   :1;
       bool hasSpeed :1;
       bool hasTrack :1;
       bool hasClimb :1;
       bool hasHeightDiff:1;
       bool hasIdent :1;
       bool hasSSR   :1;
     } ;
   } ;

  public:
   ModeS_AcftData() { PktCount=0; RSSI=0; Flags=0; Cat=0; Call[0]=0; }

   int Print(char *Line, uint32_t msTime)
   { int Len=0;
     Len+=sprintf(Line+Len, "%02X:%-8s", Cat, Call);
     Len+=sprintf(Line+Len, " %c%c%c%c%c",
             hasIdent?'I':'_', hasPos?'P':'_', onGround?'g':'_', hasStdAlt?'A':'_', hasHAE?'H':'_');
     if(hasTrack) Len+=sprintf(Line+Len, " %03.0f", 360.0/0x10000*Track);
            else  Len+=sprintf(Line+Len, " ---");
     if(hasSpeed) Len+=sprintf(Line+Len, "/%3dkt", Speed);
            else  Len+=sprintf(Line+Len, "/---kt");
     if(hasStdAlt) Len+=sprintf(Line+Len, " %5ldft", StdAlt);
            else   Len+=sprintf(Line+Len, " -----ft");
     if(hasClimb) Len+=sprintf(Line+Len, " %+5dfpm", Climb);
            else  Len+=sprintf(Line+Len, " -----fpm");
     if(hasHeightDiff) Len+=sprintf(Line+Len, " %+5dft", HeightDiff);
                 else  Len+=sprintf(Line+Len, " -----ft");
     if(hasSSR)   Len+=sprintf(Line+Len, " %04X", SSR);
            else  Len+=sprintf(Line+Len, " ----");
     if(hasPos) Len+=sprintf(Line+Len, " [%+10.6f, %+11.6f] %5.1fkm",
                   (90.0/0x40000000)*Lat, (90.0/0x40000000)*Lon, 0.001f*HorDist);
           else Len+=sprintf(Line+Len, " [---.------, ----.------] ---.-km");
     uint32_t AltAge=msTime-AltTime;
     uint32_t PosAge=msTime-PosTime; if(!hasPos) PosAge=msTime-UpdTime;
     Len+=sprintf(Line+Len, " %+6.1fdBm %4.1f:%4.1fs [%3lu]", RSSI, 0.001f*AltAge, 0.001f*PosAge, PktCount);
     return Len; }

   uint8_t Process(const ADSB_Packet *Packet, float RSSI, uint32_t msTime, int32_t OwnLat, int32_t OwnLon, bool OwnValid)
   { uint8_t DF=Packet->getDF();
     UpdTime=msTime;                                            // set the update time
     bool FirstPacket = PktCount==0;
     if(FirstPacket) this->RSSI = RSSI;                         // if first packet for this Addr set the RSSI
                else this->RSSI += 0.125f*(RSSI-this->RSSI);    // otherwize update the RSSI
     if(PktCount<0xFFFF) PktCount++;                            // count packets
     if(Packet->isADSB())
     { if(Packet->isAcftIdent())                                // indentify packet
       { Cat = Packet->getAcftCat(); Packet->getAcftCall(Call); hasIdent=1; return 1; }
       if(Packet->isVelocity())                                 // velocity packet
       { Track=0; Speed=0;
         uint8_t Stat = Packet->getHeadingSpeed(Track, Speed);
         hasSpeed=Stat&1;
         hasTrack=Stat&2;
         Climb=0; hasClimb=0;
         if(Packet->hasClimbRate()) { Climb=Packet->getClimbRate(); hasClimb=1; }
         if(Packet->hasHeightDiff()) { HeightDiff=Packet->getHeightDiff(); hasHeightDiff=1; }
         VelTime=msTime;
         return Stat; }
       if(Packet->isAirNoPos())
       { if(Packet->hasAirAlt())
         { StdAlt=Packet->getAirAlt(); hasStdAlt=1; AltTime=msTime;
           if(hasHeightDiff) { HAE=StdAlt+HeightDiff; hasHAE=1; }
         }
         return 0; }
       if(Packet->isAirPos())
       { onGround=0;
         if(Packet->isAirPosPress())                          // pressure altitude
         { if(Packet->hasAirAlt())
           { StdAlt=Packet->getAirAlt(); hasStdAlt=1; AltTime=msTime;
             if(hasHeightDiff) { HAE=StdAlt+HeightDiff; hasHAE=1; }
           }
         }
         else if(Packet->isAirPosHAE())                       // HAE altitude
         { if(Packet->hasAirAlt())
           { HAE=Packet->getAirAlt(); hasHAE=1; AltTime=msTime;
             if(hasHeightDiff) { StdAlt=HAE-HeightDiff; hasStdAlt=1; }
           }
         }
         if(OwnValid)
         { Lat = Packet->decodeAirLat(OwnLat);
           Lon = Packet->decodeAirLon(OwnLon, Lat);
           LatCos = Icos(Lat>>16);
           calcHorDist(OwnLat, OwnLon);
           hasPos=1; PosTime=msTime;
           if(HorDist<=50000) hasNewPos=1; }
         return 0; }
       if(Packet->isSurfPos())
       { onGround=1;
         if(OwnValid)
         { Lat = Packet->decodeSurfLat(OwnLat);
           Lon = Packet->decodeSurfLon(OwnLon, Lat);
           LatCos = Icos(Lat>>16);
           calcHorDist(OwnLat, OwnLon);
           hasPos=1; PosTime=msTime;
           if(HorDist<=12000) hasNewPos=1; }
         return 0; }
       return 0; }
     else if(DF==0 || DF==4 || DF==16 || DF==20)                 // Mode-S with altitude or TCAS
     { uint16_t AC=Packet->getAltCode();
       int32_t pAlt=0;
       if(Packet->ModeSalt(pAlt, AC)>0)
       { StdAlt=pAlt; hasStdAlt=1; AltTime=msTime;
         if(hasHeightDiff) { HAE=StdAlt+HeightDiff; hasHAE=1; }
       }
       return  hasStdAlt; }
     else if(DF==5 || DF==21)                                    // Mode-S with SSR
     { uint16_t AC=Packet->getAltCode();
       SSR=Packet->ModeSsquawk(AC); hasSSR=1;
       return hasSSR; }
     return 0; }

   void calcHorDist(int32_t RefLat, int32_t RefLon) // [m] calculate distance
   { LatDist = Lat-RefLat;
     LatDist = ((int64_t)LatDist*78125)>>23;                                // [m]
     LonDist = Lon-RefLon;
     LonDist = ((int64_t)LonDist*LatCos)>>12;                               // [m]
     LonDist = ((int64_t)LonDist*78125)>>23;                                //
     // Dir = IntAtan2(LonDist, LatDist);
     // HorDist = IntFastDistance(LatDist, LonDist);
     HorDist = IntSqrt((int64_t)LatDist*LatDist+(int64_t)LonDist*LonDist); }   // [m]

   // for extrapolations of position within the second
   void PredictStep(int32_t &dLat, int32_t &dLon, int32_t &dAlt, int msTime)
   { dLat=0; dLon=0; dAlt=0; if(msTime==0) return;
     if(hasClimb) dAlt = ((int32_t)Climb*msTime)/60000;
     if(!hasSpeed || !hasTrack) return;
     int16_t Cos = Icos(Track);
     int16_t Sin = Isin(Track);
     dLat = ((int64_t)Cos*Speed*msTime*453+0x1000000)>>25;
     int16_t LatCos = Icos(Lat>>16);
     dLon = (((int64_t)Sin*Speed*msTime*453)/LatCos+0x1000)>>13; }

   int WriteOGN(OGN1_Packet &Packet, uint32_t Addr, uint32_t Time, int16_t msTime=0, int16_t GeoidSepar=40)
   { if(!hasPos || !hasHAE || !hasSpeed || !hasTrack) return 0;
     Packet.HeaderWord=0;
     Packet.Header.Address = Addr;
     Packet.Header.AddrType = 1;
     Packet.calcAddrParity();
     Packet.Position.AcftType = AcftType_ADSBtoOGN(Cat);
     Packet.Position.Stealth = 0;
     Packet.EncodeSpeed(((uint32_t)Speed*2631+256)>>9);    // [kt => 0.1m/s]
     Packet.Position.Heading = (Track+32)>>6;              // [cordic]
     Packet.clrTurnRate();                                 // no turnrate
     if(hasClimb) Packet.EncodeClimbRate(((int32_t)Climb*3330+0x8000)>>16); // [fpm] => [0.1m/s]
             else Packet.clrClimbRate();
     int32_t dLat, dLon, dAlt;
     PredictStep(dLat, dLon, dAlt, -msTime);
     Packet.EncodeLatitude(CoordOGN(Lat+dLat));
     Packet.EncodeLongitude(CoordOGN(Lon+dLon));
     Packet.Position.FixQuality=3;
     Packet.EncodeDOP(0);
     Packet.Position.Time = Time%60;
     int32_t MSL = FeetToMeters(HAE+dAlt)-GeoidSepar; if(MSL<0) MSL=0;         // [m]
     Packet.EncodeAltitude(MSL);
     if(hasHeightDiff) Packet.EncodeStdAltitude(FeetToMeters(HAE+dAlt-HeightDiff));
                  else Packet.clrBaro();
     return 1; }

   static int32_t CoordOGN(int32_t Coord) { return ((int64_t)Coord*421875+0x400000)>>23; } // [cordic] => [OGN]

} ;

class ModeS_RadarCode
{ public:
   uint32_t UpdTime;
   uint32_t PktCount;

  public:
   ModeS_RadarCode() { PktCount=0; }


} ;

class ModeS_ErrorCorrector
{ public:
   std::map<uint32_t, ModeS_AcftData> AcftList;  // list of transponder and non-transponder (DF18) aircraft:
                                                 // DF18 address have bit #25 set
                                                 // non-ICAO aircraft has bit #24 set (not implemented yet)
   std::map<uint8_t, ModeS_RadarCode> RadarList; // list of radar codes: returned in the DF11 CRC lower 7-bits
   float AverRSSI;
   float MaxRSSI;

   float RxSens;

    int32_t Lat;                                 // [cordic]
    int32_t Lon;                                 // [cordic]
    int32_t HAE;                                 // [feet]
    int32_t StdAlt;                              // [feet]
    int16_t LatCos;                              // [1.0/2048]
    int16_t HeightDiff;                          // [feet]
    int16_t GeoidSepar;
   union
   { uint16_t Flags;
     struct
     { bool hasPos:  1;
       bool hasBaro: 1;
     } ;
   } ;

  public:
   ModeS_ErrorCorrector() { AverRSSI=(-120); MaxRSSI=(-120); RxSens=(-50); Flags=0; }

   int Acfts(void) const { return AcftList.size(); }            // how many aircrafts are in

   ModeS_AcftData *FindAcftData(uint32_t Addr)                  // find given aircraft address in the list
   { auto it=AcftList.find(Addr); if(it==AcftList.end()) return 0;
     return &it->second; }

   void ProcessAcft(uint32_t Addr, uint8_t *Data, float RSSI, uint32_t msTime) // enter a new packet into the list
   { ModeS_AcftData &AcftData=AcftList[Addr];                               // get the Addr from the list
     AcftData.Process((ADSB_Packet *)Data, RSSI, msTime, Lat, Lon, hasPos); }

   void ProcessRadar(uint8_t Code, uint32_t msTime)             // enter a new radar code into the list
   { if(Code==0 || Code>=128) return;
     ModeS_RadarCode &Radar=RadarList[Code];
     Radar.UpdTime=msTime;
     Radar.PktCount++; }

   void Clean(uint32_t msTime, uint32_t MaxIdle=30000)          // clean away idle aircraft and radar codes from the list
   { float Max=(-120);
     float Aver=0; int Count=0;
     float Sens=0; int SensCnt=0;
     for(auto it=AcftList.begin(); it!=AcftList.end(); )        // got through the list of aircraft
     { ModeS_AcftData &Acft=it->second;
       float RSSI = Acft.RSSI;
       Aver+=RSSI; Count++;
       if(RSSI>Max) Max=RSSI;
       if(Acft.hasPos && Acft.hasHAE)
       { uint32_t Dist = Acft.HorDist+abs(Acft.HAE-HAE)/2;
         Sens+=log10f(1e-3*Dist)*20+RSSI; SensCnt++; }
       uint32_t Age = msTime-Acft.UpdTime;                 // Age
       if(Age>MaxIdle) it=AcftList.erase(it);
       else if(Acft.PktCount<=1 && Age>MaxIdle/2) it=AcftList.erase(it);
       else ++it; }
     for(auto it=RadarList.begin(); it!=RadarList.end(); )      // go through the list of Radar codes
     { uint32_t Age = msTime-it->second.UpdTime;
       if(Age>MaxIdle) it=RadarList.erase(it);
                  else ++it; }
     if(Count>0) AverRSSI=Aver/Count;
            else AverRSSI=(-120);
     if(SensCnt>0) { Sens/=SensCnt; RxSens += 0.01f*(Sens-RxSens); }
     MaxRSSI=Max; }

   uint8_t ProcessLongPkt(uint32_t &Addr, uint8_t *Data, uint8_t *Dead, float RSSI, uint32_t msTime)
   { Addr=0;
     uint8_t DeadBit[8];                                               // list of dead bits
     uint8_t DeadBits=IndexDeadBits(DeadBit, Dead, 14);
     uint32_t CRC = ADSB_Packet::checkPI(Data, 14);                    // raw CRC before any correction
     uint8_t CorrBits = CorrectLongPkt(Data, CRC, DeadBit, DeadBits);  // attempt to get correct CRC
     if(CorrBits==0xFF) return CorrBits;                               // if failed then give up
     uint8_t DF=Data[0]>>3;
     if(DF==17 || DF==18)                                              // if ADS-B packet
     { Addr=ADSB_Packet::Pack3bytes(Data+1);                           // extract the address
       if(DF==18) Addr|=0x2000000;                                     // set bit #25 for non-transponder aircraft
       if(CorrBits<=6) ProcessAcft(Addr, Data, RSSI, msTime); }
     else if(DF==16)                                                   // if long TCAS packet
     { Addr=CRC;                                                       // address = CRC
       if(CorrBits<=1) ProcessAcft(Addr, Data, RSSI, msTime); }
     else if(DF==20 || DF==21)
     { if(CorrBits<=2)
       { if(FindAcftData(CRC)) { Addr=CRC; ProcessAcft(Addr, Data, RSSI, msTime); }
         else
         { uint32_t MatchAddr=0;
           if(MatchLow16(MatchAddr, CRC&0xFFFF)==1) { Addr=MatchAddr; ProcessAcft(Addr, Data, RSSI, msTime); }
         }
       }
     }
     return CorrBits; }

   uint8_t CheckLongPacket(uint8_t *Data, uint32_t &CRC)
   { uint8_t DF=Data[0]>>3;
     if(DF>21) return 0xFF;                                              //
     if(DF>=17 && DF<=19)                                                // for DF17/18/19
     { if(CRC==0x000000) return 0;                                       // if CRC is zero then no corrections
       // uint8_t ErrBit=ADSB_FindLongSyndrome(CRC);                        // see if a single-bit syndrome
       // if(ErrBit<112)                                                    // if indeed a single-bit syndrome
       // { FlipBit(Data, ErrBit);                                         // then correct the single bit
       //   CRC^=ModeS_LongSyndrome[ErrBit];                                // adjust the CRC
       //   return 1; }                                                     // return number of corrected bits
       else return 0xFF;                                                 // otherwise give up
     }
     else if(DF==16)                                                     // for DF16 the CRC output must be an ICAO
     { return FindAcftData(CRC)?0:0xFF; }
     else if(DF==20 || DF==21)
     { return MatchLow16(CRC&0xFFFF)?0:0xFF; }                         // here we must match only the 16-lower bits of the CRC
     return 0xFF; }

   bool MatchLow16(uint16_t Low16) const
   { for(const auto &Entry : AcftList)
     { uint32_t Addr = Entry.first;
       if(Addr>=0x1000000) break;
       if((Addr&0xFFFF)==Low16) return true; }
     return false; }

   int MatchLow16(uint32_t &MatchAddr, uint16_t Low16) const
   { int Count=0;
     for(const auto &Entry : AcftList)
     { uint32_t Addr = Entry.first;
       if(Addr>=0x1000000) break;
       if((Addr&0xFFFF)==Low16) { MatchAddr=Addr; Count++; }
     }
     return Count; }

   uint8_t CorrectLongPkt(uint8_t *Data, uint32_t &CRC, const uint8_t *DeadBit, uint8_t DeadBits)
   { uint8_t Err=CheckLongPacket(Data, CRC); if(Err!=0xFF) return DeadBits+Err; // if CRC syndrome already zero then we are>
     if(DeadBits==0) return 0xFF;
     uint8_t Loops = 1<<DeadBits; uint8_t PrevGrayIdx=0;
     for(uint8_t Idx=1; Idx<Loops; Idx++)                              // loop through all combination of bad bit flips
     { uint8_t GrayIdx= Idx ^ (Idx>>1);                                // use Gray code to change flip just one bit at a time
       uint8_t BitExp = GrayIdx^PrevGrayIdx;
       uint8_t Bit = CTZ(BitExp);
       FlipBit(Data, DeadBit[Bit]);
       CRC ^= ModeS_LongSyndrome[DeadBit[Bit]];
       uint8_t Err=CheckLongPacket(Data, CRC);                         // check the CRC and ev. correct a single bit
       if(Err!=0xFF) return DeadBits+Err; // CSB(GrayIdx)+Err;         // if success then return total numbe>
       PrevGrayIdx=GrayIdx; }
     uint8_t FlipBitIdx = DeadBit[DeadBits-1];
     FlipBit(Data, FlipBitIdx);
     CRC ^= ModeS_LongSyndrome[FlipBitIdx];
     return 0xFF; }

   uint8_t ProcessShortPkt(uint32_t &Addr, uint8_t *Data, uint8_t *Dead, float RSSI, uint32_t msTime)
   { Addr=0;
     uint8_t DeadBit[8];
     uint8_t DeadBits=IndexDeadBits(DeadBit, Dead, 7);
     uint32_t CRC = ADSB_Packet::checkPI(Data, 7);
     uint8_t CorrBits = CorrectShortPkt(Data, CRC, DeadBit, DeadBits);
     if(CorrBits==0xFF) return CorrBits;
     uint8_t DF=Data[0]>>3;
     if(DF==11)
     { Addr=ADSB_Packet::Pack3bytes(Data+1);
       if(CorrBits<=1)
       { ProcessAcft(Addr, Data, RSSI, msTime);
         ProcessRadar(CRC, msTime); }
     }
     else if(DF==0 || DF==4 || DF==5)
     { Addr=CRC;
       if(CorrBits<=1) ProcessAcft(Addr, Data, RSSI, msTime); }
     return CorrBits; }

   uint8_t CorrectShortPkt(uint8_t *Data, uint32_t &CRC, const uint8_t *DeadBit, uint8_t DeadBits)
   { uint8_t Err=CheckShortPacket(Data, CRC); if(Err!=0xFF) return DeadBits+Err; // if CRC syndrome already zero then we are>
     if(DeadBits==0) return 0xFF;
     uint8_t Loops = 1<<DeadBits; uint8_t PrevGrayIdx=0;
     for(uint8_t Idx=1; Idx<Loops; Idx++)                              // loop through all combination of bad bit flips
     { uint8_t GrayIdx= Idx ^ (Idx>>1);                                // use Gray code to change flip just one bit at a time
       uint8_t BitExp = GrayIdx^PrevGrayIdx;
       uint8_t Bit = CTZ(BitExp);
       FlipBit(Data, DeadBit[Bit]);
       CRC ^= ModeS_ShortSyndrome[DeadBit[Bit]];
       uint8_t Err=CheckShortPacket(Data, CRC);                         // check the CRC and ev. correct a single bit
       if(Err!=0xFF) return DeadBits+Err; // CSB(GrayIdx)+Err;         // if success then return total numbe>
       PrevGrayIdx=GrayIdx; }
     uint8_t FlipBitIdx = DeadBit[DeadBits-1];
     FlipBit(Data, FlipBitIdx);
     CRC ^= ModeS_ShortSyndrome[FlipBitIdx];
     return 0xFF; }

   uint8_t CheckShortPacket(uint8_t *Data, uint32_t &CRC)
   { uint8_t DF=Data[0]>>3;
     if(DF>11) return 0xFF;                                              //
     if(DF==11)                                                          // for DF11
     { if((CRC&0xFFFF80)==0x000000) return 0;                            // if CRC is zero then no corrections
       else return 0xFF;                                                 // otherwise give up
     }
     else if(DF==0 || DF==4 || DF==5)                                    // for DF0/4/5 the CRC output must be an ICAO
     { return FindAcftData(CRC)?0:0xFF; }
     return 0xFF; }

   static uint8_t IndexDeadBits(uint8_t *DeadBit, const uint8_t *Err, uint8_t Bytes)
   { uint8_t DeadIdx=0;
     uint8_t BitIdx=0;
     for(uint8_t Idx=0; Idx<Bytes; Idx++)                       // loop over dead bit mask bytes
     { uint8_t Byte=Err[Idx]; if(Byte==0) { BitIdx+=8; continue; } // skip zero bytes right away
       for( uint8_t Bits=8; ; )                                 // for non-zero bytes
       { if(Byte==0) { BitIdx+=Bits; break; }
         uint8_t Skip=CLZ(Byte);                                // number of leading zeros
         BitIdx+=Skip;
         DeadBit[DeadIdx++]=BitIdx;                             // record this dead bit
         BitIdx++; Byte<<=Skip+1; Bits-=Skip+1; }                         // skip past this dead bit
     }
     return DeadIdx; }                                          // return number of dead bits

   static void FlipBit(uint8_t *Data, uint8_t Bit)              // flip a single bit of the packet, for error correction
   { uint8_t Idx=Bit>>3; Bit=(Bit&7)^7;
     uint8_t Mask = 1<<Bit;
     Data[Idx]^=Mask; }

   inline static uint8_t CLZ(uint8_t Byte) // { return CLZlookup[Byte]; }         // Count Leading Zero's
   { if(Byte==0) return 8;
     return __builtin_clz(Byte)-24; } // this is tricky: we don't really know how many bits the __builtin_clz takes

   inline static uint8_t CTZ(uint8_t Byte) // { return CTZlookup[Byte]; }         // Count Trailing Zero's
   { if(Byte==0) return 8;
     return __builtin_ctz(Byte); }

} ;

// =========================================================================================================
