#pragma once

#include <stdio.h>
#include <stdint.h>

class __attribute__((packed, aligned(4))) DDB_Acft
{ public:
   uint32_t ID;
   char Call[8];
   char Tail[3];
   union
   { uint8_t Flags;
     struct
     { bool Ident :1;
       //
     } __attribute__((packed)) ;
   } ;

  public:
   DDB_Acft() { ID=0; Call[0]=0; Tail[0]=0; Flags=0; }

} ;


