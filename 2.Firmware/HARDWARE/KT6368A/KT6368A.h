#ifndef __KT6368A_H
#define __KT6368A_H

#include "stm32f4xx.h"

typedef enum
{
    KT6368A_Absent,
    KT6368A_Ready,
    KT6368A_Renamed,
    KT6368A_RenameFailed
} KT6368A_State;

KT6368A_State KT6368A_Begin(void);
const char*   KT6368A_GetBleName(void);
const char*   KT6368A_GetSppName(void);
uint8_t       KT6368A_IsLinked(void);
const char*   KT6368A_StateText(KT6368A_State state);

#endif
