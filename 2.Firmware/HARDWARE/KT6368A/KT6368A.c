#include "KT6368A.h"
#include "usart.h"
#include "delay.h"

#include <stdio.h>
#include <string.h>

extern uint8_t USART6_Recive_flag;

static const uint32_t kUidBase = 0x1FFF7A10;
static const uint32_t kReplyTimeoutMs = 300;
static const uint32_t kProbeAttempts = 3;
static const uint32_t kProbeIntervalMs = 100;
static const uint32_t kRebootSettleMs = 1200;
static const uint8_t kNameVerifyAttempts = 3;
static const uint32_t kNameVerifyRetryMs = 200;
static const uint16_t kReplyLineBytes = 48;
static const uint16_t kBleNameBytes = 21;
static const uint16_t kSppNameBytes = 32;
static const uint16_t kNameCommandBytes = 40;
static const char kNamePrefix[] = "EasyFOC-";
static const char kBleSuffix[] = "-BLE";
static const char kSppSuffix[] = "-SPP";

static char bleName[kBleNameBytes + 1];
static char sppName[kSppNameBytes + 1];

static uint32_t readUidWord(uint8_t index)
{
    return *(volatile const uint32_t*)(kUidBase + (4u * index));
}

static uint32_t readUidTag(void)
{
    return readUidWord(0) ^ readUidWord(1) ^ readUidWord(2);
}

static void buildDeviceName(char* nameOut, uint16_t nameOutSize, const char* suffix)
{
    snprintf(nameOut, nameOutSize, "%s%08lX%s", kNamePrefix, (unsigned long)readUidTag(), suffix);
}

static void flushInput(void)
{
    while (USART_GetFlagStatus(USART6, USART_FLAG_RXNE) != RESET)
    {
        (void)USART_ReceiveData(USART6);
    }

    if (USART_GetFlagStatus(USART6, USART_FLAG_ORE) != RESET)
    {
        (void)USART_ReceiveData(USART6);
    }
}

static void enterAtMode(void)
{
    USART_ITConfig(USART6, USART_IT_RXNE, DISABLE);
    flushInput();
    USART6_RX_STA = 0;
    USART6_Recive_flag = 0;
}

static void leaveAtMode(void)
{
    flushInput();
    USART_ITConfig(USART6, USART_IT_RXNE, ENABLE);
}

static void sendCommand(const char* command)
{
    while (*command != '\0')
    {
        while (USART_GetFlagStatus(USART6, USART_FLAG_TXE) == RESET)
        {
        }

        USART_SendData(USART6, (uint8_t)*command);
        command++;
    }
}

static uint8_t readReplyLine(char* lineOut, uint16_t lineOutSize, uint32_t deadlineMs)
{
    uint16_t length = 0;

    while ((int32_t)(deadlineMs - millis()) > 0)
    {
        if (USART_GetFlagStatus(USART6, USART_FLAG_RXNE) == RESET)
        {
            continue;
        }

        char character = (char)USART_ReceiveData(USART6);

        if (character == '\n')
        {
            if (length == 0)
            {
                continue;
            }

            if (lineOut[length - 1] == '\r')
            {
                length--;
            }

            lineOut[length] = '\0';
            return 1;
        }

        if (length < (lineOutSize - 1))
        {
            lineOut[length] = character;
            length++;
        }
    }

    return 0;
}

static uint8_t readValue(const char* command, const char* valuePrefix, char* valueOut, uint16_t valueOutSize)
{
    char line[kReplyLineBytes];
    const uint16_t prefixBytes = (uint16_t)strlen(valuePrefix);
    const uint32_t deadlineMs = millis() + kReplyTimeoutMs;
    uint8_t isValueFound = 0;

    sendCommand(command);

    while (readReplyLine(line, (uint16_t)sizeof(line), deadlineMs) != 0)
    {
        if (strncmp(line, valuePrefix, prefixBytes) == 0)
        {
            strncpy(valueOut, line + prefixBytes, (size_t)(valueOutSize - 1));
            valueOut[valueOutSize - 1] = '\0';
            isValueFound = 1;
            continue;
        }

        if ((isValueFound != 0) && (strcmp(line, "OK") == 0))
        {
            break;
        }

        if (strncmp(line, "ER+", 3) == 0)
        {
            break;
        }
    }

    return isValueFound;
}

static uint8_t writeCommand(const char* command)
{
    char line[kReplyLineBytes];
    const uint32_t deadlineMs = millis() + kReplyTimeoutMs;
    uint8_t isAccepted = 0;

    sendCommand(command);

    while (readReplyLine(line, (uint16_t)sizeof(line), deadlineMs) != 0)
    {
        if (strcmp(line, "OK") == 0)
        {
            isAccepted = 1;
            break;
        }

        if (strncmp(line, "ER+", 3) == 0)
        {
            break;
        }
    }

    return isAccepted;
}

static uint8_t probeModule(void)
{
    char name[kBleNameBytes + 1];

    return readValue("AT+TM\r\n", "TM+", name, (uint16_t)sizeof(name));
}

static uint8_t readDeviceName(const char* queryCommand, const char* replyPrefix, char* nameOut, uint16_t nameOutSize)
{
    return readValue(queryCommand, replyPrefix, nameOut, nameOutSize);
}

static uint8_t hasExpectedName(const char* queryCommand, const char* replyPrefix, const char* expectedName)
{
    char currentName[kSppNameBytes + 1] = {0};

    return (readDeviceName(queryCommand, replyPrefix, currentName, (uint16_t)sizeof(currentName)) != 0) &&
           (strcmp(currentName, expectedName) == 0);
}

static uint8_t writeDeviceName(const char* commandPrefix, const char* name)
{
    char command[kNameCommandBytes];

    snprintf(command, sizeof(command), "%s%s\r\n", commandPrefix, name);

    return writeCommand(command);
}

static uint8_t waitForExpectedName(const char* queryCommand, const char* replyPrefix, const char* expectedName)
{
    uint8_t attempt;

    for (attempt = 0; attempt < kNameVerifyAttempts; attempt++)
    {
        if (hasExpectedName(queryCommand, replyPrefix, expectedName) != 0)
        {
            return 1;
        }

        delay_ms(kNameVerifyRetryMs);
    }

    return 0;
}

KT6368A_State KT6368A_Begin(void)
{
    uint8_t isPresent = 0;
    uint8_t attempt;
    uint8_t isRenameRequired = 0;

    enterAtMode();
    buildDeviceName(bleName, (uint16_t)sizeof(bleName), kBleSuffix);
    buildDeviceName(sppName, (uint16_t)sizeof(sppName), kSppSuffix);

    for (attempt = 0; (attempt < kProbeAttempts) && (isPresent == 0); attempt++)
    {
        isPresent = probeModule();

        if (isPresent == 0)
        {
            delay_ms(kProbeIntervalMs);
        }
    }

    if (isPresent == 0)
    {
        leaveAtMode();
        return KT6368A_Absent;
    }

    if (hasExpectedName("AT+TM\r\n", "TM+", bleName) == 0)
    {
        if (writeDeviceName("AT+BM", bleName) == 0)
        {
            leaveAtMode();
            return KT6368A_RenameFailed;
        }

        isRenameRequired = 1;
    }

    if (hasExpectedName("AT+TD\r\n", "TD+", sppName) == 0)
    {
        if (writeDeviceName("AT+BD", sppName) == 0)
        {
            leaveAtMode();
            return KT6368A_RenameFailed;
        }

        isRenameRequired = 1;
    }

    if (isRenameRequired == 0)
    {
        leaveAtMode();
        return KT6368A_Ready;
    }

    sendCommand("AT+CZ\r\n");
    delay_ms(kRebootSettleMs);

    if ((waitForExpectedName("AT+TM\r\n", "TM+", bleName) == 0) ||
        (waitForExpectedName("AT+TD\r\n", "TD+", sppName) == 0))
    {
        leaveAtMode();
        return KT6368A_RenameFailed;
    }

    leaveAtMode();
    return KT6368A_Renamed;
}

const char* KT6368A_GetBleName(void)
{
    return bleName;
}

const char* KT6368A_GetSppName(void)
{
    return sppName;
}

uint8_t KT6368A_IsLinked(void)
{
    return (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_8) == Bit_SET) ? 1 : 0;
}

const char* KT6368A_StateText(KT6368A_State state)
{
    switch (state)
    {
    case KT6368A_Absent:
        return "absent";
    case KT6368A_Ready:
        return "ready";
    case KT6368A_Renamed:
        return "renamed";
    case KT6368A_RenameFailed:
        return "rename-failed";
    default:
        return "unknown";
    }
}
