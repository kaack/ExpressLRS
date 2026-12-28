#include "TXBackpackConnector.h"

#include "CRSFRouter.h"
#include "common.h"
#include "config.h"
#include "options.h"

extern Stream *BackpackOrLogStrm;
extern Stream *TxUSB;

bool TXBackpackConnector::isEnabled()
{
    // Modules with the backpack on UART0 share it with USB, which TXUSBConnector does not write to either
    return OPT_USE_TX_BACKPACK
        && !firmwareOptions.is_airport
        && BackpackOrLogStrm != nullptr
        && BackpackOrLogStrm != TxUSB
        && !config.GetBackpackDisable()
        && config.GetLinkMode() != TX_MAVLINK_MODE;
}

void TXBackpackConnector::forwardMessage(const crsf_header_t *message)
{
    // Only extended frames, the backpack has no use for the periodic telemetry
    if (message->type < CRSF_FRAMETYPE_DEVICE_PING || !isEnabled())
    {
        return;
    }
    const size_t length = message->frame_size + CRSF_FRAME_NOT_COUNTED_BYTES;
    if (length <= CRSF_MAX_PACKET_LEN)
    {
        BackpackOrLogStrm->write((const uint8_t *)message, length);
    }
}

static bool isSyncByte(const uint8_t data)
{
    return data == CRSF_SYNC_BYTE || data == CRSF_ADDRESS_RADIO_TRANSMITTER || data == CRSF_ADDRESS_CRSF_RECEIVER;
}

/**
 * The backpack may only talk to the handset side. It must never be able to send
 * channels, or commands such as bind or model select, to the TX module itself.
 */
static bool isAllowedFromBackpack(const crsf_header_t *message)
{
    if (message->type == CRSF_FRAMETYPE_HEARTBEAT)
    {
        // Lets the router learn the backpack's address before the handset sends to it
        return message->frame_size >= 4;
    }
    if (message->type < CRSF_FRAMETYPE_DEVICE_PING || message->frame_size < CRSF_FRAME_LENGTH_EXT_TYPE_CRC)
    {
        return false;
    }
    const crsf_addr_e dest = ((const crsf_ext_header_t *)message)->dest_addr;
    return dest == CRSF_ADDRESS_RADIO_TRANSMITTER || dest == CRSF_ADDRESS_ELRS_LUA;
}

bool TXBackpackConnector::processByte(const uint8_t data)
{
    if (rxPosition == 0)
    {
        if (!isSyncByte(data) || !isEnabled())
        {
            return false;
        }
        rxBuffer[rxPosition++] = data;
        return true;
    }

    rxBuffer[rxPosition++] = data;
    if (rxPosition == 2)
    {
        if (data < CRSF_MIN_PACKET_LEN - CRSF_FRAME_NOT_COUNTED_BYTES || data > CRSF_MAX_PACKET_LEN - CRSF_FRAME_NOT_COUNTED_BYTES)
        {
            rxPosition = 0;
        }
        return true;
    }

    const uint8_t totalLength = rxBuffer[CRSF_TELEMETRY_LENGTH_INDEX] + CRSF_FRAME_NOT_COUNTED_BYTES;
    if (rxPosition < totalLength)
    {
        return true;
    }

    rxPosition = 0;
    const auto message = (const crsf_header_t *)rxBuffer;
    const uint8_t crc = crsfRouter.crsf_crc.calc(&rxBuffer[CRSF_TELEMETRY_TYPE_INDEX], totalLength - 3);
    if (crc == rxBuffer[totalLength - 1] && isAllowedFromBackpack(message) && isEnabled())
    {
        crsfRouter.processMessage(this, message);
    }
    return true;
}
