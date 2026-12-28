#ifndef TX_BACKPACK_CONNECTOR_H
#define TX_BACKPACK_CONNECTOR_H

#include "CRSFConnector.h"

/**
 * Connects the TX backpack UART to the CRSF router, so a handset Lua script
 * and a CRSF-capable backpack can exchange extended frames.
 *
 * Only active when the target has a backpack and Backpack is enabled.
 * MSP traffic on the same UART is unchanged.
 */
class TXBackpackConnector final : public CRSFConnector
{
public:
    static bool isEnabled();

    void forwardMessage(const crsf_header_t *message) override;

    /**
     * Feed one byte received from the backpack UART.
     * Call this only while no MSP packet is being received.
     *
     * @return true if the byte was taken as part of a CRSF frame
     */
    bool processByte(uint8_t data);

private:
    uint8_t rxBuffer[CRSF_MAX_PACKET_LEN] {};
    uint8_t rxPosition = 0;
};

#endif // TX_BACKPACK_CONNECTOR_H
