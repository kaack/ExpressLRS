#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <unity.h>

#include "targets.h"
#include "common.h"
#include "config.h"
#include "options.h"
#include "CRSFRouter.h"
#include "msp.h"
#include "../test_msp/mock_serial.h"

uint32_t ChannelData[CRSF_NUM_CHANNELS];
CRSFRouter crsfRouter;
firmware_options_t firmwareOptions = {};
Stream *BackpackOrLogStrm = nullptr;
Stream *TxUSB = nullptr;

// The connector only reads these from the target and config
static bool fakeUseTxBackpack = true;
static struct
{
    bool backpackDisable = false;
    uint8_t linkMode = TX_NORMAL_MODE;

    bool GetBackpackDisable() const { return backpackDisable; }
    uint8_t GetLinkMode() const { return linkMode; }
} fakeConfig;

#undef OPT_USE_TX_BACKPACK
#define OPT_USE_TX_BACKPACK fakeUseTxBackpack
#define config fakeConfig
#include "../../lib/tx-crsf/TXBackpackConnector.cpp"
#undef config
#undef OPT_USE_TX_BACKPACK

namespace
{
constexpr auto BACKPACK_ADDRESS = (crsf_addr_e)0xCE;

class RecordingConnector final : public CRSFConnector
{
public:
    explicit RecordingConnector(const crsf_addr_e address)
    {
        addDevice(address);
    }

    void forwardMessage(const crsf_header_t *message) override
    {
        const uint8_t *data = (const uint8_t *)message;
        frames.emplace_back(data, data + message->frame_size + CRSF_FRAME_NOT_COUNTED_BYTES);
    }

    std::vector<std::vector<uint8_t>> frames;
};

// Stands in for the TX module itself (TXModuleEndpoint)
class RecordingEndpoint final : public CRSFEndpoint
{
public:
    RecordingEndpoint() : CRSFEndpoint(CRSF_ADDRESS_CRSF_TRANSMITTER) {}

    bool handleRaw(const CRSFConnector *connector, const crsf_header_t *message) override
    {
        rawCount++;
        return false;
    }

    void handleMessage(const crsf_header_t *message) override
    {
        messageCount++;
    }

    int rawCount = 0;
    int messageCount = 0;
};

std::vector<uint8_t> extendedFrame(const uint8_t sync, const crsf_frame_type_e type, const crsf_addr_e dest, const crsf_addr_e orig, const std::vector<uint8_t> &payload)
{
    const uint8_t frameSize = payload.size() + CRSF_FRAME_LENGTH_EXT_TYPE_CRC;
    std::vector<uint8_t> frame = {sync, frameSize, type, dest, orig};
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(crsfRouter.crsf_crc.calc(&frame[CRSF_TELEMETRY_TYPE_INDEX], frameSize - 1));
    return frame;
}

std::vector<uint8_t> simpleFrame(const crsf_frame_type_e type, const std::vector<uint8_t> &payload)
{
    const uint8_t frameSize = payload.size() + 2;
    std::vector<uint8_t> frame = {CRSF_SYNC_BYTE, frameSize, type};
    frame.insert(frame.end(), payload.begin(), payload.end());
    frame.push_back(crsfRouter.crsf_crc.calc(&frame[CRSF_TELEMETRY_TYPE_INDEX], frameSize - 1));
    return frame;
}

std::vector<uint8_t> mspFrame(const uint16_t function, const std::vector<uint8_t> &payload)
{
    mspPacket_t packet;
    packet.reset();
    packet.makeResponse();
    packet.function = function;
    for (const uint8_t b : payload)
    {
        packet.addByte(b);
    }
    std::string out;
    StringStream stream(out);
    MSP::sendPacket(&packet, &stream);
    return {out.begin(), out.end()};
}

std::vector<uint8_t> joined(std::initializer_list<std::vector<uint8_t>> parts)
{
    std::vector<uint8_t> out;
    for (const auto &part : parts)
    {
        out.insert(out.end(), part.begin(), part.end());
    }
    return out;
}

// A request from the handset Lua to the backpack
const std::vector<uint8_t> luaRequest = extendedFrame(CRSF_ADDRESS_CRSF_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, BACKPACK_ADDRESS, CRSF_ADDRESS_RADIO_TRANSMITTER, {'S', 0x12, 1, 1});
// The backpack's reply to the handset
const std::vector<uint8_t> backpackReply = extendedFrame(CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_ADDRESS_RADIO_TRANSMITTER, BACKPACK_ADDRESS, {'S', 0x10, 1, 0});
} // namespace

static std::string backpackOutput;
static std::string usbOutput;
static StringStream *backpackStream;
static StringStream *usbStream;
static MSP msp;
static std::vector<uint16_t> mspFunctions;
static TXBackpackConnector *backpack;
static RecordingConnector *handset;
static RecordingConnector *ota;
static RecordingEndpoint transmitter;

// Same byte handling as ParseMSPData() in tx_main.cpp
static void receiveFromBackpack(const std::vector<uint8_t> &bytes)
{
    for (const uint8_t b : bytes)
    {
        if (msp.isIdle() && backpack->processByte(b))
        {
            continue;
        }
        if (msp.processReceivedByte(b))
        {
            mspFunctions.push_back(msp.getReceivedPacket()->function);
            msp.markPacketReceived();
        }
    }
}

static void sendFromHandset(const std::vector<uint8_t> &frame)
{
    crsfRouter.processMessage(handset, (const crsf_header_t *)frame.data());
}

void setUp()
{
    fakeUseTxBackpack = true;
    fakeConfig.backpackDisable = false;
    fakeConfig.linkMode = TX_NORMAL_MODE;
    firmwareOptions.is_airport = false;

    backpackOutput.clear();
    usbOutput.clear();
    backpackStream = new StringStream(backpackOutput);
    usbStream = new StringStream(usbOutput);
    BackpackOrLogStrm = backpackStream;
    TxUSB = usbStream;

    msp.markPacketReceived();
    mspFunctions.clear();

    backpack = new TXBackpackConnector();
    handset = new RecordingConnector(CRSF_ADDRESS_RADIO_TRANSMITTER);
    ota = new RecordingConnector(CRSF_ADDRESS_CRSF_RECEIVER);
    transmitter.rawCount = 0;
    transmitter.messageCount = 0;
    crsfRouter.addConnector(backpack);
    crsfRouter.addConnector(handset);
    crsfRouter.addConnector(ota);
}

void tearDown()
{
    crsfRouter.removeConnector(backpack);
    crsfRouter.removeConnector(handset);
    crsfRouter.removeConnector(ota);
    delete backpack;
    delete handset;
    delete ota;
    delete backpackStream;
    delete usbStream;
    BackpackOrLogStrm = nullptr;
    TxUSB = nullptr;
}

void test_disabled_unless_backpack_is_enabled()
{
    TEST_ASSERT_TRUE(TXBackpackConnector::isEnabled());

    fakeConfig.backpackDisable = true;
    TEST_ASSERT_FALSE(TXBackpackConnector::isEnabled());
    fakeConfig.backpackDisable = false;

    fakeUseTxBackpack = false;
    TEST_ASSERT_FALSE(TXBackpackConnector::isEnabled());
    fakeUseTxBackpack = true;

    fakeConfig.linkMode = TX_MAVLINK_MODE;
    TEST_ASSERT_FALSE(TXBackpackConnector::isEnabled());
    fakeConfig.linkMode = TX_NORMAL_MODE;

    firmwareOptions.is_airport = true;
    TEST_ASSERT_FALSE(TXBackpackConnector::isEnabled());
    firmwareOptions.is_airport = false;

    TxUSB = BackpackOrLogStrm; // backpack shares UART0 with USB
    TEST_ASSERT_FALSE(TXBackpackConnector::isEnabled());
}

void test_backpack_off_sends_nothing_and_ignores_crsf_but_keeps_msp()
{
    fakeConfig.backpackDisable = true;

    sendFromHandset(luaRequest);
    TEST_ASSERT_EQUAL_UINT(0, backpackOutput.size());

    receiveFromBackpack(joined({backpackReply, mspFrame(0x0010, {'1'})}));
    TEST_ASSERT_EQUAL_UINT(0, handset->frames.size());
    TEST_ASSERT_EQUAL_UINT(1, mspFunctions.size());
}

void test_sends_extended_frames_but_not_telemetry()
{
    const auto linkStats = simpleFrame(CRSF_FRAMETYPE_LINK_STATISTICS, {10, 20, 99, 5, 0, 2, 4, 0, 0, 0});
    crsfRouter.processMessage(ota, (const crsf_header_t *)linkStats.data());
    TEST_ASSERT_EQUAL_UINT(0, backpackOutput.size());

    sendFromHandset(luaRequest);
    TEST_ASSERT_EQUAL_UINT(luaRequest.size(), backpackOutput.size());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(luaRequest.data(), (const uint8_t *)backpackOutput.data(), luaRequest.size());
}

void test_reply_goes_to_handset_and_router_learns_backpack_address()
{
    receiveFromBackpack(backpackReply);

    TEST_ASSERT_EQUAL_UINT(1, handset->frames.size());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(backpackReply.data(), handset->frames[0].data(), backpackReply.size());
    TEST_ASSERT_EQUAL_UINT(0, ota->frames.size());
    TEST_ASSERT_TRUE(backpack->forwardsTo(BACKPACK_ADDRESS));

    // Once learned, requests for the backpack go only to the backpack
    sendFromHandset(luaRequest);
    TEST_ASSERT_EQUAL_UINT(luaRequest.size(), backpackOutput.size());
    TEST_ASSERT_EQUAL_UINT(0, ota->frames.size());
}

void test_heartbeat_teaches_address_before_first_request()
{
    receiveFromBackpack(simpleFrame(CRSF_FRAMETYPE_HEARTBEAT, {0x00, BACKPACK_ADDRESS}));
    TEST_ASSERT_TRUE(backpack->forwardsTo(BACKPACK_ADDRESS));

    sendFromHandset(luaRequest);
    TEST_ASSERT_EQUAL_UINT(luaRequest.size(), backpackOutput.size());
    TEST_ASSERT_EQUAL_UINT(0, ota->frames.size());
}

void test_backpack_cannot_send_channels_or_commands_to_the_tx()
{
    const auto channels = simpleFrame(CRSF_FRAMETYPE_RC_CHANNELS_PACKED, std::vector<uint8_t>(22, 0x55));
    const auto bind = extendedFrame(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_CRSF_TRANSMITTER, BACKPACK_ADDRESS, {CRSF_COMMAND_SUBCMD_RX, CRSF_COMMAND_SUBCMD_RX_BIND});
    const auto broadcastBind = extendedFrame(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_BROADCAST, BACKPACK_ADDRESS, {CRSF_COMMAND_SUBCMD_RX, CRSF_COMMAND_SUBCMD_RX_BIND});
    const auto modelSelect = extendedFrame(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_COMMAND, CRSF_ADDRESS_CRSF_TRANSMITTER, BACKPACK_ADDRESS, {CRSF_COMMAND_SUBCMD_RX, CRSF_COMMAND_MODEL_SELECT_ID, 3});
    const auto toReceiver = extendedFrame(CRSF_SYNC_BYTE, CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_ADDRESS_CRSF_RECEIVER, BACKPACK_ADDRESS, {1, 2});

    receiveFromBackpack(joined({channels, bind, broadcastBind, modelSelect, toReceiver}));

    TEST_ASSERT_EQUAL_INT(0, transmitter.rawCount);
    TEST_ASSERT_EQUAL_INT(0, transmitter.messageCount);
    TEST_ASSERT_EQUAL_UINT(0, handset->frames.size());
    TEST_ASSERT_EQUAL_UINT(0, ota->frames.size());
}

void test_msp_and_crsf_bytes_inside_each_other_do_not_confuse_parsing()
{
    // MSP payload full of CRSF sync bytes, CRSF payload holding an MSP header
    const auto mspWithSyncBytes = mspFrame(0x000E, {CRSF_ADDRESS_RADIO_TRANSMITTER, 0x08, 0x2D, CRSF_SYNC_BYTE, CRSF_ADDRESS_CRSF_RECEIVER});
    const auto crsfWithMspHeader = extendedFrame(CRSF_ADDRESS_RADIO_TRANSMITTER, CRSF_FRAMETYPE_PARAMETER_WRITE, CRSF_ADDRESS_RADIO_TRANSMITTER, BACKPACK_ADDRESS, {'$', 'X', '>', 0, 0x10, 0});

    receiveFromBackpack(joined({mspWithSyncBytes, crsfWithMspHeader, mspFrame(0x0010, {'v'}), crsfWithMspHeader}));

    TEST_ASSERT_EQUAL_UINT(2, mspFunctions.size());
    TEST_ASSERT_EQUAL_UINT16(0x000E, mspFunctions[0]);
    TEST_ASSERT_EQUAL_UINT16(0x0010, mspFunctions[1]);
    TEST_ASSERT_EQUAL_UINT(2, handset->frames.size());
}

void test_recovers_after_bad_crc_and_bad_length()
{
    auto corrupt = backpackReply;
    corrupt.back() ^= 0xFF;
    const std::vector<uint8_t> badLength = {CRSF_SYNC_BYTE, 0xFF};

    receiveFromBackpack(joined({corrupt, badLength, mspFrame(0x0010, {'v'}), backpackReply}));

    TEST_ASSERT_EQUAL_UINT(1, mspFunctions.size());
    TEST_ASSERT_EQUAL_UINT(1, handset->frames.size());
}

int main()
{
    crsfRouter.addEndpoint(&transmitter);

    UNITY_BEGIN();
    RUN_TEST(test_disabled_unless_backpack_is_enabled);
    RUN_TEST(test_backpack_off_sends_nothing_and_ignores_crsf_but_keeps_msp);
    RUN_TEST(test_sends_extended_frames_but_not_telemetry);
    RUN_TEST(test_reply_goes_to_handset_and_router_learns_backpack_address);
    RUN_TEST(test_heartbeat_teaches_address_before_first_request);
    RUN_TEST(test_backpack_cannot_send_channels_or_commands_to_the_tx);
    RUN_TEST(test_msp_and_crsf_bytes_inside_each_other_do_not_confuse_parsing);
    RUN_TEST(test_recovers_after_bad_crc_and_bad_length);
    return UNITY_END();
}
