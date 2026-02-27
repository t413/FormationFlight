#include <gtest/gtest.h>
#include <MSP.h>

TEST(MSPBuffer, ParseV1Message) {
    MSPBuffer buffer;
    // MSP_RAW_GPS (106) with 1 byte payload (dummy)
    // $ M < size cmd payload checksum
    uint8_t data[] = {'$', 'M', '<', 0x01, 106, 0xAA, (uint8_t)(0x01 ^ 106 ^ 0xAA)};

    MSPBufferState state = MSP_BUFFER_INCOMPLETE;
    for (size_t i = 0; i < sizeof(data) - 1; i++) {
        state = buffer.addData(data[i]);
        EXPECT_EQ(state, MSP_BUFFER_INCOMPLETE);
    }

    state = buffer.addData(data[sizeof(data) - 1]);
    EXPECT_EQ(state, MSP_BUFFER_VALID);
    EXPECT_EQ(buffer.getMessageID(), 106);
    EXPECT_EQ(buffer.getPayloadSize(), 1);
    EXPECT_EQ(((uint8_t*)buffer.getPayload())[0], 0xAA);
}

TEST(MSPBuffer, ParseV2Message) {
    MSPBuffer buffer;
    // MSP2_SENSOR_GPS (0x1F03)
    // $ X < flag cmd_l cmd_h size_l size_h payload... checksum
    uint8_t payload = 0x55;
    uint8_t flag = 0x00;
    uint16_t cmd = 0x1F03;
    uint16_t size = 1;

    buffer.addData('$');
    buffer.addData('X');
    buffer.addData('<');
    buffer.addData(flag);
    buffer.addData(cmd & 0xFF);
    buffer.addData((cmd >> 8) & 0xFF);
    buffer.addData(size & 0xFF);
    buffer.addData((size >> 8) & 0xFF);
    buffer.addData(payload);

    // Calculate CRC8 DVB-S2 manually for the test
    uint8_t crc = 0;
    crc = crc8_dvb_s2(crc, flag);
    crc = crc8_dvb_s2(crc, cmd & 0xFF);
    crc = crc8_dvb_s2(crc, (cmd >> 8) & 0xFF);
    crc = crc8_dvb_s2(crc, size & 0xFF);
    crc = crc8_dvb_s2(crc, (size >> 8) & 0xFF);
    crc = crc8_dvb_s2(crc, payload);

    MSPBufferState state = buffer.addData(crc);
    EXPECT_EQ(state, MSP_BUFFER_VALID);
    EXPECT_EQ(buffer.getMessageID(), 0x1F03);
    EXPECT_EQ(((uint8_t*)buffer.getPayload())[0], 0x55);
}

TEST(MSPBuffer, InvalidChecksum) {
    MSPBuffer buffer;
    // $ M < size(0) cmd(101) checksum(101) -> send 102 instead
    buffer.addData('$');
    buffer.addData('M');
    buffer.addData('<');
    buffer.addData(0);
    buffer.addData(101);
    MSPBufferState state = buffer.addData(102);
    EXPECT_EQ(state, MSP_BUFFER_INVALID);
}

TEST(MSPBuffer, Reset) {
    MSPBuffer buffer;
    buffer.addData('$');
    buffer.addData('M');
    buffer.reset();

    // Should start over and look for '$'
    EXPECT_EQ(buffer.addData('$'), MSP_BUFFER_INCOMPLETE);
    EXPECT_EQ(buffer.addData('M'), MSP_BUFFER_INCOMPLETE);
}
