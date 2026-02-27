/*
  MSP.cpp

  Copyright (c) 2017, Fabrizio Di Vittorio (fdivitto2013@gmail.com)

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#include "MSP.h"

MSPBuffer::MSPBuffer() {
  reset();
}

void MSPBuffer::reset() {
  state_ = 0;
  messageID_ = 0;
  payloadSize_ = 0;
  payloadIndex_ = 0;
  v2_ = false;
  checksum_ = 0;
}

uint16_t     MSPBuffer::getMessageID() { return messageID_; }
const void* MSPBuffer::getPayload() { return payload_; }
uint16_t     MSPBuffer::getPayloadSize() { return payloadSize_; }

MSPBufferState MSPBuffer::addData(uint8_t c) {
  switch (state_) {
    case 0: // IDLE
      if (c == '$') state_ = 1;
      break;
    case 1: // HEADER_START
      if (c == 'M') { v2_ = false; state_ = 2; }
      else if (c == 'X') { v2_ = true; state_ = 2; }
      else state_ = 0;
      break;
    case 2: // HEADER_TYPE
      if (c == '<') state_ = 3;
      else if (c == '>') state_ = 3;
      else state_ = 0;
      break;
    case 3: // HEADER_DIRECTION / FLAG (V2)
      if (v2_) {
        checksum_ = 0; // V2 uses CRC8 DVB-S2
        checksum_ = crc8_dvb_s2(checksum_, c); // flag
        state_ = 10;
      } else {
        payloadSize_ = c;
        checksum_ = c;
        state_ = 4;
      }
      break;
    case 4: // V1: SIZE -> CMD
      messageID_ = c;
      checksum_ ^= c;
      payloadIndex_ = 0;
      if (payloadSize_ == 0) state_ = 6;
      else state_ = 5;
      break;
    case 10: // V2: CMD_LOW
      messageID_ = c;
      checksum_ = crc8_dvb_s2(checksum_, c);
      state_ = 11;
      break;
    case 11: // V2: CMD_HIGH
      messageID_ |= (c << 8);
      checksum_ = crc8_dvb_s2(checksum_, c);
      state_ = 12;
      break;
    case 12: // V2: SIZE_LOW
      payloadSize_ = c;
      checksum_ = crc8_dvb_s2(checksum_, c);
      state_ = 13;
      break;
    case 13: // V2: SIZE_HIGH
      // payloadSize_ is uint8_t in this class, V2 supports 16-bit.
      // For now, we only support up to 255 bytes as per payload_ buffer.
      checksum_ = crc8_dvb_s2(checksum_, c);
      payloadIndex_ = 0;
      if (payloadSize_ == 0) state_ = 6;
      else state_ = 5;
      break;
    case 5: // PAYLOAD (Shared)
      payload_[payloadIndex_++] = c;
      if (v2_) checksum_ = crc8_dvb_s2(checksum_, c);
      else checksum_ ^= c;
      if (payloadIndex_ == payloadSize_) state_ = 6;
      break;
    case 6: // CHECKSUM (Shared)
      if (checksum_ == c) return MSP_BUFFER_VALID;
      else return MSP_BUFFER_INVALID;
      break;
  }
  return MSP_BUFFER_INCOMPLETE;
}

uint16_t MSPBuffer::mkPkt(uint8_t *buf, uint16_t id, const void *payload, uint8_t len) {
  buf[0] = '$';
  buf[1] = 'M';
  buf[2] = '<';
  buf[3] = len;
  buf[4] = (uint8_t)id;
  uint8_t ck = len ^ (uint8_t)id;
  for (uint8_t i = 0; i < len; ++i) {
      buf[5 + i] = ((uint8_t *)payload)[i];
      ck ^= buf[5 + i];
  }
  buf[5 + len] = ck;
  return 6 + len;
}

uint8_t crc8_dvb_s2(uint8_t crc, uint8_t a) {
  crc ^= a;
  for (int ii = 0; ii < 8; ++ii) {
    if (crc & 0x80) crc = (crc << 1) ^ 0xD5;
    else crc = crc << 1;
  }
  return crc;
}
