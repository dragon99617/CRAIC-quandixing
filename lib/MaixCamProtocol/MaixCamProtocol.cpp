#include "MaixCamProtocol.h"

MaixCamProtocol::MaixCamProtocol() : idx(0) {
  rxBuf[0] = '\0';
}

MaixCamParseResult MaixCamProtocol::readPacket(Stream &stream, MaixCamPacket &packet) {
  // 尽可能把当前串口缓冲区消费干净
  while (stream.available() > 0) {
    char c = (char)stream.read();
    if (c == '\r') {
      continue;
    }

    if (c == '\n') {
      // 一行结束，尝试按 "class_id,center_x" 解析
      rxBuf[idx] = '\0';
      idx = 0;

       //Serial.print("[MAIX RX] line=\"");
       //Serial.print(rxBuf);
       //Serial.println("\"");

      int classId = 0;
      int centerX = 0;
      if (sscanf(rxBuf, "%d,%d", &classId, &centerX) == 2) {
        packet.classId = classId;
        packet.centerX = centerX;
         //Serial.print("[MAIX OK] classId=");
         //Serial.print(packet.classId);
         //Serial.print(" centerX=");
         //Serial.println(packet.centerX);
        return MAIXCAM_VALID_PACKET;
      }
       //Serial.println("[MAIX ERR] invalid packet format");
      return MAIXCAM_INVALID_PACKET;
    }

    if (idx < sizeof(rxBuf) - 1) {
      rxBuf[idx++] = c;
    } else {
      // 超长包直接丢弃，避免污染下一帧
      idx = 0;
       //Serial.println("[MAIX ERR] receive buffer overflow");
    }
  }

  return MAIXCAM_NO_DATA;
}
