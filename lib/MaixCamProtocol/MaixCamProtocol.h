#ifndef MAIXCAM_PROTOCOL_H
#define MAIXCAM_PROTOCOL_H

#include <Arduino.h>


const int MAIXCAM_RX_PIN = 13; // Uno D2 <- MaixCam TX
const int MAIXCAM_TX_PIN = 5; // 占位


// 单帧有效报文数据：class_id,center_x
struct MaixCamPacket {
  int classId;
  int centerX;
};

// 串口解析结果：无数据/有效帧/格式错误
enum MaixCamParseResult {
  MAIXCAM_NO_DATA = 0,
  MAIXCAM_VALID_PACKET,
  MAIXCAM_INVALID_PACKET
};

class MaixCamProtocol {
public:
  MaixCamProtocol();
  // 从串口流读取一行并解析，行结束符为\n，兼容\r\n
  MaixCamParseResult readPacket(Stream &stream, MaixCamPacket &packet);

private:
  // 小缓冲区按字符累积一行报文
  char rxBuf[32];
  uint8_t idx;
};

#endif
