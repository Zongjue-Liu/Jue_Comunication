 #include "nhs_sentry_serial/protocol.hpp"

 
    //     HEAD | D_ADDR | ID | LEN | DATA | SUM_CHECK | ADD_CHECK
   // | 目标地址 | 包ID | 数据长度 | 负载数据 | 第一重校验 | 第二重校验
 namespace nhs_sentry_serial
  {

//从HEAD开始把每个字节累加到sum_check里面，每加一次再把当前sum_check累加到add_check,最后只取最低八位
//参考   HNU_NHS_SENTRY_UP/rm_communication/bubble_protocol/bubble_protocol/protocol.py:348 
Checksum calculateChecksum(const std::vector<uint8_t> & bytes)
  {
    uint16_t sum_check = 0;
    uint16_t add_check = 0;

    for (const auto byte : bytes) {
      sum_check += byte;
      add_check += sum_check;
    }

    return Checksum{
      static_cast<uint8_t>(sum_check & 0xFF),
      static_cast<uint8_t>(add_check & 0xFF)};
  }

  //依次放：HEAD,ADDRESS,ID,LEN,PAYLOED,最后校验并追加
  std::vector<uint8_t> packFrame(
    DeviceAddress address,
    PacketId id,
    const uint8_t * payload,
    uint8_t payload_len)
  {
    std::vector<uint8_t> frame;
    frame.reserve(static_cast<size_t>(payload_len) + 6);

    frame.push_back(HEAD);
    frame.push_back(static_cast<uint8_t>(address));
    frame.push_back(static_cast<uint8_t>(id));
    frame.push_back(payload_len);

    for (uint8_t i = 0; i < payload_len; ++i) {
      frame.push_back(payload[i]);
    }

    const auto checksum = calculateChecksum(frame);
    frame.push_back(checksum.sum_check);
    frame.push_back(checksum.add_check);

    return frame;
  }

  //检查长度。检查帧头，检查LEN是否和真实长度一致，重新算校验，最后对比最后两个字节
  bool verifyFrame(const std::vector<uint8_t> & frame)
  {
    if (frame.size() < 6) {
      return false;
    }

    if (frame[0] != HEAD) {
      return false;
    }

    const auto payload_len = frame[3];
    const auto expected_size = static_cast<size_t>(payload_len) + 6;
    if (frame.size() != expected_size) {
      return false;
    }

    std::vector<uint8_t> data_for_check(frame.begin(), frame.end() - 2);
    const auto checksum = calculateChecksum(data_for_check);

    return frame[frame.size() - 2] == checksum.sum_check &&
           frame[frame.size() - 1] == checksum.add_check;
  }

  }  // namespace nhs_sentry_serial