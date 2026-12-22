#include "modbus_crc.hpp"

namespace modbus {

std::uint16_t crc16(const std::uint8_t* data, std::size_t length) noexcept {
    std::uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < length; ++i) {
        crc = static_cast<std::uint16_t>(crc ^ data[i]);
        for (int bit = 0; bit < 8; ++bit) {
            const bool lsb = (crc & 0x0001u) != 0;
            crc = static_cast<std::uint16_t>(crc >> 1);
            if (lsb) {
                crc = static_cast<std::uint16_t>(crc ^ 0xA001u);
            }
        }
    }
    return crc;
}

std::uint16_t crc16(const std::vector<std::uint8_t>& data) noexcept {
    return crc16(data.data(), data.size());
}

void appendCrc(std::vector<std::uint8_t>& frame) {
    const std::uint16_t crc = crc16(frame);
    frame.push_back(static_cast<std::uint8_t>(crc & 0xFFu));
    frame.push_back(static_cast<std::uint8_t>(crc >> 8));
}

bool verifyCrc(const std::vector<std::uint8_t>& frame) noexcept {
    if (frame.size() < 3) {
        return false;
    }
    const std::size_t payload = frame.size() - 2;
    const auto received = static_cast<std::uint16_t>(
        frame[payload] | (frame[payload + 1] << 8));
    return crc16(frame.data(), payload) == received;
}

}  // namespace modbus