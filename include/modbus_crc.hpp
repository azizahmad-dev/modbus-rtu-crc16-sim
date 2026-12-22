#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace modbus {

// CRC-16/MODBUS: reflected polynomial 0xA001, initial value 0xFFFF.
std::uint16_t crc16(const std::uint8_t* data, std::size_t length) noexcept;
std::uint16_t crc16(const std::vector<std::uint8_t>& data) noexcept;

// Appends the CRC, low byte first.
void appendCrc(std::vector<std::uint8_t>& frame);

// True if the last two bytes match the CRC of the preceding bytes.
bool verifyCrc(const std::vector<std::uint8_t>& frame) noexcept;

}  // namespace modbus