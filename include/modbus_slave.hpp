#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace modbus {

using Frame = std::vector<std::uint8_t>;

constexpr std::uint8_t kBroadcastId = 0;
constexpr std::uint8_t kReadHoldingRegisters = 0x03;
constexpr std::uint8_t kWriteSingleRegister = 0x06;

enum class ExceptionCode : std::uint8_t {
    IllegalFunction = 0x01,
    IllegalDataAddress = 0x02,
    IllegalDataValue = 0x03
};

enum class Status {
    Ok,
    Exception,
    Broadcast,
    InvalidLength,
    BadCrc,
    WrongSlaveId
};

// Virtual VFD register map (holding registers).
enum Register : std::uint16_t {
    DriveStatus = 0,        // 0 = stopped, 1 = running (read-only)
    MotorFrequency = 1,     // 0.01 Hz units (read-only)
    FaultCode = 2,          // 0 = no fault (read-only)
    FrequencySetpoint = 3,  // 0.01 Hz units (read/write)
    RegisterCount = 4
};

constexpr std::uint16_t kMaxSetpoint = 5000;  // 50.00 Hz

struct ProcessResult {
    Status status;
    Frame response;  // Empty when the slave must stay silent.
};

class Slave {
public:
    explicit Slave(std::uint8_t id);

    ProcessResult process(const Frame& request);
    std::optional<std::uint16_t> readRegister(std::uint16_t address) const;

private:
    ProcessResult readHolding(std::uint16_t address, std::uint16_t quantity) const;
    ProcessResult writeSingle(const Frame& request, std::uint16_t address,
                              std::uint16_t value);
    ProcessResult exception(std::uint8_t function, ExceptionCode code) const;

    std::uint8_t id_;
    std::array<std::uint16_t, RegisterCount> registers_{};
};

Frame buildReadRequest(std::uint8_t slaveId, std::uint16_t address,
                       std::uint16_t quantity);
Frame buildWriteRequest(std::uint8_t slaveId, std::uint16_t address,
                        std::uint16_t value);

// Master-side decoder for a normal 0x03 response.
std::optional<std::vector<std::uint16_t>> parseReadResponse(
    const Frame& response, std::uint8_t slaveId);

std::string toHex(const Frame& frame);
const char* toString(Status status) noexcept;

}  // namespace modbus