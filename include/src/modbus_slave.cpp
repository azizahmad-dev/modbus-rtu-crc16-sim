#include "modbus_slave.hpp"

#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "modbus_crc.hpp"

namespace modbus {
namespace {

void pushU16(Frame& frame, std::uint16_t value) {
    frame.push_back(static_cast<std::uint8_t>(value >> 8));
    frame.push_back(static_cast<std::uint8_t>(value & 0xFFu));
}

std::uint16_t readU16(const Frame& frame, std::size_t offset) {
    return static_cast<std::uint16_t>((frame[offset] << 8) | frame[offset + 1]);
}

Frame buildRequest(std::uint8_t slaveId, std::uint8_t function,
                   std::uint16_t first, std::uint16_t second) {
    Frame frame{slaveId, function};
    pushU16(frame, first);
    pushU16(frame, second);
    appendCrc(frame);
    return frame;
}

}  // namespace

Slave::Slave(std::uint8_t id) : id_(id) {
    if (id == kBroadcastId || id > 247) {
        throw std::invalid_argument("slave ID must be 1..247");
    }
}

ProcessResult Slave::process(const Frame& request) {
    if (request.size() < 4 || request.size() > 256) {
        return {Status::InvalidLength, {}};
    }
    if (!verifyCrc(request)) {
        return {Status::BadCrc, {}};
    }
    const std::uint8_t target = request[0];
    if (target != id_ && target != kBroadcastId) {
        return {Status::WrongSlaveId, {}};
    }

    const std::uint8_t function = request[1];
    ProcessResult result{Status::Ok, {}};

    if (function != kReadHoldingRegisters && function != kWriteSingleRegister) {
        result = exception(function, ExceptionCode::IllegalFunction);
    } else if (request.size() != 8) {
        return {Status::InvalidLength, {}};
    } else {
        const std::uint16_t address = readU16(request, 2);
        const std::uint16_t data = readU16(request, 4);
        result = function == kReadHoldingRegisters
                     ? readHolding(address, data)
                     : writeSingle(request, address, data);
    }

    if (target == kBroadcastId) {
        return {Status::Broadcast, {}};
    }
    return result;
}

std::optional<std::uint16_t> Slave::readRegister(std::uint16_t address) const {
    if (address >= RegisterCount) {
        return std::nullopt;
    }
    return registers_[address];
}

ProcessResult Slave::readHolding(std::uint16_t address,
                                 std::uint16_t quantity) const {
    if (quantity == 0 || quantity > 125) {
        return exception(kReadHoldingRegisters, ExceptionCode::IllegalDataValue);
    }
    // 32-bit sum prevents 16-bit wrap-around from bypassing the check.
    if (static_cast<std::uint32_t>(address) + quantity > RegisterCount) {
        return exception(kReadHoldingRegisters, ExceptionCode::IllegalDataAddress);
    }

    Frame response{id_, kReadHoldingRegisters,
                   static_cast<std::uint8_t>(quantity * 2)};
    for (std::uint16_t i = 0; i < quantity; ++i) {
        pushU16(response, registers_[static_cast<std::size_t>(address) + i]);
    }
    appendCrc(response);
    return {Status::Ok, response};
}

ProcessResult Slave::writeSingle(const Frame& request, std::uint16_t address,
                                 std::uint16_t value) {
    if (address != FrequencySetpoint) {
        return exception(kWriteSingleRegister, ExceptionCode::IllegalDataAddress);
    }
    if (value > kMaxSetpoint) {
        return exception(kWriteSingleRegister, ExceptionCode::IllegalDataValue);
    }

    registers_[FrequencySetpoint] = value;
    // Simulation simplification: the drive reaches the setpoint instantly.
    registers_[MotorFrequency] = value;
    registers_[DriveStatus] = value > 0 ? 1 : 0;

    return {Status::Ok, request};  // 0x06 echoes the request.
}

ProcessResult Slave::exception(std::uint8_t function, ExceptionCode code) const {
    Frame response{id_, static_cast<std::uint8_t>(function | 0x80u),
                   static_cast<std::uint8_t>(code)};
    appendCrc(response);
    return {Status::Exception, response};
}

Frame buildReadRequest(std::uint8_t slaveId, std::uint16_t address,
                       std::uint16_t quantity) {
    return buildRequest(slaveId, kReadHoldingRegisters, address, quantity);
}

Frame buildWriteRequest(std::uint8_t slaveId, std::uint16_t address,
                        std::uint16_t value) {
    return buildRequest(slaveId, kWriteSingleRegister, address, value);
}

std::optional<std::vector<std::uint16_t>> parseReadResponse(
    const Frame& response, std::uint8_t slaveId) {
    if (response.size() < 7 || !verifyCrc(response) ||
        response[0] != slaveId || response[1] != kReadHoldingRegisters) {
        return std::nullopt;
    }
    const std::size_t byteCount = response[2];
    if (byteCount % 2 != 0 || byteCount + 5 != response.size()) {
        return std::nullopt;
    }
    std::vector<std::uint16_t> values;
    for (std::size_t i = 0; i < byteCount; i += 2) {
        values.push_back(readU16(response, 3 + i));
    }
    return values;
}

std::string toHex(const Frame& frame) {
    std::ostringstream out;
    out << std::hex << std::uppercase << std::setfill('0');
    for (std::size_t i = 0; i < frame.size(); ++i) {
        if (i != 0) {
            out << ' ';
        }
        out << std::setw(2) << static_cast<int>(frame[i]);
    }
    return out.str();
}

const char* toString(Status status) noexcept {
    switch (status) {
        case Status::Ok: return "OK";
        case Status::Exception: return "EXCEPTION";
        case Status::Broadcast: return "BROADCAST";
        case Status::InvalidLength: return "REJECTED (invalid length)";
        case Status::BadCrc: return "REJECTED (bad CRC)";
        case Status::WrongSlaveId: return "IGNORED (wrong slave ID)";
    }
    return "UNKNOWN";
}

}  // namespace modbus