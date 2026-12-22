#include <iomanip>
#include <iostream>
#include <string>

#include "modbus_slave.hpp"

namespace {

modbus::ProcessResult exchange(modbus::Slave& slave, const std::string& title,
                               const modbus::Frame& request) {
    const auto result = slave.process(request);
    std::cout << title << '\n'
              << "  TX: " << modbus::toHex(request) << '\n'
              << "  RX: "
              << (result.response.empty() ? std::string("(no response)")
                                          : modbus::toHex(result.response))
              << '\n'
              << "  Status: " << modbus::toString(result.status) << '\n';
    return result;
}

void printHz(std::uint16_t raw) {
    std::cout << raw / 100 << '.' << std::setw(2) << std::setfill('0')
              << raw % 100 << " Hz";
}

}  // namespace

int main() {
    using namespace modbus;
    constexpr std::uint8_t id = 1;
    Slave drive(id);

    const Frame write = buildWriteRequest(id, FrequencySetpoint, 4500);
    exchange(drive, "[1] Write setpoint = 45.00 Hz (0x06)", write);

    const auto read = exchange(drive, "[2] Read 4 holding registers (0x03)",
                               buildReadRequest(id, DriveStatus, RegisterCount));
    const auto values = parseReadResponse(read.response, id);
    if (!values || values->size() != RegisterCount) {
        std::cerr << "Failed to decode read response\n";
        return 1;
    }
    std::cout << "  Decoded: status=" << (*values)[DriveStatus] << ", freq=";
    printHz((*values)[MotorFrequency]);
    std::cout << ", fault=" << (*values)[FaultCode] << ", setpoint=";
    printHz((*values)[FrequencySetpoint]);
    std::cout << '\n';

    Frame corrupted = write;
    corrupted[5] ^= 0x01;  // Single-bit line error.
    exchange(drive, "[3] Corrupted write frame", corrupted);

    exchange(drive, "[4] Read out-of-range address 0x0010",
             buildReadRequest(id, 0x0010, 1));
    exchange(drive, "[5] Write out-of-range address 0x0010",
             buildWriteRequest(id, 0x0010, 1));
    return 0;
}