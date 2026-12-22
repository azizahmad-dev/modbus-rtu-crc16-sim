#undef NDEBUG  // Keep asserts active in Release builds.
#include <cassert>
#include <iostream>
#include <string>

#include "modbus_crc.hpp"
#include "modbus_slave.hpp"

using namespace modbus;

namespace {

Frame withCrc(Frame frame) {
    appendCrc(frame);
    return frame;
}

void testCrcVectors() {
    const std::string check = "123456789";
    assert(crc16(Frame(check.begin(), check.end())) == 0x4B37);
    assert(crc16(Frame{}) == 0xFFFF);
    assert(withCrc({0x01, 0x03, 0x00, 0x00, 0x00, 0x0A}) ==
           (Frame{0x01, 0x03, 0x00, 0x00, 0x00, 0x0A, 0xC5, 0xCD}));
    assert(withCrc({0x11, 0x03, 0x00, 0x6B, 0x00, 0x03}) ==
           (Frame{0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87}));
    assert(!verifyCrc({0x01, 0x02}));
}

void testValidWriteAndRead() {
    Slave slave(1);
    const Frame write = buildWriteRequest(1, FrequencySetpoint, 4500);
    const auto written = slave.process(write);
    assert(written.status == Status::Ok);
    assert(written.response == write);

    const auto read = slave.process(buildReadRequest(1, 0, RegisterCount));
    assert(read.status == Status::Ok);
    const auto values = parseReadResponse(read.response, 1);
    assert(values);
    assert(*values == (std::vector<std::uint16_t>{1, 4500, 0, 4500}));
}

void testRejection() {
    Slave slave(1);
    const Frame good = buildWriteRequest(1, FrequencySetpoint, 1000);

    // Every single-bit error must be detected.
    for (std::size_t byte = 0; byte < good.size(); ++byte) {
        for (int bit = 0; bit < 8; ++bit) {
            Frame bad = good;
            bad[byte] = static_cast<std::uint8_t>(bad[byte] ^ (1 << bit));
            const auto result = slave.process(bad);
            assert(result.status == Status::BadCrc);
            assert(result.response.empty());
        }
    }

    const auto other = slave.process(
        buildWriteRequest(2, FrequencySetpoint, 1000));
    assert(other.status == Status::WrongSlaveId);
    assert(other.response.empty());
    assert(slave.readRegister(FrequencySetpoint) == 0);

    assert(slave.process({0x01, 0x03}).status == Status::InvalidLength);
    assert(slave.process(withCrc({0x01, 0x03, 0x00})).status ==
           Status::InvalidLength);
}

void expectException(Slave& slave, const Frame& request,
                     std::uint8_t function, ExceptionCode code) {
    const auto result = slave.process(request);
    assert(result.status == Status::Exception);
    assert(result.response ==
           withCrc({1, function, static_cast<std::uint8_t>(code)}));
}

void testExceptions() {
    Slave slave(1);
    const auto address = ExceptionCode::IllegalDataAddress;
    const auto value = ExceptionCode::IllegalDataValue;

    expectException(slave, buildReadRequest(1, 0x0010, 1), 0x83, address);
    expectException(slave, buildReadRequest(1, 3, 2), 0x83, address);
    expectException(slave, buildReadRequest(1, 0xFFFF, 2), 0x83, address);
    expectException(slave, buildReadRequest(1, 0, 0), 0x83, value);
    expectException(slave, buildReadRequest(1, 0, 126), 0x83, value);
    expectException(slave, buildWriteRequest(1, 0x0010, 1), 0x86, address);
    expectException(slave, buildWriteRequest(1, DriveStatus, 1), 0x86, address);
    expectException(slave, buildWriteRequest(1, FrequencySetpoint, 5001),
                    0x86, value);
    expectException(slave, withCrc({0x01, 0x05, 0x00, 0x00, 0xFF, 0x00}),
                    0x85, ExceptionCode::IllegalFunction);

    assert(slave.process(buildReadRequest(1, 0x0010, 1)).response ==
           (Frame{0x01, 0x83, 0x02, 0xC0, 0xF1}));
}

void testBroadcast() {
    Slave slave(1);
    const auto result = slave.process(
        buildWriteRequest(kBroadcastId, FrequencySetpoint, 2500));
    assert(result.status == Status::Broadcast);
    assert(result.response.empty());
    assert(slave.readRegister(FrequencySetpoint) == 2500);
}

}  // namespace

int main() {
    testCrcVectors();
    testValidWriteAndRead();
    testRejection();
    testExceptions();
    testBroadcast();
    std::cout << "All Modbus tests passed\n";
    return 0;
}