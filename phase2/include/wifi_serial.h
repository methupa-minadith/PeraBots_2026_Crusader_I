#pragma once

#include <Arduino.h>
#include <cstddef>
#include <cstdint>

namespace wifi_serial {

// Mirrors all Print output to USB Serial, TCP socket (:23), and Web Console (:80),
// and merges incoming bytes from USB Serial, TCP socket, and Web Console.
class DualStream : public Stream {
public:
    void begin(unsigned long baud);
    explicit operator bool() const;

    size_t write(uint8_t b) override;
    size_t write(const uint8_t* buffer, size_t size) override;

    int available() override;
    int read() override;
    int peek() override;
    void flush() override;
};

void begin();                  // Start SoftAP + TCP :23 + HTTP Web Console :80
void stop();                   // Shut down Wi-Fi radio completely (competition safe)
void update();                 // Non-blocking service; call frequently from loop() & cli::service()
bool enabled();
bool tcpConnected();
uint8_t stationCount();
const char* ipAddress();
void injectInput(const char* data, size_t len);
void setEstopCallback(void (*cb)(const char* why));

}  // namespace wifi_serial

extern wifi_serial::DualStream Console;
