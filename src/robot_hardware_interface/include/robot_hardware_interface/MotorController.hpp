#pragma once
#include <cstdint>

class MotorController
{
public:
    MotorController() = default;
    ~MotorController() = default;

    static const int FRAME_SIZE = 10;

    // Build frame tốc độ 2 bánh (RPM)
    void buildSpeedFrame(int16_t rpm_left, int16_t rpm_right, uint8_t* frame);

    // Build frame encoder 2 bánh
    void buildRequestEncoderFrame(uint8_t* frame);

    // Phân tích frame encoder
    bool parseEncoderFrame(const uint8_t* frame, int32_t &encoder_left, int32_t &encoder_right);

    // Build frame phanh khẩn cấp
    void buildEmergencyBrakeFrame(uint8_t* frame);
    
    // Build frame reset count encoder
    void buildResetEncoder(uint8_t* frame);

private:
    uint8_t CRC8(const uint8_t* data, int len);
};
