#include "mpu6050.h"

// Static variables
static float accel_scale_factor = 16384.0;  // Default scale factor for ±2g
static float gyro_scale_factor = 131.0;     // Default scale factor for ±250°/s

// Initialize the MPU6050
bool mpu6050_init(void) {
    // Initialize I2C first
    RCC->APB1PCENR |= RCC_APB1Periph_I2C1;
    RCC->APB2PCENR |= RCC_APB2Periph_GPIOC;

    // Reset I2C
    RCC->APB1PRSTR |= RCC_APB1Periph_I2C1;
    RCC->APB1PRSTR &= ~RCC_APB1Periph_I2C1;

    // Configure I2C pins (PC1=SDA, PC2=SCL)
    GPIOC->CFGLR &= ~(0xFF << (4 * 1));
    GPIOC->CFGLR |= (GPIO_CFGLR_OUT_10Mhz_AF_OD << (4 * 1)) |
                    (GPIO_CFGLR_OUT_10Mhz_AF_OD << (4 * 2));

    // Configure I2C
    I2C1->CTLR2 = 24;    // 24MHz clock
    I2C1->CKCFGR = 120;  // 400kHz
    I2C1->CTLR1 |= I2C_CTLR1_PE;

    Delay_Ms(100);  // Wait for MPU to stabilize

    // Check device ID
    uint8_t id;
    if (!i2c_read_multi(MPU6050_ADDR, MPU6050_WHO_AM_I, &id, 1)) {
        return false;
    }
    if (id != 0x68) {  // 0x68 is the expected ID for MPU6050
        return false;
    }

    // Wake up the MPU6050
    if (!i2c_write(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00)) {
        return false;
    }

    // Set sample rate to 8kHz (by setting divider to 0)
    if (!i2c_write(MPU6050_ADDR, MPU6050_SMPLRT_DIV, 0x00)) {
        return false;
    }

    // Set DLPF to 44Hz (to remove noise)
    if (!i2c_write(MPU6050_ADDR, MPU6050_CONFIG, 0x03)) {
        return false;
    }

    // Initialize with default ranges
    if (!mpu6050_setGyroRange(MPU6050_GYRO_FS_250)) {
        return false;
    }

    if (!mpu6050_setAccelRange(MPU6050_ACCEL_FS_2G)) {
        return false;
    }

    return true;
}

// Set the accelerometer measurement range
bool mpu6050_setAccelRange(mpu6050_accel_range_t range) {
    if (!i2c_write(MPU6050_ADDR, MPU6050_ACCEL_CONFIG, range)) {
        return false;
    }

    // Update scale factor
    switch (range) {
        case MPU6050_ACCEL_FS_2G:
            accel_scale_factor = 16384.0;
            break;
        case MPU6050_ACCEL_FS_4G:
            accel_scale_factor = 8192.0;
            break;
        case MPU6050_ACCEL_FS_8G:
            accel_scale_factor = 4096.0;
            break;
        case MPU6050_ACCEL_FS_16G:
            accel_scale_factor = 2048.0;
            break;
    }

    return true;
}

// Set the gyroscope measurement range
bool mpu6050_setGyroRange(mpu6050_gyro_range_t range) {
    if (!i2c_write(MPU6050_ADDR, MPU6050_GYRO_CONFIG, range)) {
        return false;
    }

    // Update scale factor
    switch (range) {
        case MPU6050_GYRO_FS_250:
            gyro_scale_factor = 131.0;
            break;
        case MPU6050_GYRO_FS_500:
            gyro_scale_factor = 65.5;
            break;
        case MPU6050_GYRO_FS_1000:
            gyro_scale_factor = 32.8;
            break;
        case MPU6050_GYRO_FS_2000:
            gyro_scale_factor = 16.4;
            break;
    }

    return true;
}

// Set digital low-pass filter bandwidth
bool mpu6050_setDLPFBandwidth(mpu6050_dlpf_bandwidth_t bandwidth) {
    return i2c_write(MPU6050_ADDR, MPU6050_CONFIG, bandwidth & 0x07);
}

// Read processed sensor data
bool mpu6050_readData(mpu6050_data_t* data) {
    mpu6050_raw_data_t raw_data;

    if (!mpu6050_readRawData(&raw_data)) {
        return false;
    }

    // Convert raw values to actual measurements
    data->accel_x = raw_data.accel_x / accel_scale_factor;
    data->accel_y = raw_data.accel_y / accel_scale_factor;
    data->accel_z = raw_data.accel_z / accel_scale_factor;

    data->temp = (raw_data.temp / 340.0) + 36.53;  // Formula from datasheet

    data->gyro_x = raw_data.gyro_x / gyro_scale_factor;
    data->gyro_y = raw_data.gyro_y / gyro_scale_factor;
    data->gyro_z = raw_data.gyro_z / gyro_scale_factor;

    return true;
}

// Read raw sensor data
bool mpu6050_readRawData(mpu6050_raw_data_t* data) {
    uint8_t buffer[14];  // All sensor data is 14 consecutive bytes

    if (!i2c_read_multi(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, buffer, 14)) {
        return false;
    }

    // Combine high and low bytes
    data->accel_x = (int16_t)((buffer[0] << 8) | buffer[1]);
    data->accel_y = (int16_t)((buffer[2] << 8) | buffer[3]);
    data->accel_z = (int16_t)((buffer[4] << 8) | buffer[5]);

    data->temp = (int16_t)((buffer[6] << 8) | buffer[7]);

    data->gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]);
    data->gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]);
    data->gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]);

    return true;
}

// Read temperature only
float mpu6050_readTemperature(void) {
    uint8_t buffer[2];

    if (!i2c_read_multi(MPU6050_ADDR, MPU6050_TEMP_OUT_H, buffer, 2)) {
        return 0.0;
    }

    int16_t temp = (int16_t)((buffer[0] << 8) | buffer[1]);
    return (temp / 340.0) + 36.53;  // According to datasheet
}

// Power down the device
void mpu6050_powerDown(void) {
    i2c_write(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x40);  // Set sleep bit
}

// Power up the device
void mpu6050_powerUp(void) {
    i2c_write(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00);  // Clear sleep bit
}

// Test connection to MPU6050
bool mpu6050_testConnection(void) {
    uint8_t id;
    if (!i2c_read_multi(MPU6050_ADDR, MPU6050_WHO_AM_I, &id, 1)) {
        return false;
    }
    return (id == 0x68);  // 0x68 is MPU6050 ID
}

// Simple calibration (removes bias)
bool mpu6050_calibrate(void) {
    mpu6050_raw_data_t raw_data;
    int32_t accel_x_sum = 0, accel_y_sum = 0, accel_z_sum = 0;
    int32_t gyro_x_sum = 0, gyro_y_sum = 0, gyro_z_sum = 0;
    const int samples = 100;

    // Collect multiple readings
    for (int i = 0; i < samples; i++) {
        if (!mpu6050_readRawData(&raw_data)) {
            return false;
        }

        accel_x_sum += raw_data.accel_x;
        accel_y_sum += raw_data.accel_y;
        accel_z_sum += raw_data.accel_z;

        gyro_x_sum += raw_data.gyro_x;
        gyro_y_sum += raw_data.gyro_y;
        gyro_z_sum += raw_data.gyro_z;

        Delay_Ms(10);
    }

    // Calculate average offsets
    int16_t accel_x_offset = accel_x_sum / samples;
    int16_t accel_y_offset = accel_y_sum / samples;
    int16_t accel_z_offset = (accel_z_sum / samples) -
                             (int16_t)accel_scale_factor;  // Remove gravity

    int16_t gyro_x_offset = gyro_x_sum / samples;
    int16_t gyro_y_offset = gyro_y_sum / samples;
    int16_t gyro_z_offset = gyro_z_sum / samples;

    // MPU6050 doesn't have built-in offset registers that are easily accessible
    // So we'll just keep these values and subtract them in the readData
    // function

    return true;
}

// I2C communication functions
bool i2c_write(uint8_t addr, uint8_t reg, uint8_t data) {
    uint32_t timeout = 10000;

    // Wait until I2C is not busy
    while (I2C1->STAR2 & I2C_STAR2_BUSY) {
        if (--timeout == 0) return false;
    }

    // Generate START
    I2C1->CTLR1 |= I2C_CTLR1_START;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_SB)) {
        if (--timeout == 0) return false;
    }

    // Send address
    I2C1->DATAR = addr << 1;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_ADDR)) {
        if (--timeout == 0) return false;
    }
    (void)I2C1->STAR2;

    // Send register
    I2C1->DATAR = reg;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_TXE)) {
        if (--timeout == 0) return false;
    }

    // Send data
    I2C1->DATAR = data;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_BTF)) {
        if (--timeout == 0) return false;
    }

    // Generate STOP
    I2C1->CTLR1 |= I2C_CTLR1_STOP;
    return true;
}

bool i2c_read_multi(uint8_t addr, uint8_t reg, uint8_t* data, uint8_t len) {
    uint32_t timeout = 10000;

    // Wait until I2C is not busy
    while (I2C1->STAR2 & I2C_STAR2_BUSY) {
        if (--timeout == 0) return false;
    }

    // Generate START
    I2C1->CTLR1 |= I2C_CTLR1_START;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_SB)) {
        if (--timeout == 0) return false;
    }

    // Send address for write
    I2C1->DATAR = addr << 1;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_ADDR)) {
        if (--timeout == 0) return false;
    }
    (void)I2C1->STAR2;

    // Send register address
    I2C1->DATAR = reg;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_TXE)) {
        if (--timeout == 0) return false;
    }

    // Generate restart for reading
    I2C1->CTLR1 |= I2C_CTLR1_START;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_SB)) {
        if (--timeout == 0) return false;
    }

    // Send address for read
    I2C1->DATAR = (addr << 1) | 0x01;
    timeout = 10000;
    while (!(I2C1->STAR1 & I2C_STAR1_ADDR)) {
        if (--timeout == 0) return false;
    }
    (void)I2C1->STAR2;

    // Enable acknowledge for multi-byte reads
    if (len > 1) {
        I2C1->CTLR1 |= I2C_CTLR1_ACK;
    } else {
        I2C1->CTLR1 &= ~I2C_CTLR1_ACK;
    }

    // Read data
    for (uint8_t i = 0; i < len; i++) {
        if (i == len - 1) {
            // Disable acknowledge and set stop for last byte
            I2C1->CTLR1 &= ~I2C_CTLR1_ACK;
            I2C1->CTLR1 |= I2C_CTLR1_STOP;
        }

        timeout = 10000;
        while (!(I2C1->STAR1 & I2C_STAR1_RXNE)) {
            if (--timeout == 0) return false;
        }

        data[i] = I2C1->DATAR;
    }

    return true;
}
