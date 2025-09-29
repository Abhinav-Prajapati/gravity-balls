#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include <stdint.h>

#define I2C_PORT i2c1
#define I2C_SDA 14
#define I2C_SCL 15

static const uint8_t MPU6050_ADDRESS = 0x68;
static const uint8_t POWER_MANAGMENT_REGISTER = 0x6B;
static const uint8_t GYRO_XOUT_HIGH_REGISTER = 0x43;

void mpu6050_init()
{
    uint8_t buf[] = {POWER_MANAGMENT_REGISTER, 0x00};
    i2c_write_blocking(I2C_PORT, MPU6050_ADDRESS, buf, 2, false);
}

void read_mpu6050_gyro(int16_t *gyro_data)
{
    // Gyro data is 6 byte 2 byte for each axes ie x, y, z
    uint8_t buffer[6];
    i2c_write_blocking(I2C_PORT, MPU6050_ADDRESS, &GYRO_XOUT_HIGH_REGISTER, 1, true);
    i2c_read_blocking(I2C_PORT, MPU6050_ADDRESS, buffer, 6, false);

    // X-axis
    gyro_data[0] = (buffer[0] << 8) | buffer[1];

    // Y-axis
    gyro_data[1] = (buffer[2] << 8) | buffer[3];

    // Z-axis
    gyro_data[2] = (buffer[4] << 8) | buffer[5];
}

int main()
{
    stdio_init_all();

    // I2C Initialisation. Using it at 400Khz.
    i2c_init(I2C_PORT, 400 * 1000);

    sleep_ms(2000);
    printf("RP2350 gyro reader. \n");

    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);

    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    mpu6050_init();
    printf("MPU6050 Initialized. \n");

    int16_t gyro_raw[3];

    while (1)
    {
        read_mpu6050_gyro(gyro_raw);
        printf("Gyro Raw -> X: %6d, Y: %6d, Z: %6d\n", gyro_raw[0], gyro_raw[1], gyro_raw[2]);
        sleep_ms(50);
    }
}
