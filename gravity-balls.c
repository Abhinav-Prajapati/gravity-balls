#include <stdio.h>
#include <stdint.h>
#include <math.h> // Required for atan, sqrt, and powf
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "ssd1306.h"

// --- MPU6050 Configuration ---
#define I2C_PORT i2c1
#define I2C_SDA_PIN 14
#define I2C_SCL_PIN 15
static const uint8_t MPU6050_ADDR = 0x68;
static const uint8_t PWR_MGMT_1_REG = 0x6B;
static const uint8_t ACCEL_XOUT_H_REG = 0x3B; // Start of all sensor data registers

// --- Complementary Filter & Angle Calculation Constants ---
#define RADIANS_TO_DEGREES (180.0f / M_PI)
#define GYRO_SENSITIVITY 131.0f // LSB/°/s for ±250dps range
#define ALPHA 0.96f             // Filter coefficient

// Global variables for sensor offsets
static int16_t accel_x_offset = 0;
static int16_t accel_y_offset = 0;
static int16_t accel_z_offset = 0;
static int16_t gyro_x_offset = 0;
static int16_t gyro_y_offset = 0;
static int16_t gyro_z_offset = 0;

// Global variables for the final filtered angles
static float angle_x = 0.0f;
static float angle_y = 0.0f;
static float angle_z = 0.0f;

static absolute_time_t last_update_time;

/**
 * @brief Reads all 14 bytes of sensor data (Accel, Temp, Gyro) in one transaction.
 *
 * @param accel Pointer to int16_t array [X, Y, Z] for accelerometer data.
 * @param gyro  Pointer to int16_t array [X, Y, Z] for gyroscope data.
 * @return int 0 on success, or a negative PICO_ERROR code on failure.
 */
int mpu6050_read_raw(int16_t *accel, int16_t *gyro)
{
    uint8_t buffer[14];

    // Start by writing the address of the first register to read from
    int write_result = i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &ACCEL_XOUT_H_REG, 1, true);
    if (write_result != 1)
    {
        printf("Error: Failed to select MPU6050 register. Code: %d\n", write_result);
        return write_result;
    }

    // Now, read all 14 bytes of data
    int read_result = i2c_read_blocking(I2C_PORT, MPU6050_ADDR, buffer, 14, false);
    if (read_result != 14)
    {
        printf("Error: Failed to read from MPU6050. Code: %d\n", read_result);
        return read_result;
    }

    // Extract Accelerometer data
    accel[0] = (buffer[0] << 8) | buffer[1];
    accel[1] = (buffer[2] << 8) | buffer[3];
    accel[2] = (buffer[4] << 8) | buffer[5];

    // Skip temperature data (buffer[6] and buffer[7])

    // Extract Gyroscope data
    gyro[0] = (buffer[8] << 8) | buffer[9];
    gyro[1] = (buffer[10] << 8) | buffer[11];
    gyro[2] = (buffer[12] << 8) | buffer[13];

    return 0; // Success
}

/**
 * @brief Calibrates the sensor by averaging a number of readings at rest.
 */
void mpu6050_calibrate()
{
    printf("Calibrating sensor... Keep it flat and still.\n");
    const int num_readings = 200;
    int32_t accel_sum[3] = {0};
    int32_t gyro_sum[3] = {0};
    int16_t accel_raw[3], gyro_raw[3];

    for (int i = 0; i < num_readings; ++i)
    {
        mpu6050_read_raw(accel_raw, gyro_raw);
        accel_sum[0] += accel_raw[0];
        accel_sum[1] += accel_raw[1];
        accel_sum[2] += accel_raw[2];
        gyro_sum[0] += gyro_raw[0];
        gyro_sum[1] += gyro_raw[1];
        gyro_sum[2] += gyro_raw[2];
        sleep_ms(5);
    }

    accel_x_offset = accel_sum[0] / num_readings;
    accel_y_offset = accel_sum[1] / num_readings;
    accel_z_offset = accel_sum[2] / num_readings;
    gyro_x_offset = gyro_sum[0] / num_readings;
    gyro_y_offset = gyro_sum[1] / num_readings;
    gyro_z_offset = gyro_sum[2] / num_readings;

    printf("Calibration complete.\n");
}

/**
 * @brief Wakes up the MPU6050 from sleep mode.
 */
int mpu6050_init()
{
    uint8_t buf[] = {PWR_MGMT_1_REG, 0x00};
    return i2c_write_blocking(I2C_PORT, MPU6050_ADDR, buf, 2, false);
}

int main()
{
    stdio_init_all();
    sleep_ms(2000);
    printf("RP2350 MPU6050 Complementary Filter\n");

    i2c_init(I2C_PORT, 400 * 1000);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    if (mpu6050_init() != 2)
    {
        printf("FATAL: MPU6050 initialization failed. Check wiring.\n");
        while (1)
            sleep_ms(1000);
    }
    printf("MPU6050 Initialized.\n");

    mpu6050_calibrate();

    last_update_time = get_absolute_time();

    int16_t accel_raw[3];
    int16_t gyro_raw[3];

    ssd1306_t disp;
    disp.external_vcc = false;
    ssd1306_init(&disp, 128, 64, 0x3C, i2c1);

    ssd1306_clear(&disp);
    ssd1306_draw_line(&disp, 0, 10, 127, 40);
    ssd1306_show(&disp);

    while (1)
    {
        if (mpu6050_read_raw(accel_raw, gyro_raw) == 0)
        {

            absolute_time_t current_time = get_absolute_time();
            float dt = absolute_time_diff_us(last_update_time, current_time) / 1000000.0f;
            last_update_time = current_time;

            // Apply offsets
            float accel_x = accel_raw[0] - accel_x_offset;
            float accel_y = accel_raw[1] - accel_y_offset;
            float accel_z = accel_raw[2] - accel_z_offset;
            float gyro_x = gyro_raw[0] - gyro_x_offset;
            float gyro_y = gyro_raw[1] - gyro_y_offset;
            float gyro_z = gyro_raw[2] - gyro_z_offset;

            // --- Angle Calculation ---
            // Calculate Roll (X-axis angle) and Pitch (Y-axis angle) from accelerometer
            float accel_angle_x = atan2f(accel_y, sqrtf(powf(accel_x, 2) + powf(accel_z, 2))) * RADIANS_TO_DEGREES;
            float accel_angle_y = atan2f(-accel_x, sqrtf(powf(accel_y, 2) + powf(accel_z, 2))) * RADIANS_TO_DEGREES;

            // Convert raw gyro data to degrees/second
            float gyro_dps_x = gyro_x / GYRO_SENSITIVITY;
            float gyro_dps_y = gyro_y / GYRO_SENSITIVITY;
            float gyro_dps_z = gyro_z / GYRO_SENSITIVITY;

            // Integrate gyro data to get change in angle
            float gyro_angle_change_x = gyro_dps_x * dt;
            float gyro_angle_change_y = gyro_dps_y * dt;
            float gyro_angle_change_z = gyro_dps_z * dt;

            // --- Complementary Filter ---
            // Combine gyro and accel data. Gyro is trusted for short-term changes,
            // accel is trusted for long-term stability.
            angle_x = ALPHA * (angle_x + gyro_angle_change_x) + (1.0f - ALPHA) * accel_angle_x;
            angle_y = ALPHA * (angle_y + gyro_angle_change_y) + (1.0f - ALPHA) * accel_angle_y;
            angle_z += gyro_angle_change_z; // Yaw is from gyro only

            // Print the filtered angles
            printf("Angle -> X: %8.2f, Y: %8.2f, Z: %8.2f\n", angle_x, angle_y, angle_z);
        }

        sleep_ms(10); // Loop at roughly 100Hz
    }

    return 0;
}