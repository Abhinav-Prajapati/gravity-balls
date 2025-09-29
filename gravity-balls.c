#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "ssd1306.h"

// --- Simulation Configuration ---
#define NUM_BALLS 5
#define GRAVITY_STRENGTH 120.0f
#define DAMPING 0.7f // Energy loss on bounce

// --- MPU6050 & OLED Configuration ---
#define I2C_PORT i2c1
#define I2C_SDA_PIN 14
#define I2C_SCL_PIN 15
#define OLED_ADDR 0x3C
static const uint8_t MPU6050_ADDR = 0x68;
static const uint8_t PWR_MGMT_1_REG = 0x6B;
static const uint8_t ACCEL_XOUT_H_REG = 0x3B;

// --- Complementary Filter & Angle Calculation Constants ---
#define RADIANS_TO_DEGREES (180.0f / M_PI)
#define DEGREES_TO_RADIANS (M_PI / 180.0f)
#define GYRO_SENSITIVITY 131.0f
#define ALPHA 0.96f

// --- Physics Ball Structure ---
typedef struct
{
    float x, y;   // Position
    float vx, vy; // Velocity
    float radius;
} Ball;

// Global array to hold all our balls
Ball balls[NUM_BALLS];

// Global variables for sensor offsets
static int16_t accel_x_offset = 0, accel_y_offset = 0, accel_z_offset = 0;
static int16_t gyro_x_offset = 0, gyro_y_offset = 0, gyro_z_offset = 0;

// Global variables for the final filtered angles
static float angle_x = 0.0f, angle_y = 0.0f, angle_z = 0.0f;
static absolute_time_t last_update_time;

// --- Forward Declarations ---
int mpu6050_read_raw(int16_t *accel, int16_t *gyro);
void ssd1306_draw_filled_circle(ssd1306_t *p, int32_t x0, int32_t y0, int32_t r);

/**
 * @brief Initializes the balls with random positions and sizes.
 */
void init_balls(uint8_t screen_width, uint8_t screen_height)
{
    for (int i = 0; i < NUM_BALLS; i++)
    {
        balls[i].radius = (rand() % 3) + 3; // Radius between 3 and 5
        balls[i].x = balls[i].radius + (rand() % (int)(screen_width - 2 * balls[i].radius));
        balls[i].y = balls[i].radius + (rand() % (int)(screen_height - 2 * balls[i].radius));
        balls[i].vx = 0;
        balls[i].vy = 0;
    }
}

/**
 * @brief Updates the position and velocity of all balls based on physics.
 */
void update_physics(float gx, float gy, float dt, uint8_t screen_width, uint8_t screen_height)
{
    for (int i = 0; i < NUM_BALLS; i++)
    {
        // Apply gravity
        balls[i].vx += gx * dt;
        balls[i].vy += gy * dt;

        // Update position
        balls[i].x += balls[i].vx * dt;
        balls[i].y += balls[i].vy * dt;

        // Wall collision checks
        if (balls[i].x - balls[i].radius < 0)
        {
            balls[i].x = balls[i].radius;
            balls[i].vx *= -DAMPING;
        }
        else if (balls[i].x + balls[i].radius > screen_width)
        {
            balls[i].x = screen_width - balls[i].radius;
            balls[i].vx *= -DAMPING;
        }
        if (balls[i].y - balls[i].radius < 0)
        {
            balls[i].y = balls[i].radius;
            balls[i].vy *= -DAMPING;
        }
        else if (balls[i].y + balls[i].radius > screen_height)
        {
            balls[i].y = screen_height - balls[i].radius;
            balls[i].vy *= -DAMPING;
        }
    }

    // Ball-to-ball collision checks
    for (int i = 0; i < NUM_BALLS; i++)
    {
        for (int j = i + 1; j < NUM_BALLS; j++)
        {
            float dx = balls[j].x - balls[i].x;
            float dy = balls[j].y - balls[i].y;
            float distance = sqrtf(dx * dx + dy * dy);
            float min_dist = balls[i].radius + balls[j].radius;

            if (distance < min_dist && distance > 0.0f)
            {
                // Collision detected, resolve it
                float overlap = 0.5f * (min_dist - distance);

                // Displace balls to prevent sticking
                balls[i].x -= overlap * (dx / distance);
                balls[i].y -= overlap * (dy / distance);
                balls[j].x += overlap * (dx / distance);
                balls[j].y += overlap * (dy / distance);

                // Normal vector
                float nx = dx / distance;
                float ny = dy / distance;

                // Tangent vector
                float tx = -ny;
                float ty = nx;

                // Dot products (tangent)
                float dpTan1 = balls[i].vx * tx + balls[i].vy * ty;
                float dpTan2 = balls[j].vx * tx + balls[j].vy * ty;

                // Dot products (normal)
                float dpNorm1 = balls[i].vx * nx + balls[i].vy * ny;
                float dpNorm2 = balls[j].vx * nx + balls[j].vy * ny;

                // Conservation of momentum in 1D (normal)
                float m1 = dpNorm2;
                float m2 = dpNorm1;

                // Update velocities
                balls[i].vx = (tx * dpTan1 + nx * m1) * DAMPING;
                balls[i].vy = (ty * dpTan1 + ny * m1) * DAMPING;
                balls[j].vx = (tx * dpTan2 + nx * m2) * DAMPING;
                balls[j].vy = (ty * dpTan2 + ny * m2) * DAMPING;
            }
        }
    }
}

int mpu6050_read_raw(int16_t *accel, int16_t *gyro)
{
    uint8_t buffer[14];
    int write_result = i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &ACCEL_XOUT_H_REG, 1, true);
    if (write_result != 1)
        return write_result;

    int read_result = i2c_read_blocking(I2C_PORT, MPU6050_ADDR, buffer, 14, false);
    if (read_result != 14)
        return read_result;

    accel[0] = (buffer[0] << 8) | buffer[1];
    accel[1] = (buffer[2] << 8) | buffer[3];
    accel[2] = (buffer[4] << 8) | buffer[5];
    gyro[0] = (buffer[8] << 8) | buffer[9];
    gyro[1] = (buffer[10] << 8) | buffer[11];
    gyro[2] = (buffer[12] << 8) | buffer[13];
    return 0;
}

void mpu6050_calibrate()
{
    printf("Calibrating sensor... Keep it flat and still.\n");
    const int num_readings = 200;
    int32_t accel_sum[3] = {0}, gyro_sum[3] = {0};
    int16_t accel_raw[3], gyro_raw[3];

    for (int i = 0; i < num_readings; ++i)
    {
        mpu6050_read_raw(accel_raw, gyro_raw);
        for (int j = 0; j < 3; j++)
        {
            accel_sum[j] += accel_raw[j];
            gyro_sum[j] += gyro_raw[j];
        }
        sleep_ms(5);
    }

    // Using a pointer to loop through the offset variables
    int16_t *accel_offsets[] = {&accel_x_offset, &accel_y_offset, &accel_z_offset};
    int16_t *gyro_offsets[] = {&gyro_x_offset, &gyro_y_offset, &gyro_z_offset};

    for (int i = 0; i < 3; i++)
    {
        *accel_offsets[i] = accel_sum[i] / num_readings;
        *gyro_offsets[i] = gyro_sum[i] / num_readings;
    }
    printf("Calibration complete.\n");
}

int mpu6050_init()
{
    uint8_t buf[] = {PWR_MGMT_1_REG, 0x00};
    return i2c_write_blocking(I2C_PORT, MPU6050_ADDR, buf, 2, false);
}

int main()
{
    stdio_init_all();
    sleep_ms(2000);
    printf("Gravity Balls Simulation\n");

    // Increase I2C speed to 1MHz for faster screen updates
    i2c_init(I2C_PORT, 1000 * 1000);
    gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA_PIN);
    gpio_pull_up(I2C_SCL_PIN);

    if (mpu6050_init() != 2)
    {
        printf("FATAL: MPU6050 initialization failed.\n");
        while (1)
            sleep_ms(1000);
    }
    printf("MPU6050 Initialized.\n");

    // Initialize OLED
    ssd1306_t disp;
    disp.external_vcc = false;
    ssd1306_init(&disp, 128, 64, OLED_ADDR, i2c1);

    mpu6050_calibrate();
    init_balls(disp.width, disp.height);
    last_update_time = get_absolute_time();

    int16_t accel_raw[3];
    int16_t gyro_raw[3];

    while (1)
    {
        if (mpu6050_read_raw(accel_raw, gyro_raw) == 0)
        {
            absolute_time_t current_time = get_absolute_time();
            float dt = absolute_time_diff_us(last_update_time, current_time) / 1000000.0f;
            last_update_time = current_time;

            float accel_x = accel_raw[0] - accel_x_offset;
            float accel_y = accel_raw[1] - accel_y_offset;
            float accel_z = accel_raw[2] - accel_z_offset;
            float gyro_x = gyro_raw[0] - gyro_x_offset;
            float gyro_y = gyro_raw[1] - gyro_y_offset;
            float gyro_z = gyro_raw[2] - gyro_z_offset;

            float accel_angle_x = atan2f(accel_y, sqrtf(powf(accel_x, 2) + powf(accel_z, 2))) * RADIANS_TO_DEGREES;
            float accel_angle_y = atan2f(-accel_x, sqrtf(powf(accel_y, 2) + powf(accel_z, 2))) * RADIANS_TO_DEGREES;

            float gyro_dps_x = gyro_x / GYRO_SENSITIVITY;
            float gyro_dps_y = gyro_y / GYRO_SENSITIVITY;
            float gyro_dps_z = gyro_z / GYRO_SENSITIVITY;

            angle_x = ALPHA * (angle_x + gyro_dps_x * dt) + (1.0f - ALPHA) * accel_angle_x;
            angle_y = ALPHA * (angle_y + gyro_dps_y * dt) + (1.0f - ALPHA) * accel_angle_y;
            angle_z += gyro_dps_z * dt;
        }

        // --- Calculate gravity vector from angles ---
        // This is the section to modify if the orientation is wrong.
        // Try uncommenting one of the other lines to match your setup.

        // Default mapping:
        // float gravity_x = sinf(angle_y * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;
        // float gravity_y = -sinf(angle_x * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;

        // --- Alternative Mappings ---
        // Option 2: Swapped axes
        float gravity_x = -sinf(angle_x * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;
        float gravity_y = sinf(angle_y * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;

        // Option 3: Swapped and inverted Y
        // float gravity_x = -sinf(angle_x * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;
        // float gravity_y = sinf(angle_y * DEGREES_TO_RADIANS) * GRAVITY_STRENGTH;

        // Update physics simulation
        float dt = 0.01f; // Use fixed delta time for stability
        update_physics(gravity_x, gravity_y, dt, disp.width, disp.height);

        // Render scene
        ssd1306_clear(&disp);
        for (int i = 0; i < NUM_BALLS; i++)
        {
            ssd1306_draw_filled_circle(&disp, (int32_t)balls[i].x, (int32_t)balls[i].y, (int32_t)balls[i].radius);
        }
        ssd1306_show(&disp);
    }
    return 0;
}

/**
 * @brief Draws a solid, filled circle.
 * This robust implementation iterates through a bounding box and draws a pixel
 * if it's within the circle's radius.
 */
void ssd1306_draw_filled_circle(ssd1306_t *p, int32_t x0, int32_t y0, int32_t r)
{
    for (int y = -r; y <= r; y++)
    {
        for (int x = -r; x <= r; x++)
        {
            if (x * x + y * y <= r * r)
            {
                ssd1306_draw_pixel(p, x0 + x, y0 + y);
            }
        }
    }
}