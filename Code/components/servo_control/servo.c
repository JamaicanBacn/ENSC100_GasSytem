#include "servo.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "position.h"
#include "servo_calibration.h"

#if __has_include("driver/i2c_master.h")
#include "driver/i2c_master.h"
#define HAVE_I2C_MASTER_DRIVER 1
#else
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#define HAVE_I2C_MASTER_DRIVER 0
#endif

#define PCA9685_SDA_GPIO GPIO_NUM_18
#define PCA9685_SCL_GPIO GPIO_NUM_5
#define PCA9685_ADDRESS 0x40
#define PCA9685_CHANNEL 1
#define I2C_PORT I2C_NUM_0
#define I2C_CLOCK_HZ 100000
#define I2C_TIMEOUT_MS 20

#define PCA9685_MODE1 0x00
#define PCA9685_MODE2 0x01
#define PCA9685_LED0_ON_L 0x06
#define PCA9685_PRE_SCALE 0xFE
#define MODE1_RESTART 0x80
#define MODE1_AUTO_INCREMENT 0x20
#define MODE1_SLEEP 0x10
#define MODE2_TOTEM_POLE 0x04

#define PCA9685_CLOCK_MHZ 25
// Round 25 MHz / (4096 steps * 50 Hz) to 122 clocks per PWM tick.
#define PCA9685_PRESCALE 121

_Static_assert((SERVO_MAX_US * PCA9685_CLOCK_MHZ + (PCA9685_PRESCALE + 1) / 2) /
               (PCA9685_PRESCALE + 1) < 4096, "Servo pulse must fit in a PCA9685 frame");

#if HAVE_I2C_MASTER_DRIVER
static i2c_master_dev_handle_t pwm_device;
#endif

static esp_err_t transmit(const uint8_t *message, size_t size)
{
#if HAVE_I2C_MASTER_DRIVER
    return i2c_master_transmit(pwm_device, message, size, I2C_TIMEOUT_MS);
#else
    return i2c_master_write_to_device(I2C_PORT, PCA9685_ADDRESS, message, size,
                                      pdMS_TO_TICKS(I2C_TIMEOUT_MS));
#endif
}

static void write_register(uint8_t reg, uint8_t value)
{
    const uint8_t message[] = {reg, value};
    ESP_ERROR_CHECK(transmit(message, sizeof(message)));
}

static void init_i2c(void)
{
#if HAVE_I2C_MASTER_DRIVER
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PCA9685_SDA_GPIO,
        .scl_io_num = PCA9685_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));

    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCA9685_ADDRESS,
        .scl_speed_hz = I2C_CLOCK_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &pwm_device));
#else
    const i2c_config_t bus_config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PCA9685_SDA_GPIO,
        .scl_io_num = PCA9685_SCL_GPIO,
        .master.clk_speed = I2C_CLOCK_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_PORT, &bus_config));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_PORT, I2C_MODE_MASTER, 0, 0, 0));
#endif
}

void servo_init(void)
{
    init_i2c();

    // The prescaler can only change in sleep. Load the minimum command
    // before starting the oscillator so it is ready after an ESP32 reset.
    write_register(PCA9685_MODE1, MODE1_AUTO_INCREMENT | MODE1_SLEEP);
    write_register(PCA9685_PRE_SCALE, PCA9685_PRESCALE);
    write_register(PCA9685_MODE2, MODE2_TOTEM_POLE);
    ESP_ERROR_CHECK(servo_set_position(0));
    write_register(PCA9685_MODE1, MODE1_AUTO_INCREMENT);
    esp_rom_delay_us(500);
    write_register(PCA9685_MODE1, MODE1_AUTO_INCREMENT | MODE1_RESTART);
}

esp_err_t servo_set_position(int detents)
{
    const unsigned clocks_per_tick = PCA9685_PRESCALE + 1;
    const unsigned clocks = servo_pulse_us(detents) * PCA9685_CLOCK_MHZ;
    const unsigned off_tick = (clocks + clocks_per_tick / 2) / clocks_per_tick;

    // Start the pulse at tick zero. Write all four channel registers in one transfer.
    const uint8_t message[] = {
        PCA9685_LED0_ON_L + 4 * PCA9685_CHANNEL,
        0, 0, (uint8_t)off_tick, (uint8_t)(off_tick >> 8),
    };
    return transmit(message, sizeof(message));
}

int servo_pulse_us(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

int servo_angle(int detents)
{
    if (SERVO_MEASURED_TRAVEL_DEG == 0) return -1;
    return (detents * SERVO_MEASURED_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
           ENCODER_DETENTS_PER_REV;
}
