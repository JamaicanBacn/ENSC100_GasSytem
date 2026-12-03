#include "servo.h"
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_rom_sys.h"
#include "position.h"

#define PCA9685_SDA_GPIO GPIO_NUM_18
#define PCA9685_SCL_GPIO GPIO_NUM_5
#define PCA9685_ADDRESS 0x40
#define PCA9685_CHANNEL 1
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

#define SERVO_MIN_US 544
#define SERVO_MAX_US 2400
#define SERVO_TRAVEL_DEG 180

static i2c_master_dev_handle_t pwm_device;

static void write_register(uint8_t reg, uint8_t value)
{
    const uint8_t message[] = {reg, value};
    ESP_ERROR_CHECK(i2c_master_transmit(pwm_device, message, sizeof(message),
                                       I2C_TIMEOUT_MS));
}

void servo_init(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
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
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &pwm_device));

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
    return i2c_master_transmit(pwm_device, message, sizeof(message), I2C_TIMEOUT_MS);
}

int servo_pulse_us(int detents)
{
    return SERVO_MIN_US +
           detents * (SERVO_MAX_US - SERVO_MIN_US) / ENCODER_DETENTS_PER_REV;
}

// This is the nominal command angle. The bench rig has no shaft feedback.
int servo_angle(int detents)
{
    return (detents * SERVO_TRAVEL_DEG + ENCODER_DETENTS_PER_REV / 2) /
           ENCODER_DETENTS_PER_REV;
}
