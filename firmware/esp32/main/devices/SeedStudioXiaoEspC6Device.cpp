#include "devices/SeedStudioXiaoEspC6Device.hpp"
#include "defs/DeviceDefs.hpp"
#include "driver/gpio.h"
#include "esp_pm.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include <chrono>
#include <cstdint>
#include <esp_err.h>
#include <esp_log.h>
#include <optional>

#ifdef CONFIG_HASS_ENVIRONMENT_SENSOR_DEVICE_TARGET_SEED_STUDIO_XIAO_ESPC6

namespace devices {
namespace {
// XIAO switch power is active low. GPIO14 selects the external path when high.
// https://files.seeedstudio.com/wiki/SeeedStudio-XIAO-ESP32C6/XIAO_ESP32_C6_v1.0_SCH_260114.pdf#page=5
constexpr gpio_num_t RF_SWITCH_POWER = GPIO_NUM_3;
constexpr gpio_num_t RF_SWITCH_SELECT = GPIO_NUM_14;

/** Removes RF switch power and holds both GPIOs in their sleep states. */
void power_down_rf_switch() {
    // Drop VCTL first so the control input stays low while the switch is unpowered.
    gpio_set_level(RF_SWITCH_SELECT, 0);
    gpio_set_level(RF_SWITCH_POWER, 1);
    // Preserve these levels when light sleep powers down the GPIO peripheral.
    gpio_hold_en(RF_SWITCH_SELECT);
    gpio_hold_en(RF_SWITCH_POWER);
}

/** Restores RF switch power and the configured antenna before radio activity resumes. */
void power_up_rf_switch() {
    // Preload the output before releasing the hold to avoid a transient.
    gpio_set_level(RF_SWITCH_POWER, 0);
    gpio_hold_dis(RF_SWITCH_POWER);
    // Allow time for the switched rail to rise before changing VCTL.
    // https://atta.szlcsc.com/upload/public/pdf/source/20210820/50411583F37FE2797C0E263344EC1F9A.pdf#page=4
    esp_rom_delay_us(25);
    gpio_set_level(RF_SWITCH_SELECT, HASS_SENSOR_ANTENNA_EXTERNAL ? 1 : 0);
    gpio_hold_dis(RF_SWITCH_SELECT);
    if constexpr (HASS_SENSOR_ANTENNA_EXTERNAL) {
        // Allow the switch to settle on the external RF path.
        esp_rom_delay_us(5);
    }
}

#if defined(CONFIG_PM_ENABLE) && defined(CONFIG_PM_LIGHT_SLEEP_CALLBACKS) && defined(CONFIG_HASS_ENVIRONMENT_SENSOR_SLEEP_MODE_LIGHT_SLEEP)
/** Gates RF power in the nonblocking PM callback before automatic light sleep. */
esp_err_t on_light_sleep_enter(int64_t, void*) {
    power_down_rf_switch();
    return ESP_OK;
}

/** Restores RF power before the scheduler resumes, including after a rejected sleep attempt. */
esp_err_t on_light_sleep_exit(int64_t, void*) {
    power_up_rf_switch();
    return ESP_OK;
}
#endif
} // namespace

SeedStudioXiaoEspC6Device::SeedStudioXiaoEspC6Device() : statusLed(HASS_SENSOR_STATUS_LED_GPIO, HASS_SENSOR_STATUS_LED_LOW_ACTIVE, HASS_SENSOR_STATUS_LED_MAX_BRIGHTNESS_PERCENT), redLed(HASS_SENSOR_RED_LED_GPIO, HASS_SENSOR_RED_LED_LOW_ACTIVE, HASS_SENSOR_RED_LED_MAX_BRIGHTNESS_PERCENT), greenLed(HASS_SENSOR_GREEN_LED_GPIO, HASS_SENSOR_GREEN_LED_LOW_ACTIVE, HASS_SENSOR_GREEN_LED_MAX_BRIGHTNESS_PERCENT) {}

SeedStudioXiaoEspC6Device::~SeedStudioXiaoEspC6Device() {
    stop_identify_effect();
    if (identifyRestoreTimer != nullptr) {
        ESP_ERROR_CHECK(esp_timer_delete(identifyRestoreTimer));
        identifyRestoreTimer = nullptr;
    }
}

/** Initializes the status LEDs and configures the RF switch before Zigbee starts. */
void SeedStudioXiaoEspC6Device::init() {
    gpio_hold_dis(HASS_SENSOR_STATUS_LED_GPIO);

    statusLed.init();
    statusLed.set_off();

    redLed.init();
    redLed.set_off();

    greenLed.init();
    greenLed.set_off();

    if (identifyRestoreTimer == nullptr) {
        const esp_timer_create_args_t identifyRestoreTimerArgs{
                .callback = &SeedStudioXiaoEspC6Device::on_identify_restore_timer,
                .arg = this,
                .dispatch_method = ESP_TIMER_TASK,
                .name = "xiao_identify",
                .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&identifyRestoreTimerArgs, &identifyRestoreTimer));
    }

    // Preload the safe levels before enabling output drive. The XIAO supplies the external bias resistors.
    ESP_ERROR_CHECK(gpio_set_level(RF_SWITCH_POWER, 1));
    ESP_ERROR_CHECK(gpio_set_level(RF_SWITCH_SELECT, 0));
    const gpio_config_t rfSwitchPins{
            .pin_bit_mask = (1ULL << RF_SWITCH_POWER) | (1ULL << RF_SWITCH_SELECT),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&rfSwitchPins));
    ESP_ERROR_CHECK(gpio_hold_dis(RF_SWITCH_SELECT));
    power_up_rf_switch();

#if defined(CONFIG_PM_ENABLE) && defined(CONFIG_PM_LIGHT_SLEEP_CALLBACKS) && defined(CONFIG_HASS_ENVIRONMENT_SENSOR_SLEEP_MODE_LIGHT_SLEEP)
    // The Zigbee stack can poll during the application's measurement wait, so gate power at the sleep boundary.
    // https://github.com/espressif/esp-idf/blob/v6.0.2/components/esp_pm/pm_impl.c#L881-L928
    esp_pm_sleep_cbs_register_config_t rfSwitchCallbacks{
            .enter_cb = on_light_sleep_enter,
            .exit_cb = on_light_sleep_exit,
            .enter_cb_user_arg = nullptr,
            .exit_cb_user_arg = nullptr,
            .enter_cb_prior = 0,
            .exit_cb_prior = 0,
    };
    ESP_ERROR_CHECK(esp_pm_light_sleep_register_cbs(&rfSwitchCallbacks));
#endif

    ESP_LOGI(TAG, "Antenna mode: %s", ::HASS_SENSOR_ANTENNA_EXTERNAL ? "external" : "internal");
}

void SeedStudioXiaoEspC6Device::reset_state_leds() {
    redLed.set_off();
    greenLed.set_off();
}

void SeedStudioXiaoEspC6Device::on_device_state_changed(zigbee::ZigbeeDeviceState state) {
    reset_state_leds();

    switch (state) {
        case zigbee::ZigbeeDeviceState::SETUP:
            redLed.set_blink(std::chrono::milliseconds{500});
            break;
        case zigbee::ZigbeeDeviceState::CONNECTING:
            greenLed.set_blink(std::chrono::milliseconds{500});
            break;
        case zigbee::ZigbeeDeviceState::OTA:
            greenLed.set_on();
            break;
        case zigbee::ZigbeeDeviceState::CONNECTED:
        default:
            break;
    }
}

void SeedStudioXiaoEspC6Device::on_identify(uint16_t identifyTime) {
    if (identifyTime > 0) {
        stop_identify_effect();
        {
            const std::scoped_lock lock(statusLedMutex);
            identifyActive = true;
        }
        statusLed.set_blink(std::chrono::milliseconds(500), std::make_optional<size_t>(identifyTime * 2));
        if (identifyRestoreTimer != nullptr) {
            ESP_ERROR_CHECK(esp_timer_start_once(identifyRestoreTimer, std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::seconds{identifyTime}).count()));
        }
    } else {
        stop_identify_effect();
        refresh_status_led();
    }
}

bool SeedStudioXiaoEspC6Device::has_debug_led() const {
    return false;
}

bool SeedStudioXiaoEspC6Device::is_debug_led_enabled() const {
    return false;
}

void SeedStudioXiaoEspC6Device::set_debug_led(bool /*enabled*/) {}

/** Ends Identify and powers down the RF switch until the next boot. */
void SeedStudioXiaoEspC6Device::prepare_for_deep_sleep() {
    stop_identify_effect();
    {
        const std::scoped_lock lock(statusLedMutex);
        identifyActive = false;
    }
    statusLed.set_off();
    ESP_ERROR_CHECK(gpio_hold_en(HASS_SENSOR_STATUS_LED_GPIO));
    power_down_rf_switch();
}

void SeedStudioXiaoEspC6Device::indicate_error() {
    redLed.set_on();
}

void SeedStudioXiaoEspC6Device::refresh_status_led() {
    bool identifyActive = false;
    {
        const std::scoped_lock lock(statusLedMutex);
        identifyActive = this->identifyActive;
    }

    if (identifyActive) {
        return;
    }

    statusLed.set_off();
}

void SeedStudioXiaoEspC6Device::stop_identify_effect() {
    if (identifyRestoreTimer != nullptr) {
        const esp_err_t stopResult = esp_timer_stop(identifyRestoreTimer);
        if (stopResult != ESP_OK && stopResult != ESP_ERR_INVALID_STATE) {
            ESP_ERROR_CHECK(stopResult);
        }
    }

    const std::scoped_lock lock(statusLedMutex);
    identifyActive = false;
}

void SeedStudioXiaoEspC6Device::on_identify_restore_timer(void* arg) {
    auto* device = static_cast<SeedStudioXiaoEspC6Device*>(arg);
    if (device == nullptr) {
        return;
    }

    {
        const std::scoped_lock lock(device->statusLedMutex);
        device->identifyActive = false;
    }
    device->refresh_status_led();
}
} // namespace devices

#endif // CONFIG_HASS_ENVIRONMENT_SENSOR_DEVICE_TARGET_SEED_STUDIO_XIAO_ESPC6
