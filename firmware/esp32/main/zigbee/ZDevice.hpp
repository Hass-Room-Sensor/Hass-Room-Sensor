#pragma once

#include "app/AwakeReasons.hpp"
#include "app/ButtonGesture.hpp"
#include "aps/esp_zigbee_aps.h"
#include "defs/DeviceDefs.hpp"
#include "devices/AbstractDeviceEventListener.hpp"
#include "models/SensorModels.hpp"
#include "sensors/GpioInput.hpp"
#include "zigbee/AttributeReport.hpp"
#include "zigbee/PublishRequest.hpp"
#include "zigbee/ZigbeeDeviceState.hpp"

#ifdef CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/timers.h"

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

extern "C" {
#include "esp_zigbee_ota.h"
#include "esp_zigbee_type.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "soc/gpio_num.h"
#include "zcl/esp_zigbee_zcl_basic.h"
#include "zcl/esp_zigbee_zcl_carbon_dioxide_measurement.h"
#include "zcl/esp_zigbee_zcl_humidity_meas.h"
#include "zcl/esp_zigbee_zcl_pressure_meas.h"
#include "zcl/esp_zigbee_zcl_temperature_meas.h"
}

namespace zigbee {
/**
 * Zigbee end-device wrapper.
 *
 * The firmware boots, joins or rejoins the network, publishes the requested attributes and only
 * then becomes eligible for ESP light sleep or deep sleep again.
 */
class ZDevice {
  public:
    /** Log tag used by the Zigbee device wrapper. */
    static const char* TAG;

    ZDevice() = default;
    ZDevice(ZDevice&&) = default;
    ZDevice(const ZDevice&) = delete;
    ZDevice& operator=(ZDevice&&) = default;
    ZDevice& operator=(const ZDevice&) = delete;
    ~ZDevice() = default;

    /** Returns the singleton Zigbee device wrapper used by the firmware. */
    [[nodiscard]] static const std::unique_ptr<ZDevice>& get_instance();

    /** Starts the Zigbee stack if needed and prepares the wake-local session state. */
    void init();
    /** Returns true when the Zigbee session is currently connected to a network. */
    [[nodiscard]] bool has_connection() const;
    /** Blocks the application task until any active OTA transfer has finished or aborted. */
    void wait_for_ota_completion() const;
    /** Returns true while an OTA transfer owns an awake reason. */
    [[nodiscard]] bool is_ota_active() const;
    /** True while the stack reports this node as factory new rather than commissioned. */
    [[nodiscard]] bool is_factory_new() const;
    /** Waits briefly for the Zigbee stack to classify its persisted network state. */
    [[nodiscard]] bool wait_for_network_classification(std::chrono::milliseconds timeout) const;
    /** True while an explicit BOOT maintenance window or gesture is holding the device awake. */
    [[nodiscard]] bool has_explicit_maintenance() const;
    /** Waits until the device rejoins or forms a connection within the given timeout. */
    [[nodiscard]] bool wait_for_connection(std::chrono::milliseconds timeout) const;
    /**
     * Waits for loss of the Zigbee connection without consuming the shared event.
     * Returns true if already disconnected or if the stack signals a loss during the wait.
     */
    [[nodiscard]] bool wait_for_disconnection(std::chrono::milliseconds timeout) const;
    /** Sends explicit reports and waits for APS confirmations without holding the SDK lock. */
    [[nodiscard]] PublishResult publish(const PublishRequest& request);
    /** Registers the hardware-specific listener used for LEDs and identify effects. */
    void set_device_listener(std::shared_ptr<devices::AbstractDeviceEventListener> listener);
    /**
     * Controls whether ESP light sleep is allowed while the Zigbee session is connected.
     *
     * This is used to keep the node fully awake during the initial Home Assistant interview after a
     * fresh join and to re-enable light sleep once that commissioning window has finished.
     */
    void set_connected_light_sleep_allowed(bool allowed);

    /** Erases application and Zigbee state, then reboots as a factory-new device. */
    void reset() const;
    /** Holds automatic light sleep off while a BOOT gesture is being evaluated. */
    void set_button_processing(bool active);
    /** Acquires/releases an independently owned application awake reason. */
    void set_awake_reason(app::AwakeReason reason, bool active);
    /** Opens or extends the timed USB maintenance window. */
    void open_maintenance_window(std::chrono::milliseconds duration);
    /** Updates the sleep lock, publishes connection changes and notifies the board listener. */
    void set_device_state(ZigbeeDeviceState newState);
    /** Marks the current session as connected and wakes any waiter. */
    void on_connected();
    /** Dispatches top-level Zigbee app signals emitted by the stack. */
    static void on_app_signal(esp_zb_app_signal_t* signal);

    /** Starts Zigbee BDB commissioning with the provided mode mask. */
    static void bdb_start_top_level_commissioning_cb(uint8_t modeMask);

  private:
    /** Main sensor endpoint exposed to Zigbee. */
    static constexpr esp_zb_endpoint_config_t DEFAULT_ENDPOINT_ID{10, ESP_ZB_AF_HA_PROFILE_ID, ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID, 4};
    /** Optional debug-light endpoint used on boards with a controllable LED. */
    static constexpr esp_zb_endpoint_config_t LIGHT_ON_OFF_ENDPOINT_ID{11, ESP_ZB_AF_HA_PROFILE_ID, ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID, 4};

    /**
     * The ZigBee spec defines the power source in "3.2.2.2.8 PowerSource Attribute".
     * https://zigbeealliance.org/wp-content/uploads/2019/12/07-5123-06-zigbee-cluster-library-specification.pdf
     *
     * 0x0 Unknown
     * 0x1 Mains (single phase)
     * 0x2 Mains (3 phases)
     * 0x3 Battery
     * 0x4 DC source
     * 0x5 Emergency mains constantly powered
     * 0x6 Emergency mains and transfer switch
     * 0x7 Secondary power backup
     */
    static constexpr uint8_t DEFAULT_POWER_SOURCE = 0x04;
    /** Event-group bit that signals a successful Zigbee connection for the current wake session. */
    static constexpr EventBits_t CONNECTED_BIT = BIT0;
    /** Event-group bit indicating that the USB maintenance window is active. */
    static constexpr EventBits_t MAINTENANCE_ACTIVE_BIT = BIT1;
    /** Event-group bit indicating that the BOOT-button gesture is being evaluated. */
    static constexpr EventBits_t BUTTON_ACTIVE_BIT = BIT2;
    /** Event-group bit indicating that the stack has classified persisted network state. */
    static constexpr EventBits_t NETWORK_CLASSIFIED_BIT = BIT3;
    /** Event-group bit indicating that the stack considers this device factory new. */
    static constexpr EventBits_t FACTORY_NEW_BIT = BIT4;
    /** Set while no OTA transfer is running, independently of network connectivity. */
    static constexpr EventBits_t OTA_IDLE_BIT = BIT5;
    /** Signals that the pending explicit report received an APS transmission result. */
    static constexpr EventBits_t REPORT_DONE_BIT = BIT6;
    /** Set along with REPORT_DONE_BIT only for a successful acknowledged transmission. */
    static constexpr EventBits_t REPORT_SUCCESS_BIT = BIT7;
    /** Set while the stack has no connection, including before the initial join. */
    static constexpr EventBits_t DISCONNECTED_BIT = BIT8;
    /** Home Assistant coordinator address used for explicit reports. */
    static constexpr uint16_t REPORT_DESTINATION_ADDRESS = 0;
    /** Home Automation endpoint on the Home Assistant coordinator. */
    static constexpr uint8_t REPORT_DESTINATION_ENDPOINT = 1;
    /**
     * Supported carbon dioxide publish range in parts per million.
     *
     * Zigbee stores the CO2 measurement as a volumetric fraction, but Espressif validates the
     * value against the configured min/max bounds when `esp_zb_zcl_set_attribute_val()` is called.
     * Keeping the ppm limits explicit here makes the conversion logic easier to audit.
     */
    static constexpr uint16_t CO2_MIN_PPM = 400;
    /** Upper bound for the Zigbee CO2 cluster in parts per million. */
    static constexpr uint16_t CO2_MAX_PPM = 5000;

    // Basic cluster information.
    /** Backing storage for the Zigbee Basic cluster. */
    esp_zb_basic_cluster_cfg_t basicClusterConfig{ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE, DEFAULT_POWER_SOURCE};
    /** Basic cluster attribute list once it has been created. */
    esp_zb_attribute_list_t* basicAttrList{nullptr};
    /** Cached Zigbee string buffer for the model identifier attribute. */
    std::vector<char> modelId{};
    /** Cached Zigbee string buffer for the manufacturer attribute. */
    std::vector<char> manufacturer{};
    /** Cached Zigbee string buffer for the firmware version attribute. */
    std::vector<char> version{};

    // Cluster list.
    /** Cluster list attached to the main sensor endpoint. */
    esp_zb_cluster_list_t* clusterList{nullptr};
    /** Composite cluster configuration used when creating the main sensor endpoint. */
    esp_zb_temperature_sensor_cfg_t clusterListCfg = ESP_ZB_DEFAULT_TEMPERATURE_SENSOR_CONFIG();

    // OTA.
    /** OTA cluster configuration exposed to Zigbee. */
    esp_zb_ota_cluster_cfg_t otaCfg{};
    /** OTA client state required by Espressif's OTA cluster implementation. */
    esp_zb_zcl_ota_upgrade_client_variable_t otaClientCfg{};
    /** OTA cluster attribute list once it has been created. */
    esp_zb_attribute_list_t* otaAttrList{nullptr};
    /** Address of the OTA server that ZHA assigned to this device. */
    uint16_t otaUpgradeServerAddr = ESP_ZB_ZCL_OTA_UPGRADE_SERVER_ADDR_DEF_VALUE;
    /** Endpoint of the OTA server that ZHA assigned to this device. */
    uint8_t otaUpgradeServerEp = ESP_ZB_ZCL_OTA_UPGRADE_SERVER_ENDPOINT_DEF_VALUE;
    // Hardcoded OTA element header size including the tag identifier and length field.
    // Source: Espressif's OTA client example.
    // https://github.com/espressif/esp-zigbee-sdk/blob/5e065f3285f89a32f8dec84e42227049af6d4324/examples/esp_zigbee_ota/ota_client/main/esp_ota_client.h#L55C9-L55C31
    static constexpr uint16_t OTA_ELEMENT_HEADER_LEN = 6;

    // Measurement clusters.
    /** Temperature measurement cluster configuration. */
    esp_zb_temperature_meas_cluster_cfg_t tempCfg{};
    /** Temperature measurement cluster attribute list. */
    esp_zb_attribute_list_t* tempAttrList{nullptr};
    /** Current temperature attribute in 0.01 degrees Celsius. */
    int16_t curTemp{ESP_ZB_ZCL_TEMP_MEASUREMENT_MEASURED_VALUE_UNKNOWN};

    /** Humidity measurement cluster configuration. */
    esp_zb_humidity_meas_cluster_cfg_t humCfg{};
    /** Humidity measurement cluster attribute list. */
    esp_zb_attribute_list_t* humAttrList{nullptr};
    /** Current humidity attribute in 0.01 percent RH. */
    uint16_t curHum{ESP_ZB_ZCL_REL_HUMIDITY_MEASUREMENT_MEASURED_VALUE_UNKNOWN};

    /** Pressure measurement cluster configuration. */
    esp_zb_pressure_meas_cluster_cfg_t pressureCfg{};
    /** Pressure measurement cluster attribute list. */
    esp_zb_attribute_list_t* pressureAttrList{nullptr};
    /** Current pressure attribute in 0.1 kPa. */
    int16_t curPressure{ESP_ZB_ZCL_ATTR_PRESSURE_MEASUREMENT_VALUE_UNKNOWN};

    /** Carbon dioxide measurement cluster configuration. */
    esp_zb_carbon_dioxide_measurement_cluster_cfg_t co2Cfg{};
    /** Carbon dioxide measurement cluster attribute list. */
    esp_zb_attribute_list_t* co2AttrList{nullptr};
    /** Current carbon dioxide attribute in volumetric fraction units expected by Zigbee. */
    float_t curCo2{std::numeric_limits<float_t>::quiet_NaN()};
    /** Whether stack-managed CO2 attribute reporting was successfully started. */
    bool co2ReportingActive{false};

    // Debug LED.
    /** On/off light cluster configuration used for the optional debug LED endpoint. */
    esp_zb_on_off_light_cfg_t debugLedCfg{};
    /** Cluster list for the optional debug LED endpoint. */
    esp_zb_cluster_list_t* debugLedClusterList{nullptr};
    /** Cached state of the optional debug LED. */
    bool curDebugLed{true};

    // Battery.
    /** Power configuration cluster attribute list. */
    esp_zb_attribute_list_t* powerAttrList{nullptr};
    /** Current battery percentage in Zigbee half-percent steps. Unknown is 0xFF. */
    uint8_t curBatteryPercentage{0xFF};
    /** Current battery voltage in 100 mV units. */
    uint8_t curBatteryMv{37};
    /** Battery form factor. 0x1 means built-in battery. */
    uint8_t curBatterySize{0x1};
    /** Number of physical cells represented by the primary battery attribute set. */
    uint8_t curBatteryQuantity{0x1};
    /** Rated battery voltage in 100 mV units. */
    uint8_t curBatteryRatedVoltage{37};
    /** Rated battery capacity in 10 mAh units. */
    uint16_t curBatteryMAhRating{50};

    // The underlying hardware device, e.g. a Seed Studio XIAO ESP32-C6 or ESP32 dev kit,
    // listening for Zigbee state changes and identify effects.
    std::shared_ptr<devices::AbstractDeviceEventListener> deviceListener{nullptr};
    /** Board-specific input used to request a full factory reset. */
    sensors::GpioInput factoryResetButton{HASS_SENSOR_FACTORY_RESET_GPIO, HASS_SENSOR_FACTORY_RESET_LOW_ACTIVE ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE, HASS_SENSOR_FACTORY_RESET_LOW_ACTIVE ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE};
    /** Power-source strap. The single pull-down selects battery mode when left open. */
    sensors::GpioInput powerSourceBattery{HASS_SENSOR_POWER_SOURCE_GPIO, GPIO_PULLUP_DISABLE, GPIO_PULLDOWN_ENABLE};
    /** Current high-level Zigbee state used by the hardware listener. */
    ZigbeeDeviceState deviceState{ZigbeeDeviceState::SETUP};
    /** Serializes awake reasons, device state, sleep permission, and PM-lock transitions. */
    mutable std::mutex powerStateMutex;
    /** Allows one application publish operation at a time; acquired before the SDK lock. */
    std::mutex publishMutex;
    /** Exact outgoing frame used to correlate APS confirmations; protected by the SDK lock. */
    std::optional<AttributeReport> pendingReport{};
    /** Transaction sequence for explicit reports; protected by publishMutex. */
    uint8_t reportSequence{0};
    /** Shared events for connectivity, awake windows and report confirmations. */
    EventGroupHandle_t eventGroup{nullptr};
    /** FreeRTOS timer that expires the bounded maintenance awake reason. */
    TimerHandle_t maintenanceTimer{nullptr};
    /** FreeRTOS timer that releases the awake reason for an Identify effect. */
    TimerHandle_t identifyTimer{nullptr};
    /** Active awake-reason owners used to gate automatic light sleep. */
    app::AwakeReasons awakeReasons{};
    /** Task that receives factory-reset GPIO interrupt notifications. */
    TaskHandle_t factoryResetTask{nullptr};
    /** True once the Zigbee stack task has been created. */
    bool initialized_{false};
#if defined(CONFIG_PM_ENABLE) && defined(CONFIG_HASS_ENVIRONMENT_SENSOR_SLEEP_MODE_LIGHT_SLEEP)
    /** PM lock that prevents automatic ESP light sleep until the device is joined to Zigbee. */
    esp_pm_lock_handle_t noLightSleepLock{nullptr};
    /** Tracks whether the PM lock is currently held. */
    bool lightSleepBlocked{false};
#endif
#ifdef CONFIG_HASS_ENVIRONMENT_SENSOR_SLEEP_MODE_LIGHT_SLEEP
    /** True once the application allows light sleep for an already connected Zigbee session. */
    bool connectedLightSleepAllowed{false};
#endif

    /** Small state bundle used while parsing OTA element frames. */
    struct OtaStatus {
        /** OTA element tag identifier. */
        uint16_t tag{0};
        /** True once the first OTA frame provided the tag and total-size header. */
        bool tagReceived{false};
    } __attribute__((aligned(4)));
    /** OTA receive state for the currently running OTA session. */
    OtaStatus otaStatus{};

    /** Configures the sleepy end device and its polling interval, then runs the Zigbee stack. */
    static void zb_main_task(void* arg);
    /** Waits for and debounces the board-specific full-factory-reset button. */
    static void factory_reset_button_task(void* arg);
    /** Expires the bounded maintenance awake reason. */
    static void maintenance_timer_callback(TimerHandle_t timer);
    /** Releases the Identify awake reason when the requested effect duration expires. */
    static void identify_timer_callback(TimerHandle_t timer);
    /** Expires timed owners under the power-state mutex and re-arms an extended window. */
    void expire_awake_reason(app::AwakeReason reason, TimerHandle_t timer);
    /** Starts or stops the Identify awake window under the power-state mutex. */
    void set_identify_duration(std::chrono::seconds duration);
    /** Wakes the factory-reset task from the configured GPIO edge interrupt. */
    static void factory_reset_button_isr(void* arg);
    /** Returns true while the configured factory-reset input is active. */
    [[nodiscard]] bool is_factory_reset_button_pressed() const;
    /** Top-level Zigbee action callback registered with the stack. */
    static esp_err_t on_zb_action(esp_zb_core_action_callback_id_t callbackId, const void* message);
    /** Routes stack events to commissioning, connection recovery and sleep handling. */
    void handle_app_signal(esp_zb_app_signal_t* signal);
    /** Handles attribute writes from Zigbee, such as identify or debug-light commands. */
    static esp_err_t on_attr_changed(const esp_zb_zcl_set_attr_value_message_t* message);
    /** Handles OTA state-machine updates from the Zigbee stack. */
    static esp_err_t on_ota_upgrade_status(const esp_zb_zcl_ota_upgrade_value_message_t* message);
    /** Handles generic ZCL default responses emitted by the Zigbee stack. */
    static esp_err_t on_default_response(const esp_zb_zcl_cmd_default_resp_message_t* message);
    /** Receives APS confirmations and signals completion only for the pending explicit report. */
    static void on_report_confirm(esp_zb_apsde_data_confirm_t confirmation);
    /** Sends one frame to the coordinator and waits up to ten seconds for an APS ACK or disconnection. */
    [[nodiscard]] bool send_report(uint16_t cluster, const AttributeReport& report);
    /** Strips the OTA element header and validates the payload framing used by Espressif's OTA path. */
    esp_err_t on_ota_upgrade_data_message(uint32_t totalSize, void* payload, uint16_t payloadSize, void** outBuffer, uint16_t* outLength);
    /** Handles the OTA query-image response event from the server. */
    static esp_err_t on_ota_upgrade_query_image_resp(const esp_zb_zcl_ota_upgrade_query_image_resp_message_t* message);

    /** Creates the main sensor cluster list with the mandatory temperature sensor scaffold. */
    [[nodiscard]] esp_zb_cluster_list_t* setup_temp_sensor();
    /** Adds the Basic cluster and its string attributes to the main endpoint. */
    void setup_basic_cluster(const std::string& modelIdStr, const std::string& manufacturerStr, const std::string& versionStr);
    /** Adds the OTA client cluster to the main endpoint. */
    void setup_ota_cluster();
    /** Adds the humidity cluster to the main endpoint. */
    void setup_hum_cluster();
    /** Adds the pressure cluster to the main endpoint. */
    void setup_pressure_cluster();
    /** Adds the carbon dioxide cluster to the main endpoint. */
    void setup_co2_cluster();
    /** Creates the optional debug LED endpoint on boards that expose one. */
    void setup_debug_led_cluster();
    /** Adds the battery/power configuration cluster to the main endpoint. */
    void setup_battery_cluster();
#if defined(CONFIG_PM_ENABLE) && defined(CONFIG_HASS_ENVIRONMENT_SENSOR_SLEEP_MODE_LIGHT_SLEEP)
    /** Creates and acquires the PM lock that keeps factory-new or disconnected nodes awake. */
    void init_light_sleep_blocker();
    /** Updates the PM lock; the caller must hold powerStateMutex. */
    void sync_light_sleep_permission();
#endif
    /** Returns true when the device may currently enter Zigbee-controlled light sleep. */
    [[nodiscard]] bool is_light_sleep_allowed_now() const;
    /** Handles `CAN_SLEEP` by entering light sleep only when the application allows it. */
    void handle_can_sleep_signal();

    /** Updates the in-memory Zigbee temperature attribute. */
    void update_temp(int16_t temperatureCentiCelsius);
    /** Updates the in-memory Zigbee humidity attribute. */
    void update_hum(uint16_t humidityCentiPercent);
    /** Updates the in-memory Zigbee pressure attribute. */
    void update_pressure(int16_t pressureDeciKpa);
    /** Updates the in-memory Zigbee carbon dioxide attribute. */
    [[nodiscard]] bool update_co2(uint16_t co2Ppm);
    /** Stops/restarts stack-managed CO2 reporting without changing the cluster or stored value. */
    void set_co2_reporting_active(bool active);
    /** Updates the in-memory Zigbee battery attributes. */
    void update_battery(const models::QuantizedBatteryReading& battery);

    /** Writes the model identifier into the Basic cluster. */
    void set_model_id(const std::string& modelIdStr);
    /** Writes the manufacturer name into the Basic cluster. */
    void set_manufacturer(const std::string& manufacturerStr);
    /** Writes the firmware version string into the Basic cluster. */
    void set_version_details(const std::string& versionStr);
    /** Encodes a Zigbee character string and stores it into the Basic cluster. */
    void set_basic_attr(const std::string& basicAttrStr, std::vector<char>& basicAttrStrCache, esp_zb_zcl_basic_attr_t attrId);
    /** Schedules BDB commissioning after a small delay. */
    void schedule_commissioning(uint8_t modeMask) const;
};
} // namespace zigbee
