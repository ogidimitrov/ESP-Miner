#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "global_state.h"
#include "nvs_config.h"
#include "vcore.h"
#include "thermal.h"
#include "power.h"
#include "asic.h"
#include "utils.h"
#include "asic_init.h"
#include "asic_reset.h"
#include "driver/uart.h"
#include "esp_timer.h"

#define POLL_RATE 100
#define MAX_TEMP 90.0
// Raised from 75: the user-facing cut-off is SHUTDOWN_TEMP below, which stops mining quietly and
// leaves the configured fan speed alone. This stays as the last-resort backstop that also forces
// the fan to 100 % and cuts clocks, so it must sit ABOVE SHUTDOWN_TEMP.
#define THROTTLE_TEMP 85.0
#define SHUTDOWN_TEMP 80.0

// Anything outside this band is a sensor fault, not a temperature: the EMC2101 reports 127 C
// for an open or shorted remote diode, and -1 means "not initialised". No reading outside the
// band may trip protection, ramp the fan or shave clocks.
#define MAX_PLAUSIBLE_TEMP 110.0

// How long a latched cut-off waits before retrying, at POLL_RATE 100 ms (120 s).
#define CUTOFF_DWELL_SAMPLES 1200
#define SAFE_TEMP 45.0

#define VOLTAGE_START_THROTTLE 4900
#define VOLTAGE_MIN_THROTTLE 3500
#define VOLTAGE_RANGE (VOLTAGE_START_THROTTLE - VOLTAGE_MIN_THROTTLE)

#define TPS546_THROTTLE_TEMP 105.0
#define TPS546_MAX_TEMP 145.0

#define ASIC_REDUCTION 100.0

// Consecutive over-temperature polls required before the safe-mode trip. Guards against a
// single bad sensor sample; 30 x POLL_RATE(100 ms) = ~3 s of sustained overheat.
#define OVERHEAT_CONFIRM_SAMPLES 30

static const char * TAG = "power_management";

static void mining_stop(GlobalState * GLOBAL_STATE)
{
    ESP_LOGI(TAG, "Stopping mining");

    // Wind frequency down to 50 MHz before cutting power. This also updates
    // the transition tracker so the ramp starts from 50 MHz on next start,
    // rather than the stale pre-reset frequency.
    GLOBAL_STATE->POWER_MANAGEMENT_MODULE.frequency_value = 50;
    GLOBAL_STATE->POWER_MANAGEMENT_MODULE.expected_hashrate = 0;

    ASIC_set_frequency(GLOBAL_STATE);
    ASIC_set_nonce_space(GLOBAL_STATE);

    // Cut ASIC power and hold in reset
    VCORE_set_voltage(GLOBAL_STATE, 0.0f);
    asic_hold_reset_low();

    // Mark uninitialized immediately so tasks stop issuing UART commands
    GLOBAL_STATE->ASIC_initalized = false;

    // Give tasks time to complete any in-progress UART operation
    vTaskDelay(500 / portTICK_PERIOD_MS);

    // Flush any stale data from the UART buffers
    uart_flush(UART_NUM_1);
    vTaskDelay(100 / portTICK_PERIOD_MS);

    ESP_LOGI(TAG, "Mining stopped");
}

static uint8_t mining_start(GlobalState * GLOBAL_STATE)
{
    ESP_LOGI(TAG, "Starting mining");

    // Restore voltage from NVS
    uint16_t voltage = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
    VCORE_set_voltage(GLOBAL_STATE, (double) voltage / 1000.0);

    // Wait for voltage to stabilize before touching the ASIC
    vTaskDelay(500 / portTICK_PERIOD_MS);

    // Clear any accumulated UART garbage before init
    uart_flush(UART_NUM_1);
    vTaskDelay(100 / portTICK_PERIOD_MS);

    POWER_MANAGEMENT_init_frequency(GLOBAL_STATE);
    // Stabilization delay of 2000ms prevents race conditions where tasks are
    // just starting to use the ASIC while power management tries to change frequency
    uint8_t chip_count = asic_initialize(GLOBAL_STATE, ASIC_INIT_RECOVERY, 2000);

    if (chip_count > 0) {
        ESP_LOGI(TAG, "Mining started successfully (%d chip(s))", chip_count);
    } else {
        ESP_LOGE(TAG, "Mining start failed - ASIC not detected");
    }

    return chip_count;
}

static float expected_hashrate(GlobalState * GLOBAL_STATE)
{
    return GLOBAL_STATE->POWER_MANAGEMENT_MODULE.frequency_value * GLOBAL_STATE->DEVICE_CONFIG.family.asic.small_core_count * GLOBAL_STATE->DEVICE_CONFIG.family.asic_count / 1000.0;
}

void POWER_MANAGEMENT_init_frequency(GlobalState * GLOBAL_STATE)
{
    float frequency = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);

    GLOBAL_STATE->POWER_MANAGEMENT_MODULE.frequency_value = frequency;
    GLOBAL_STATE->POWER_MANAGEMENT_MODULE.actual_frequency = 50.0;
    GLOBAL_STATE->POWER_MANAGEMENT_MODULE.expected_hashrate = expected_hashrate(GLOBAL_STATE);
    
    char expected_hashrate_str[16] = {0};
    suffixString(GLOBAL_STATE->POWER_MANAGEMENT_MODULE.expected_hashrate * 1e6, expected_hashrate_str, sizeof(expected_hashrate_str), 0);
    ESP_LOGI(TAG, "ASIC Frequency: %g MHz, Expected hashrate: %sH/s", frequency, expected_hashrate_str);
}

void POWER_MANAGEMENT_task(void * pvParameters)
{
    ESP_LOGI(TAG, "Starting");

    GlobalState * GLOBAL_STATE = (GlobalState *) pvParameters;

    PowerManagementModule * power_management = &GLOBAL_STATE->POWER_MANAGEMENT_MODULE;
    SystemModule * sys_module = &GLOBAL_STATE->SYSTEM_MODULE;

    POWER_MANAGEMENT_init_frequency(GLOBAL_STATE);
    
    float last_asic_frequency = power_management->frequency_value;

    vTaskDelay(500 / portTICK_PERIOD_MS);
    uint16_t last_core_voltage = 0.0;

    uint16_t last_known_asic_voltage = 0;
    float last_known_asic_frequency = 0.0;
    bool is_paused = false;

    while (1) {
        if (GLOBAL_STATE->SELF_TEST_MODULE.is_finished) {
            ESP_LOGI(TAG, "Stopped");
            vTaskDelete(NULL);
            return;
        }

        power_management->voltage = Power_get_input_voltage(GLOBAL_STATE);
        Power_get_output(GLOBAL_STATE, &power_management->power, &power_management->current);
        power_management->core_voltage = VCORE_get_voltage_mv(GLOBAL_STATE);

        power_management->chip_temp_avg = Thermal_get_chip_temp(GLOBAL_STATE);
        power_management->chip_temp2_avg = Thermal_get_chip_temp2(GLOBAL_STATE);

        power_management->vr_temp = Power_get_vreg_temp(GLOBAL_STATE);

        // Hard thermal cut-off: stop mining above SHUTDOWN_TEMP but leave the fan alone, so a
        // static (manual) fan speed stays quiet instead of ramping. Debounced like the overheat
        // trip below so one bad sensor sample cannot halt an otherwise healthy miner. Uses the
        // ordinary mining_paused path, so nothing is written to NVS and the fan is not touched.
        //
        // Only a *plausible* reading may trip it. A faulted remote diode reads 127 C (see
        // EMC2101_get_external_temp), which is what the sensor reports while the ASIC is
        // unpowered; acting on that latched the miner off at boot on 2026-12-06 and it stayed
        // off for five days, because nothing ever cleared the flag.
        const float chip_temp = power_management->chip_temp_avg;
        const bool chip_temp_valid = chip_temp > 0.0f && chip_temp <= MAX_PLAUSIBLE_TEMP;

        static uint16_t shutdown_samples = 0;
        static bool cut_off_latched = false;

        if (chip_temp_valid && chip_temp > SHUTDOWN_TEMP) {
            if (shutdown_samples < OVERHEAT_CONFIRM_SAMPLES) {
                shutdown_samples++;
            }
        } else {
            shutdown_samples = 0;
        }
        if (shutdown_samples >= OVERHEAT_CONFIRM_SAMPLES && !sys_module->mining_paused) {
            ESP_LOGE(TAG, "CHIP %.1fC EXCEEDS %.0fC CUT-OFF - shutting down mining (fan speed left as configured)", chip_temp, SHUTDOWN_TEMP);
            sys_module->mining_paused = true;
            sys_module->mining_pause_reason = MINING_PAUSE_THERMAL;
            cut_off_latched = true;
        }

        // Resume by itself, but NOT from the chip's own diode: mining_stop() cuts ASIC power and
        // sets ASIC_initalized = false, so chip_temp reads -1 for as long as the cut-off holds.
        // That is why the first version of this never cleared - the miner stayed off for a day.
        // The VR sensor stays powered, so judge the cooldown on it, and require a dwell so a
        // persistent fault shows up as a slow, logged retry loop rather than a rapid one.
        static uint16_t latched_samples = 0;
        if (cut_off_latched) {
            if (latched_samples < 0xFFFF) {
                latched_samples++;
            }
            const float vr_temp = power_management->vr_temp;
            const bool vr_valid = vr_temp > 0.0f && vr_temp <= MAX_PLAUSIBLE_TEMP;
            const bool cool = vr_valid && vr_temp < SHUTDOWN_TEMP - 20.0f;
            const bool dwelled = latched_samples >= CUTOFF_DWELL_SAMPLES;
            if (cool && dwelled) {
                ESP_LOGW(TAG, "VR %.1fC after %us - resuming mining after thermal cut-off",
                         vr_temp, (unsigned)(CUTOFF_DWELL_SAMPLES * POLL_RATE / 1000));
                if (sys_module->mining_pause_reason == MINING_PAUSE_THERMAL) {
                    sys_module->mining_paused = false;
                    sys_module->mining_pause_reason = MINING_PAUSE_NONE;
                }
                cut_off_latched = false;
                latched_samples = 0;
            }
        } else {
            latched_samples = 0;
        }

        // User pause, hardware fault, or all pools unreachable
        bool wants_stop = sys_module->mining_paused || sys_module->hardware_fault || sys_module->pools_unavailable;
        if (wants_stop && !is_paused) {
            mining_stop(GLOBAL_STATE);
            is_paused = true;
        } else if (!wants_stop && is_paused) {
            // mining_start() returns 0 when the ASIC does not answer. That result used to be
            // ignored and is_paused cleared anyway, leaving mining_paused=false with the ASIC
            // uninitialised - a silent 0 GH/s with no retry at all. Keep the paused state and
            // try again every 30 s until the chip comes back.
            static int64_t next_start_attempt_us = 0;
            if (esp_timer_get_time() >= next_start_attempt_us) {
                if (mining_start(GLOBAL_STATE) > 0) {
                    is_paused = false;
                    next_start_attempt_us = 0;
                } else {
                    next_start_attempt_us = esp_timer_get_time() + 30LL * 1000 * 1000;
                    ESP_LOGE(TAG, "ASIC init failed - retrying start in 30 s");
                }
            }
        }

        // If we've paused or have a hardware fault, skip doing anything else
        if (is_paused || sys_module->hardware_fault) {
            vTaskDelay(POLL_RATE / portTICK_PERIOD_MS);
            continue;
        }

        // Same plausibility rule as the cut-off above: a faulted sensor reads 127 C and must
        // not be able to trigger a throttle, which also shaves 100 MHz / 100 mV into NVS.
        const float chip_temp2 = power_management->chip_temp2_avg;
        const bool chip_temp2_valid = chip_temp2 > 0.0f && chip_temp2 <= MAX_PLAUSIBLE_TEMP;
        bool asic_overheat = (chip_temp_valid && chip_temp > THROTTLE_TEMP)
                             || (chip_temp2_valid && chip_temp2 > THROTTLE_TEMP);

        // Require the condition to persist before acting. A single glitched thermal sample
        // has been observed on this board jumping 60.4 C -> 86.6 C in 300 ms on a die that was
        // being held at 60 C with its fan at 50 %, which is physically impossible and used to
        // halt mining, pin the fan to 100 % and permanently shave 100 MHz / 100 mV off the
        // clocks. At POLL_RATE 100 ms this is ~3 s of genuine overheat before tripping.
        static uint16_t overheat_samples = 0;
        if (power_management->vr_temp > TPS546_THROTTLE_TEMP || asic_overheat) {
            if (overheat_samples < OVERHEAT_CONFIRM_SAMPLES) {
                overheat_samples++;
            }
        } else {
            overheat_samples = 0;
        }

        if (overheat_samples >= OVERHEAT_CONFIRM_SAMPLES && (power_management->frequency_value > 50 || power_management->voltage > 1000)) {
            overheat_samples = 0;
            if (power_management->chip_temp2_avg > 0) {
                ESP_LOGE(TAG, "OVERHEAT! VR: %fC ASIC1: %fC ASIC2: %fC", power_management->vr_temp, power_management->chip_temp_avg, power_management->chip_temp2_avg);
            } else {
                ESP_LOGE(TAG, "OVERHEAT! VR: %fC ASIC: %fC", power_management->vr_temp, power_management->chip_temp_avg);
            }

            last_known_asic_voltage = nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
            last_known_asic_frequency = nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);
            nvs_config_set_bool(NVS_CONFIG_AUTO_FAN_SPEED, false);
            nvs_config_set_u16(NVS_CONFIG_MANUAL_FAN_SPEED, 100);
            nvs_config_set_bool(NVS_CONFIG_OVERHEAT_MODE, true);
            ESP_LOGW(TAG, "Entering safe mode due to overheat condition. System operation halted.");
            mining_stop(GLOBAL_STATE);
            
            // Note: ASIC temperature readings are invalid when ASIC is powered down (returns -1)
            // For 600-series boards that use ASIC thermal diode, we rely on VR temp and fixed cooling time
            // For boards with EMC internal temp sensor, readings remain valid
            bool asic_temp_valid = GLOBAL_STATE->DEVICE_CONFIG.emc_internal_temp;
            int cooling_cycles = 0;
            const int MIN_COOLING_CYCLES = 6; // Minimum 30 seconds cooling
            
            while (cooling_cycles < MIN_COOLING_CYCLES || power_management->vr_temp > TPS546_THROTTLE_TEMP - 10) {
                vTaskDelay(5000 / portTICK_PERIOD_MS); // Wait 5 seconds
                cooling_cycles++;
                
                power_management->vr_temp = Power_get_vreg_temp(GLOBAL_STATE);
                
                // Only check ASIC temps if they're valid (not using ASIC thermal diode)
                if (asic_temp_valid) {
                    power_management->chip_temp_avg = Thermal_get_chip_temp(GLOBAL_STATE);
                    power_management->chip_temp2_avg = Thermal_get_chip_temp2(GLOBAL_STATE);
                    ESP_LOGW(TAG, "Safe mode active (cycle %d) - VR: %.1f°C ASIC1: %.1f°C ASIC2: %.1f°C",
                             cooling_cycles, power_management->vr_temp, power_management->chip_temp_avg, power_management->chip_temp2_avg);
                    
                    // Continue if ASIC temps still too high
                    if (power_management->chip_temp_avg >  SAFE_TEMP || power_management->chip_temp2_avg > SAFE_TEMP) {
                        cooling_cycles = 0; // Reset cycle count if still hot
                    }
                } else {
                    // For boards using ASIC thermal diode (600 series), rely on VR temp and time
                    ESP_LOGW(TAG, "Safe mode active (cycle %d/%d) - VR: %.1f°C (ASIC temps unavailable while powered down)",
                             cooling_cycles, MIN_COOLING_CYCLES, power_management->vr_temp);
                }
            }
            ESP_LOGI(TAG, "Temperature normalized after %d cooling cycles. Reinitializing ASIC...", cooling_cycles);
            
            uint16_t reduced_voltage = last_known_asic_voltage > ASIC_REDUCTION ? last_known_asic_voltage - ASIC_REDUCTION : 1000;
            float reduced_asic_frequency = last_known_asic_frequency > ASIC_REDUCTION ? last_known_asic_frequency - ASIC_REDUCTION : 400.0;

            // Never drop below the regulator's minimum core voltage. TPS546_set_vout()
            // rejects anything lower (out of range), which leaves the VR stuck in a
            // "power fault" — and the invalid value is persisted to NVS, so it survives
            // reboots. Frequency reduction still provides the cooling headroom.
            int16_t min_voltage = VCORE_get_voltage_min_mv(GLOBAL_STATE);
            if (min_voltage > 0 && reduced_voltage < min_voltage) {
                reduced_voltage = (uint16_t) min_voltage;
            }

            nvs_config_set_u16(NVS_CONFIG_ASIC_VOLTAGE, reduced_voltage);
            nvs_config_set_float(NVS_CONFIG_ASIC_FREQUENCY, reduced_asic_frequency);
            
            ESP_LOGI(TAG, "Restoring at reduced settings: %umV (was %umV), %.0f MHz (was %.0f MHz)",
                     reduced_voltage, last_known_asic_voltage, reduced_asic_frequency, last_known_asic_frequency);

            uint8_t chip_count = mining_start(GLOBAL_STATE);

            if (chip_count > 0) {
                // Frequency reduction will now be applied by normal power management loop
                nvs_config_set_bool(NVS_CONFIG_OVERHEAT_MODE, false);
                ESP_LOGI(TAG, "Resuming normal operation. Reduced frequency (%.0f MHz) will be applied automatically.", reduced_asic_frequency);
            }
        }

        uint16_t core_voltage = GLOBAL_STATE->SELF_TEST_MODULE.is_active
                                 ? GLOBAL_STATE->DEVICE_CONFIG.family.asic.default_voltage_mv
                                 : nvs_config_get_u16(NVS_CONFIG_ASIC_VOLTAGE);
        float asic_frequency = GLOBAL_STATE->SELF_TEST_MODULE.is_active
                                 ? GLOBAL_STATE-> DEVICE_CONFIG.family.asic.default_frequency_mhz
                                 : nvs_config_get_float(NVS_CONFIG_ASIC_FREQUENCY);

        if (core_voltage != last_core_voltage) {
            ESP_LOGI(TAG, "setting new vcore voltage to %umV", core_voltage);
            VCORE_set_voltage(GLOBAL_STATE, (double) core_voltage / 1000.0);
            last_core_voltage = core_voltage;
        }

        if (asic_frequency != last_asic_frequency) {
            ESP_LOGI(TAG, "New ASIC frequency requested: %g MHz (current: %g MHz)", asic_frequency, last_asic_frequency);
            
            power_management->frequency_value = asic_frequency;
            power_management->expected_hashrate = expected_hashrate(GLOBAL_STATE);

            ASIC_set_frequency(GLOBAL_STATE);
            ASIC_set_nonce_space(GLOBAL_STATE);
            
            last_asic_frequency = asic_frequency;
        }

        // Check for changing of overheat mode
        bool new_overheat_mode = nvs_config_get_bool(NVS_CONFIG_OVERHEAT_MODE);
        
        if (new_overheat_mode != sys_module->overheat_mode) {
            sys_module->overheat_mode = new_overheat_mode;
            ESP_LOGI(TAG, "Overheat mode updated to: %d", sys_module->overheat_mode);
        }

        VCORE_check_fault(GLOBAL_STATE);

        // looper:
        vTaskDelay(POLL_RATE / portTICK_PERIOD_MS);
    }
}
