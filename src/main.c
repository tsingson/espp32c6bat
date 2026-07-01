#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/uart.h"

static const char *TAG = "BAT_ULTIMATE";

// ================= 【硬件与算法高度定制参数】 =================
#define BAT_ADC_CHANNEL       ADC_CHANNEL_2
#define ADC_ATTEN             ADC_ATTEN_DB_12     // 适配 ESP-IDF v5.3 标准衰减
#define VOLTAGE_DIVIDER       2.0f

#define DEEP_SLEEP_TIME_SEC   300// 10

#define BAT_VOLTAGE_MAX       4.20f
#define BAT_VOLTAGE_MIN       3.30f
#define BAT_SHUTDOWN_THRESH   3.00f

// 1M+1M高阻抗偏置补偿电压 (单位: 伏特)
#define HIGH_IMPEDANCE_OFFSET 0.045f

// 跨睡眠周期指数平滑系数 (0.0f ~ 1.0f)
#define EMA_ALPHA             0.3f

// ================= 【RTC 慢速内存数据保持区】 =================
static RTC_DATA_ATTR uint32_t s_wakeup_count = 0;
static RTC_DATA_ATTR float    s_filtered_voltage = -1.0f;

static adc_cali_handle_t cali_handle = NULL;
static bool do_calibration = false;

// 资源高效配置
static void init_battery_adc(adc_oneshot_unit_handle_t *unit_handle) {
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
        .clk_src = 0,
    };
    if (adc_oneshot_new_unit(&init_config, unit_handle) != ESP_OK) return;

    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = ADC_ATTEN,
    };
    adc_oneshot_config_channel(*unit_handle, BAT_ADC_CHANNEL, &chan_config);

    #if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = BAT_ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_config, &cali_handle) == ESP_OK) do_calibration = true;
    #endif
}

static void deinit_battery_adc(adc_oneshot_unit_handle_t unit_handle) {
    if (do_calibration && cali_handle != NULL) {
        #if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_delete_scheme_curve_fitting(cali_handle);
        #endif
        cali_handle = NULL;
    }
    if (unit_handle != NULL) adc_oneshot_del_unit(unit_handle);
}

void app_main(void) {
    s_wakeup_count++;
    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();

    adc_oneshot_unit_handle_t adc_unit_handle = NULL;
    init_battery_adc(&adc_unit_handle);

    if (adc_unit_handle == NULL) goto enter_sleep;

    // 硬件RC充放电建立时间稳定
    vTaskDelay(pdMS_TO_TICKS(30));

    // 进行过采样（8次采样）
    uint32_t adc_raw_accum = 0;
    const int sample_cnt = 8;
    for (int i = 0; i < sample_cnt; i++) {
        int raw = 0;
        if (adc_oneshot_read(adc_unit_handle, BAT_ADC_CHANNEL, &raw) == ESP_OK) {
            adc_raw_accum += raw;
        } else {
            i--;
        }
        esp_rom_delay_us(50);
    }
    int adc_raw_avg = adc_raw_accum / sample_cnt;

    int voltage_mv = 0;
    if (do_calibration) {
        if (adc_cali_raw_to_voltage(cali_handle, adc_raw_avg, &voltage_mv) != ESP_OK) {
            voltage_mv = (adc_raw_avg * 3300) / 4095;
        }
    } else {
        voltage_mv = (adc_raw_avg * 3300) / 4095;
    }

    if (voltage_mv < 0) voltage_mv = 0;

    // 基础分压转换 + 阻抗失真偏置修正
    float current_voltage = (((float)voltage_mv / 1000.0f) * VOLTAGE_DIVIDER) + HIGH_IMPEDANCE_OFFSET;

    // 历史跨睡眠周期滤波
    if (s_filtered_voltage < 0.0f || wakeup_reason != ESP_SLEEP_WAKEUP_TIMER) {
        s_filtered_voltage = current_voltage;
    } else {
        s_filtered_voltage = (EMA_ALPHA * current_voltage) + ((1.0f - EMA_ALPHA) * s_filtered_voltage);
    }

    // 基于滤波值计算最终电量
    float battery_percentage = ((s_filtered_voltage - BAT_VOLTAGE_MIN) / (BAT_VOLTAGE_MAX - BAT_VOLTAGE_MIN)) * 100.0f;
    if (battery_percentage > 100.0f) battery_percentage = 100.0f;
    if (battery_percentage < 0.0f)   battery_percentage = 0.0f;

    // 串口单行打印
    ESP_LOGI(TAG, "Count:%lu | RawV:%.3fV | FilterV:%.3fV | Bat:%.1f%%",
             s_wakeup_count, current_voltage, s_filtered_voltage, battery_percentage);

    deinit_battery_adc(adc_unit_handle);

    // 低电量硬件安全隔离
    if (s_filtered_voltage <= BAT_SHUTDOWN_THRESH && wakeup_reason == ESP_SLEEP_WAKEUP_TIMER) {
        ESP_LOGE(TAG, "Critical Battery (%.3fV). Permanent sleep protecting battery.", s_filtered_voltage);
        uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
        esp_deep_sleep_start();
    }

enter_sleep:
    // 【已移除引发崩溃的强制电源配置函数，交由系统默认全自动化管理】
    esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIME_SEC);
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
    esp_deep_sleep_start();
}
