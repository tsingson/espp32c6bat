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
#include "driver/gpio.h"
#include "driver/uart_vfs.h"

static const char *TAG = "BAT_ULTIMATE_C6";

// ================= 【硬件与算法高度定制参数】 =================
#define INTERCEPT_BUTTON_PIN  GPIO_NUM_9          // Beetle C6 板载 BOOT 按键固定在 GPIO9
#define BAT_ADC_CHANNEL       ADC_CHANNEL_2
#define ADC_ATTEN             ADC_ATTEN_DB_12     // 适配 ESP-IDF v5.3 标准衰减
#define VOLTAGE_DIVIDER       2.0f

#define DEEP_SLEEP_TIME_SEC   120                 // 定时深睡 2 分钟 (120秒)
#define GRACE_PERIOD_MS       1500                // 串口接收指令的清醒窗口时间 (1.5秒)

#define BAT_VOLTAGE_MAX       4.20f
#define BAT_VOLTAGE_MIN       3.30f
#define BAT_SHUTDOWN_THRESH   3.00f

#define HIGH_IMPEDANCE_OFFSET 0.045f
#define EMA_ALPHA             0.3f

// ================= 【RTC 慢速内存数据保持区】 =================
static RTC_DATA_ATTR uint32_t s_wakeup_count = 0;
static RTC_DATA_ATTR float    s_filtered_voltage = -1.0f;
static RTC_DATA_ATTR bool     enable_deep_sleep = true;
static RTC_DATA_ATTR uint32_t times_deep_sleep = 0;

static adc_cali_handle_t cali_handle = NULL;
static bool do_calibration = false;

// 1. 物理按键强行拦截扫描
static void check_hardware_button_intercept(void) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << INTERCEPT_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    esp_rom_delay_us(5000); // 5ms 硬件去抖动

    if (gpio_get_level(INTERCEPT_BUTTON_PIN) == 0) {
        enable_deep_sleep = false;
        ESP_LOGW(TAG, "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        ESP_LOGW(TAG, "!!! 检测到 BOOT 按键（GPIO9）按下！已强制拦截深度睡眠 !!!");
        ESP_LOGW(TAG, "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
    }
}

// 2. 【彻底修复点】：安全无内存越界风险的串口非阻塞字节检查
static bool check_stay_awake_command(uint32_t timeout_ms) {
    uint8_t rx_buffer[8]; // 使用正规的局部数组缓冲区替代危险的单字节单成员变量
    uint32_t elapsed = 0;
    const uint32_t interval_ms = 50;

    ESP_LOGI(TAG, ">>> [清醒窗口] 您有 %lu 毫秒的时间在串口输入 's' 阻止深睡...", timeout_ms);

    while (elapsed < timeout_ms) {
        // 设置极短的阻塞等待时间（50ms），确保轮询总时间精准
        int len = uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, rx_buffer, sizeof(rx_buffer) - 1, pdMS_TO_TICKS(interval_ms));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                if (rx_buffer[i] == 's' || rx_buffer[i] == 'S') {
                    return true; // 捕获成功，安全退出
                }
            }
        }
        elapsed += interval_ms;
    }
    return false;
}

// ADC 配置初始化与去初始化
static void init_battery_adc(adc_oneshot_unit_handle_t *unit_handle) {
    adc_oneshot_unit_init_cfg_t init_config = { .unit_id = ADC_UNIT_1, .clk_src = 0 };
    if (adc_oneshot_new_unit(&init_config, unit_handle) != ESP_OK) return;
    adc_oneshot_chan_cfg_t chan_config = { .bitwidth = ADC_BITWIDTH_DEFAULT, .atten = ADC_ATTEN };
    adc_oneshot_config_channel(*unit_handle, BAT_ADC_CHANNEL, &chan_config);
    #if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_config = { .unit_id = ADC_UNIT_1, .chan = BAT_ADC_CHANNEL, .atten = ADC_ATTEN, .bitwidth = ADC_BITWIDTH_DEFAULT };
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

    // 显式拉起本地控制台 UART 驱动以供清醒窗口捕获输入
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_param_config(CONFIG_ESP_CONSOLE_UART_NUM, &uart_config);
    uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0);

    // 严密的冷启动校对判定
    if (wakeup_reason != ESP_SLEEP_WAKEUP_TIMER) {
        s_wakeup_count = 1;
        times_deep_sleep = 0;
        s_filtered_voltage = -1.0f;
        enable_deep_sleep = true;
        ESP_LOGI(TAG, "冷启动。状态寄存器已恢复标称默认值。");
    }

    // 第一检测点：物理按键拦截检查
    check_hardware_button_intercept();

    // 第二检测点：串口清醒时间窗口审查
    if (enable_deep_sleep) {
        if (check_stay_awake_command(GRACE_PERIOD_MS)) {
            enable_deep_sleep = false;
            ESP_LOGW(TAG, "!!! 深睡已被串口指令成功拦截 !!!");
        }
    }

    // 三代高稳定性电量采集段（16次过采样，平滑长周期读数）
    adc_oneshot_unit_handle_t adc_unit_handle = NULL;
    init_battery_adc(&adc_unit_handle);
    if (adc_unit_handle != NULL) {
        vTaskDelay(pdMS_TO_TICKS(30));
        uint32_t adc_raw_accum = 0;
        const int sample_cnt = 16;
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

        float current_voltage = (((float)voltage_mv / 1000.0f) * VOLTAGE_DIVIDER) + HIGH_IMPEDANCE_OFFSET;

        // 跨越 2 分钟长周期的一阶滑动低通滤波算法保护
        if (s_filtered_voltage < 0.0f) {
            s_filtered_voltage = current_voltage;
        } else {
            s_filtered_voltage = (EMA_ALPHA * current_voltage) + ((1.0f - EMA_ALPHA) * s_filtered_voltage);
        }

        float battery_percentage = ((s_filtered_voltage - BAT_VOLTAGE_MIN) / (BAT_VOLTAGE_MAX - BAT_VOLTAGE_MIN)) * 100.0f;
        if (battery_percentage > 100.0f) battery_percentage = 100.0f;
        if (battery_percentage < 0.0f)   battery_percentage = 0.0f;

        ESP_LOGI(TAG, "唤醒序号:%lu | 深睡总数:%lu | 电压:%.3fV | 电量:%.1f%%",
                 s_wakeup_count, times_deep_sleep, s_filtered_voltage, battery_percentage);

        deinit_battery_adc(adc_unit_handle);

        if (s_filtered_voltage <= BAT_SHUTDOWN_THRESH && wakeup_reason == ESP_SLEEP_WAKEUP_TIMER) {
            // 达到 3.0V 硬件隔离红线，不给任何清醒状态直接物理锁死，杜绝长周期微放电损坏锂电芯
            ESP_LOGE(TAG, "电量过低，启动电池硬件隔离保护机制，强行锁死睡眠。");
            uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
            esp_deep_sleep_start();
        }
    }

    // 状态提交与深睡激活
    if (enable_deep_sleep) {
        times_deep_sleep++;
        ESP_LOGI(TAG, "即将进入第 #%lu 次深睡休眠，2 分钟后自动唤醒...", times_deep_sleep);

        esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIME_SEC * 1000000ULL);
        uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
        esp_deep_sleep_start();
    } else {
        ESP_LOGW(TAG, "【后门长效开启】深睡已被完全挂起。设备转入不间断工作流...");
        while (1) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
}
