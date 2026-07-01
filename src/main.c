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

static const char *TAG = "BAT_LED_DIAG";

// ================= 【硬件与算法高度定制参数】 =================
#define BOARD_LED_PIN         GPIO_NUM_15         // Beetle C6 板载 LED 固定在 GPIO15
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
static RTC_DATA_ATTR bool     enable_deep_sleep = false;
static RTC_DATA_ATTR uint32_t times_deep_sleep = 0;

static adc_cali_handle_t cali_handle = NULL;
static bool do_calibration = false;

// 1. 初始化 GPIO 引脚
static void init_gpio_peripherals(void) {
    // 配置 BOOT 按键 (GPIO9)
    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << INTERCEPT_BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn_conf);

    // 配置板载 LED (GPIO15)
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << BOARD_LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&led_conf);
    gpio_set_level(BOARD_LED_PIN, 0); // 默认关闭
}

// 2. 物理按键拦截检查
static void check_hardware_button_intercept(void) {
    esp_rom_delay_us(5000); // 5ms 硬件去抖动
    if (gpio_get_level(INTERCEPT_BUTTON_PIN) == 0) {
        enable_deep_sleep = false;
        ESP_LOGW(TAG, "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
        ESP_LOGW(TAG, "!!! 检测到 BOOT 按键按下！已强制拦截深度睡眠 !!!");
        ESP_LOGW(TAG, "!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");

        // 拦截成功后，LED 常亮 1 秒作为视觉确认
        gpio_set_level(BOARD_LED_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(1000));
        gpio_set_level(BOARD_LED_PIN, 0);
    }
}

// 3. 【全新升级】：LED 盲闪电压汇报函数
static void blink_battery_status(float voltage) {
    int blink_count = 0;
    uint32_t blink_speed_ms = 150; // 标准快闪间隔

    if (voltage >= 4.0f) {
        blink_count = 4; // 满电区间 -> 闪4下
    } else if (voltage >= 3.7f) {
        blink_count = 3; // 正常区间 -> 闪3下
    } else if (voltage >= 3.4f) {
        blink_count = 2; // 低电量 -> 闪2下
    } else {
        blink_count = 8; // 极度危险临界状态 -> 连闪8下暴躁警告
        blink_speed_ms = 70; // 极速闪烁
    }

    ESP_LOGI(TAG, ">>> [LED 盲闪诊断] 电池电压为 %.3fV，LED 将闪烁 %d 下汇报状态...", voltage, blink_count);

    for (int i = 0; i < blink_count; i++) {
        gpio_set_level(BOARD_LED_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(blink_speed_ms));
        gpio_set_level(BOARD_LED_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(blink_speed_ms));
    }
}

// 4. 串口非阻塞接收轮询
static bool check_stay_awake_command(uint32_t timeout_ms) {
    uint8_t rx_buffer[16];
    uint32_t elapsed = 0;
    const uint32_t interval_ms = 50;

    ESP_LOGI(TAG, ">>> [清醒窗口] 您有 %lu 毫秒的时间在串口输入 's' 阻止深睡...", timeout_ms);

    while (elapsed < timeout_ms) {
        int len = uart_read_bytes(CONFIG_ESP_CONSOLE_UART_NUM, rx_buffer, sizeof(rx_buffer) - 1, pdMS_TO_TICKS(interval_ms));
        if (len > 0) {
            for (int i = 0; i < len; i++) {
                if (rx_buffer[i] == 's' || rx_buffer[i] == 'S') return true;
            }
        }
        elapsed += interval_ms;
    }
    return false;
}

// ADC 原生配置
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

    // 配置通用控制台 UART0
    uart_config_t uart_config = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE };
    uart_param_config(CONFIG_ESP_CONSOLE_UART_NUM, &uart_config);
    uart_driver_install(CONFIG_ESP_CONSOLE_UART_NUM, 256, 0, 0, NULL, 0);

    // 初始化 GPIO 外设（按键与 LED）
    init_gpio_peripherals();

    if (wakeup_reason != ESP_SLEEP_WAKEUP_TIMER) {
        s_wakeup_count = 1;
        times_deep_sleep = 0;
        s_filtered_voltage = -1.0f;
        enable_deep_sleep = true;
        ESP_LOGI(TAG, "冷启动。状态寄存器已恢复默认标称。");
    }

    // 第一步：按键拦截检查
    check_hardware_button_intercept();

    // 第二步：采集电池电量（提前采集，以便在清醒窗口内用 LED 汇报电量）
    adc_oneshot_unit_handle_t adc_unit_handle = NULL;
    init_battery_adc(&adc_unit_handle);
    if (adc_unit_handle != NULL) {
        vTaskDelay(pdMS_TO_TICKS(30));
        uint32_t adc_raw_accum = 0;
        const int sample_cnt = 16;
        for (int i = 0; i < sample_cnt; i++) {
            int raw = 0;
            if (adc_oneshot_read(adc_unit_handle, BAT_ADC_CHANNEL, &raw) == ESP_OK) adc_raw_accum += raw;
            else i--;
            esp_rom_delay_us(50);
        }
        int adc_raw_avg = adc_raw_accum / sample_cnt;
        int voltage_mv = 0;
        if (do_calibration) {
            if (adc_cali_raw_to_voltage(cali_handle, adc_raw_avg, &voltage_mv) != ESP_OK) voltage_mv = (adc_raw_avg * 3300) / 4095;
        } else {
            voltage_mv = (adc_raw_avg * 3300) / 4095;
        }
        if (voltage_mv < 0) voltage_mv = 0;

        float current_voltage = (((float)voltage_mv / 1000.0f) * VOLTAGE_DIVIDER) + HIGH_IMPEDANCE_OFFSET;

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

        // 【执行盲闪】：在进入串口等待前，先用 LED 告诉主人电量
        blink_battery_status(s_filtered_voltage);

        // 极限硬防护死锁
        if (s_filtered_voltage <= BAT_SHUTDOWN_THRESH && wakeup_reason == ESP_SLEEP_WAKEUP_TIMER) {
            ESP_LOGE(TAG, "电量过低，锁定无限深度睡眠。");
            uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
            esp_deep_sleep_start();
        }
    }

    // 第三步：串口清醒窗口审查（在闪烁后执行，剩余时间提供给串口捕获）
    if (enable_deep_sleep) {
        if (check_stay_awake_command(GRACE_PERIOD_MS)) {
            enable_deep_sleep = false;
            ESP_LOGW(TAG, "!!! 深睡已被串口指令拦截 !!!");
        }
    }

    // 第四步：最终执行门限评估
    if (enable_deep_sleep) {
        times_deep_sleep++;
        ESP_LOGI(TAG, "配置下一次定时器休眠。即将进入深睡...");

        esp_sleep_enable_timer_wakeup(DEEP_SLEEP_TIME_SEC * 1000000ULL);
        uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);
        esp_deep_sleep_start();
    } else {
        ESP_LOGW(TAG, "【系统后门常开状态】...");
        while (1) {
            // 在常开调试状态下，让 LED 每隔 5 秒慢闪 1 次代表处于常开调试模式，防止您忘记拔掉电池
            gpio_set_level(BOARD_LED_PIN, 1);
            vTaskDelay(pdMS_TO_TICKS(100));
            gpio_set_level(BOARD_LED_PIN, 0);
            vTaskDelay(pdMS_TO_TICKS(4900));
        }
    }
}
