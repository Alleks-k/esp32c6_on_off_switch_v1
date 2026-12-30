#include "string.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "led_strip.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "zcl_utility.h"
#include "esp_zb_switch.h"

// Конфігурація вбудованого RGB LED на ESP32-C6
#define LED_PIN             GPIO_NUM_8
#define LED_STRIP_BLINK_MAX 1

// Пауза між спробами повернутися в мережу після невдалого запуску
#define START_RETRY_DELAY_MS 3000
// Пауза між спробами знайти мережу для нової лампи
#define JOIN_RETRY_DELAY_MS 1000

// Межі яскравості за стандартом Zigbee для ламп. На мінімумі команда «з увімкненням» вимикає лампу.
#define LEVEL_MIN 1
#define LEVEL_MAX 254
// Ресурс flash обмежений, а повзунок чи плавне згасання змінює яскравість багато разів: зберігаємо лише останню
#define LEVEL_SAVE_DELAY_MS 10000
// Стек встановлює яскравість через 100 мс після ввімкнення, тому перевіряємо її із запасом пізніше
#define LEVEL_RESTORE_DELAY_MS 300
#define LEVEL_NVS_NAMESPACE "lamp"
#define LEVEL_NVS_KEY       "level"

static const char *TAG = "ESP_ZB_LIGHT";
static led_strip_handle_t led_strip;

/* Доступ лише із задачі Zigbee або під її блокуванням. */
static bool light_on;
static uint8_t light_level = LEVEL_MAX; /* що показує LED; справжнє значення зберігає атрибут, див. current_level() */
static uint8_t saved_level = LEVEL_MAX;
static bool reset_ready; /* кнопку утримували 10 секунд: LED лишається червоним до перезапуску */

typedef struct light_bulb_device_params_s {
    esp_zb_ieee_addr_t ieee_addr;
    uint8_t  endpoint;
    uint16_t short_addr;
} light_bulb_device_params_t;

static switch_func_pair_t button_func_pair[] = {
    {GPIO_INPUT_IO_TOGGLE_SWITCH, SWITCH_ONOFF_TOGGLE_CONTROL}
};

/**
 * @brief Показати стан і яскравість лампи на LED
 */
static void update_led(void)
{
    if (reset_ready) {
        led_strip_set_pixel(led_strip, 0, 255, 0, 0);
    } else if (light_on) {
        /* Око сприймає яскравість нелінійно: з квадратом половина повзунка й виглядає як половина. */
        uint32_t green = ((uint32_t)light_level * light_level * 255 + LEVEL_MAX * LEVEL_MAX - 1) / (LEVEL_MAX * LEVEL_MAX);
        led_strip_set_pixel(led_strip, 0, 0, green, 0);
    } else {
        /* Вимикаємо (всі кольори в 0) */
        led_strip_clear(led_strip);
    }
    led_strip_refresh(led_strip);
}

static uint8_t valid_level(uint8_t level)
{
    return level < LEVEL_MIN ? LEVEL_MIN : level > LEVEL_MAX ? LEVEL_MAX : level;
}

/*
 * Вимикаючи лампу, стек опускає яскравість до мінімуму і повідомляє про це, а потім мовчки повертає атрибуту попереднє
 * значення. Тому обрану яскравість читаємо звідти, а не з останнього повідомлення.
 */
static uint8_t current_level(void)
{
    const esp_zb_zcl_attr_t *attr = esp_zb_zcl_get_attribute(HA_ONOFF_SWITCH_ENDPOINT,
                                                             ESP_ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL,
                                                             ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                                             ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_CURRENT_LEVEL_ID);
    return attr && attr->data_p ? valid_level(*(const uint8_t *)attr->data_p) : light_level;
}

static void load_level(void)
{
    nvs_handle_t nvs;
    uint8_t level = LEVEL_MAX;
    if (nvs_open(LEVEL_NVS_NAMESPACE, NVS_READONLY, &nvs) == ESP_OK) {
        (void)nvs_get_u8(nvs, LEVEL_NVS_KEY, &level);
        nvs_close(nvs);
    }
    saved_level = light_level = valid_level(level);
    ESP_LOGI(TAG, "Brightness: %u", light_level);
}

static void save_level_cb(uint8_t param)
{
    (void)param;
    /* Лампу погасили, опустивши яскравість до мінімуму: пам'ятаємо попередню. */
    uint8_t level = current_level();
    if (level == saved_level || (!light_on && level <= LEVEL_MIN)) {
        return;
    }
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(LEVEL_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_u8(nvs, LEVEL_NVS_KEY, level);
        if (err == ESP_OK) {
            err = nvs_commit(nvs);
        }
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Brightness is not saved: %s", esp_err_to_name(err));
        return;
    }
    saved_level = level;
    ESP_LOGI(TAG, "Brightness %u saved", level);
}

static void save_level_later(void)
{
    esp_zb_scheduler_alarm_cancel(save_level_cb, 0);
    esp_zb_scheduler_alarm(save_level_cb, 0, LEVEL_SAVE_DELAY_MS);
}

/* Лампу, яку погасили яскравістю, увімкнули без нової яскравості: повертаємо попередню. */
static void restore_level_cb(uint8_t param)
{
    (void)param;
    if (!light_on || current_level() > LEVEL_MIN || saved_level <= LEVEL_MIN) {
        return;
    }
    light_level = saved_level;
    esp_zb_zcl_set_attribute_val(HA_ONOFF_SWITCH_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_CURRENT_LEVEL_ID,
                                 &light_level, false);
    update_led();
}

static void set_light_on(bool on)
{
    if (on && !light_on) {
        esp_zb_scheduler_alarm_cancel(restore_level_cb, 0);
        esp_zb_scheduler_alarm(restore_level_cb, 0, LEVEL_RESTORE_DELAY_MS);
        light_level = current_level();
    }
    light_on = on;
    update_led();
}

static void set_light_level(uint8_t level)
{
    light_level = valid_level(level);
    update_led();
    save_level_later();
}

/**
 * @brief Обробник подій Zigbee (Action Handler)
 */
static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    esp_err_t ret = ESP_OK;
    switch (callback_id) {
    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID: {
        esp_zb_zcl_set_attr_value_message_t *set_attr_msg = (esp_zb_zcl_set_attr_value_message_t *)message;
        
        if (set_attr_msg->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF &&
            set_attr_msg->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) {
            
            if (set_attr_msg->attribute.data.value) {
                bool light_state = *(bool *)set_attr_msg->attribute.data.value;
                ESP_LOGI(TAG, "Zigbee command: LED is now %s", light_state ? "ON" : "OFF");
                set_light_on(light_state);
            }
        } else if (set_attr_msg->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL &&
                   set_attr_msg->attribute.id == ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_CURRENT_LEVEL_ID) {

            if (set_attr_msg->attribute.data.value) {
                set_light_level(*(uint8_t *)set_attr_msg->attribute.data.value);
                ESP_LOGI(TAG, "Zigbee command: brightness is now %u", light_level);
            }
        }
        break;
    }
    default:
        ESP_LOGI(TAG, "Receive Zigbee action callback ID: 0x%x", callback_id);
        break;
    }
    return ret;
}

/**
 * @brief Обробник фізичної кнопки
 */
static void zb_buttons_handler(switch_func_pair_t *button_func_pair)
{
    if (button_func_pair->func == SWITCH_ONOFF_TOGGLE_CONTROL) {
        /* Кнопка працює у власній задачі, тому доступ до стеку Zigbee лише під його блокуванням. */
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_zcl_attr_t *attr = esp_zb_zcl_get_attribute(HA_ONOFF_SWITCH_ENDPOINT, 
                                                           ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, 
                                                           ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, 
                                                           ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID);
        
        if (attr && attr->data_p) {
            bool current_state = *(bool *)attr->data_p;
            bool new_state = !current_state;
            
            esp_zb_zcl_set_attribute_val(HA_ONOFF_SWITCH_ENDPOINT, 
                                       ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, 
                                       ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, 
                                       ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, 
                                       &new_state, false);
            
            ESP_LOGI(TAG, "Physical button toggle: %d -> %d", current_state, new_state);
            set_light_on(new_state);
        }
        esp_zb_lock_release();
    } else if (button_func_pair->func == SWITCH_LONG_PRESS_REACHED) {
        /* Червоний: кнопку можна відпустити, лампа забуде мережу. */
        ESP_LOGW(TAG, "Button held, release it to forget the network");
        esp_zb_lock_acquire(portMAX_DELAY);
        reset_ready = true;
        update_led();
        esp_zb_lock_release();
    } else if (button_func_pair->func == SWITCH_LONG_PRESS_RELEASED) {
        /* Лише після відпускання: перезапуск із натиснутою BOOT залишив би плату в режимі прошивання. */
        ESP_LOGW(TAG, "Forgetting the network and restarting");
        esp_zb_lock_acquire(portMAX_DELAY);
        esp_zb_factory_reset();
        esp_zb_lock_release();
    }
}

/* Викликається один раз, щойно стек готовий: кнопка має працювати й без мережі. */
static esp_err_t deferred_driver_init(void)
{
    ESP_RETURN_ON_FALSE(switch_driver_init(button_func_pair, PAIR_SIZE(button_func_pair), zb_buttons_handler), 
                        ESP_FAIL, TAG, "Failed to initialize switch driver");
    return ESP_OK;
}

static void bdb_retry_cb(uint8_t mode)
{
    esp_zb_bdb_start_top_level_commissioning(mode);
}

/**
 * @brief Обробник сигналів Zigbee стеку
 */
void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p       = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        deferred_driver_init();
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Device started up %s", esp_zb_bdb_is_factory_new() ? "factory-new" : "rejoined");
            if (esp_zb_bdb_is_factory_new()) {
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            }
        } else {
            ESP_LOGW(TAG, "Failed to initialize Zigbee stack (status: %s)", esp_err_to_name(err_status));
            /* Координатор може бути ще недоступний (наприклад, після зникнення світла).
             * Мережу не стираємо, а пробуємо повернутися ще раз. */
            esp_zb_scheduler_alarm(bdb_retry_cb, ESP_ZB_BDB_MODE_INITIALIZATION, START_RETRY_DELAY_MS);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "Joined network successfully! PAN: 0x%04hx, Addr: 0x%04hx", 
                     esp_zb_get_pan_id(), esp_zb_get_short_address());
        } else {
            ESP_LOGI(TAG, "Network steering was not successful (status: %s), retrying...", esp_err_to_name(err_status));
            /* Не чекаємо тут: пауза в задачі Zigbee затримувала б кнопку. */
            esp_zb_scheduler_alarm(bdb_retry_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, JOIN_RETRY_DELAY_MS);
        }
        break;
    
    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        if (err_status == ESP_OK) {
            ESP_LOGW(TAG, "Device received Leave Request from Coordinator");
            ESP_LOGI(TAG, "Resetting to factory new state and restarting...");
            esp_zb_factory_reset(); 
        }
        break;

    default:
        ESP_LOGI(TAG, "ZDO signal: 0x%x, status: %s", sig_type, esp_err_to_name(err_status));
        break;
    }
}

/* Стандартна лампа On/Off і до неї Level Control. */
static esp_zb_ep_list_t *create_light_endpoint(void)
{
    esp_zb_on_off_light_cfg_t light_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
    esp_zb_cluster_list_t *clusters = esp_zb_on_off_light_clusters_create(&light_cfg);

    esp_zb_level_cluster_cfg_t level_cfg = {.current_level = light_level};
    uint8_t min_level = LEVEL_MIN;
    uint8_t max_level = LEVEL_MAX;
    esp_zb_attribute_list_t *level = esp_zb_level_cluster_create(&level_cfg);
    ESP_ERROR_CHECK(esp_zb_level_cluster_add_attr(level, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_MIN_LEVEL_ID, &min_level));
    ESP_ERROR_CHECK(esp_zb_level_cluster_add_attr(level, ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_MAX_LEVEL_ID, &max_level));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_level_cluster(clusters, level, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));

    esp_zb_endpoint_config_t endpoint_cfg = {
        .endpoint = HA_ONOFF_SWITCH_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_DIMMABLE_LIGHT_DEVICE_ID,
        .app_device_version = 0,
    };
    esp_zb_ep_list_t *endpoints = esp_zb_ep_list_create();
    ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(endpoints, clusters, endpoint_cfg));
    return endpoints;
}

static void esp_zb_task(void *pvParameters)
{
    /* Ініціалізація адресного світлодіода (led_strip) */
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_PIN,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rmt_config = {
        .resolution_hz = 10 * 1000 * 1000, // 10MHz
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip));
    
    led_strip_clear(led_strip);
    led_strip_refresh(led_strip);
    ESP_LOGI(TAG, "LED Strip initialized on GPIO %d", LED_PIN);

    esp_zb_cfg_t zb_nwk_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = false,
        .nwk_cfg = {
            .zed_cfg = {
                .ed_timeout = 30,
                .keep_alive = 3000
            }
        },
    };
    esp_zb_init(&zb_nwk_cfg);
    
    load_level();
    esp_zb_ep_list_t *esp_zb_ep_list = create_light_endpoint();
    
    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };
    esp_zcl_utility_add_ep_basic_manufacturer_info(esp_zb_ep_list, HA_ONOFF_SWITCH_ENDPOINT, &info);
    
    esp_zb_core_action_handler_register(zb_action_handler);
    esp_zb_device_register(esp_zb_ep_list);
    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };

    /* НАДІЙНА ІНІЦІАЛІЗАЦІЯ NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    
    /* ЗБІЛЬШЕНО СТЕК ДО 8192 */
    xTaskCreate(esp_zb_task, "Zigbee_main", 8192, NULL, 5, NULL);
}