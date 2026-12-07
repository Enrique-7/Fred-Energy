#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include <esp_task_wdt.h> //Vigilancia de tareas
#include <esp_log.h>      //Registro de eventos
#include "esp_system.h"
#include "math.h"




#define ACS712_CHANNEL ADC_CHANNEL_6   // GPIO34
#define VOLTAGE_CHANNEL ADC_CHANNEL_7  // GPIO35
#define ADC_ATTEN ADC_ATTEN_DB_12
#define SENSITIVITY 0.1850068f
#define R1 10000.0f
#define R2 20000.0f
#define DIVIDER_FACTOR ((R1+R2)/R2)
#define RV1 47000.0f
#define RV2 10000.0f
#define VOLTAGE_DIVIDER_FACTOR ((RV1+RV2)/RV2)
#define NUM_SAMPLES 128
#define ZERO_SAMPLES 1000
#define ADC_FILTER_ALPHA 0.8f
#define INA_FILTER_ALPHA 1.0f

#define I2C_SDA_GPIO 21
#define I2C_SCL_GPIO 22
#define TCA9548A_ADDR 0x70
#define INA219_ADDR 0x40
#define LCD_ADDR 0x27
#define OLED_ADDR 0x3C
#define NUM_SENSORS 4
static const uint8_t INA_CHANNELS[NUM_SENSORS] = {2, 3, 4, 5};
#define LCD_COLS 16

#define INA_ZERO_THRESHOLD  0.001f
#define ACS_ZERO_THRESHOLD  0.010f


#define LCD_ROWS 2
#define OLED_WIDTH 128
#define OLED_HEIGHT 64

//INA ADDRS
#define REG_CONFIG 0x00
#define REG_SHUNT 0x01
#define REG_BUS 0x02
#define SHUNT_RESISTOR 0.1f
#define INA219_CONFIG 0x3FFF



#define LCD_RS 0x01
#define LCD_EN 0x04
#define LCD_BL 0x08

#define PWM_FREQUENCY 1000
#define PWM_MODE LEDC_LOW_SPEED_MODE
#define PWM_TIMER LEDC_TIMER_0
#define PWM_RESOLUTION LEDC_TIMER_8_BIT
#define PWM_MAX 255
#define LED_1_GPIO 2
#define LED_2_GPIO 5
#define LED_3_GPIO 18
#define MOSFET_PWM 4
#define LED_1_DUTY 95
#define LED_2_DUTY 95
#define LED_3_DUTY 95
#define MOSFET_DUTY 100

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t tca_handle, ina219_handle, lcd_handle, oled_handle;
static bool lcd_disponible = false;
static bool oled_disponible = false;
static uint8_t oledBuffer[1024];
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t cali_handle;
static float zeroVoltage = 2.6550f;
struct Medicion { float voltaje, corriente, potencia; bool valido; };
static Medicion mediciones[NUM_SENSORS] = {};

struct LowPassFilter {
    float value = 0.0f;
    bool initialized = false;
};

static LowPassFilter current_voltage_filter;
static LowPassFilter source_voltage_filter;
static LowPassFilter ina_voltage_filters[NUM_SENSORS];
static LowPassFilter ina_current_filters[NUM_SENSORS];

static float lowPassFilter(float input, LowPassFilter &filter, float alpha) {
    if (!filter.initialized) {
        filter.value = input;
        filter.initialized = true;
    } else {
        filter.value += alpha * (input - filter.value);
    }
    return filter.value;
}

static esp_timer_handle_t measurement_timer_handle;
static esp_timer_handle_t lcd_timer_handle;

static volatile bool measurement_interrupt_flag = false;
static volatile bool lcd_interrupt_flag = false;

static void measurementTimerInterrupt(void *) {
    measurement_interrupt_flag = true;
}

static void lcdTimerInterrupt(void *) {
    lcd_interrupt_flag = true;
}

static void startPeriodicTimer(
    esp_timer_handle_t *timer_handle,
    esp_timer_cb_t callback,
    const char *name,
    uint64_t period_us
) {
    esp_timer_create_args_t args = {};
    args.callback = callback;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = name;
    args.skip_unhandled_events = true;

    ESP_ERROR_CHECK(esp_timer_create(&args, timer_handle));
    ESP_ERROR_CHECK(esp_timer_start_periodic(*timer_handle, period_us));
}






static void i2c_init() {
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = I2C_NUM_0;
    cfg.sda_io_num = (gpio_num_t)I2C_SDA_GPIO;
    cfg.scl_io_num = (gpio_num_t)I2C_SCL_GPIO;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus_handle));
    i2c_device_config_t dev = {};
    dev.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev.scl_speed_hz = 100000;
    dev.device_address = TCA9548A_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev, &tca_handle));
    dev.device_address = INA219_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev, &ina219_handle));
    dev.device_address = LCD_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev, &lcd_handle));
    dev.device_address = OLED_ADDR;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev, &oled_handle));
    lcd_disponible = (i2c_master_probe(bus_handle, LCD_ADDR, 200) == ESP_OK);
    oled_disponible = (i2c_master_probe(bus_handle, OLED_ADDR, 200) == ESP_OK);
    printf("LCD: %s | OLED: %s\n", lcd_disponible ? "OK" : "NO", oled_disponible ? "OK" : "NO");
    ESP_ERROR_CHECK(i2c_master_probe(bus_handle, TCA9548A_ADDR, 200));
    uint8_t off = 0;
    ESP_ERROR_CHECK(i2c_master_transmit(tca_handle, &off, 1, 1000));
}
static esp_err_t seleccionar_canal(uint8_t canal) {
    if (canal >= 8) return ESP_ERR_INVALID_ARG;
    uint8_t mask = (uint8_t)(1U << canal);
    return i2c_master_transmit(tca_handle, &mask, 1, 1000);
}
static esp_err_t writeRegister(uint8_t reg, uint16_t value) {
    uint8_t data[3] = {reg, (uint8_t)(value >> 8), (uint8_t)value};
    return i2c_master_transmit(ina219_handle, data, sizeof(data), 1000);
}
static esp_err_t readRegister(uint8_t reg, uint16_t *value) {
    uint8_t bytes[2] = {};
    esp_err_t err = i2c_master_transmit_receive(ina219_handle, &reg, 1, bytes, 2, 1000);
    if (err == ESP_OK) *value = ((uint16_t)bytes[0] << 8) | bytes[1];
    return err;
}

static void configure_sensors() {
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) {

        esp_err_t err = seleccionar_canal(INA_CHANNELS[i]);

        if (err == ESP_OK)
            err = writeRegister(REG_CONFIG, INA219_CONFIG);

        printf("INA%u canal %u: %s\n",
               i + 1, INA_CHANNELS[i], esp_err_to_name(err));
    }
}



static void pwm_init() {
    ledc_timer_config_t t = {};
    t.speed_mode = PWM_MODE;
    t.duty_resolution = PWM_RESOLUTION;
    t.timer_num = PWM_TIMER;
    t.freq_hz = PWM_FREQUENCY;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    const int pins[4] = {LED_1_GPIO, LED_2_GPIO, LED_3_GPIO, MOSFET_PWM};
    for (int i=0; i<4; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num = pins[i];
        c.speed_mode = PWM_MODE;
        c.channel = (ledc_channel_t)i;
        c.intr_type = LEDC_INTR_DISABLE;
        c.timer_sel = PWM_TIMER;
        c.duty = 0;
        c.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
}
static void set_pwm(ledc_channel_t channel, int percentage) {
    if (percentage < 0) percentage = 0;
    if (percentage > 100) percentage = 100;
    uint32_t duty = (uint32_t)(percentage * PWM_MAX / 100);
    ESP_ERROR_CHECK(ledc_set_duty(PWM_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(PWM_MODE, channel));
}

void adc_init() {

    adc_oneshot_unit_init_cfg_t init_config = {};

    init_config.unit_id = ADC_UNIT_1;
    init_config.ulp_mode = ADC_ULP_MODE_DISABLE;

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &init_config,
            &adc_handle
        )
    );

    adc_oneshot_chan_cfg_t channel_config = {};

    channel_config.atten = ADC_ATTEN;
    channel_config.bitwidth = ADC_BITWIDTH_12;

    // ADC corriente GPIO34
    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            ACS712_CHANNEL,
            &channel_config
        )
    );

    // ADC voltaje GPIO35
    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            VOLTAGE_CHANNEL,
            &channel_config
        )
    );

    // Calibracion ADC
    adc_cali_line_fitting_config_t cali_config = {};

    cali_config.unit_id = ADC_UNIT_1;
    cali_config.atten = ADC_ATTEN;
    cali_config.bitwidth = ADC_BITWIDTH_12;
    cali_config.default_vref = 1100;

    ESP_ERROR_CHECK(
        adc_cali_create_scheme_line_fitting(
            &cali_config,
            &cali_handle
        )
    );

    printf("ADC inicializado correctamente\n");
}

// LEER VOLTAJE DE UN CANAL ADC

float readADCVoltage( adc_channel_t channel,int samples) {

    float voltageSum = 0.0f;

    for (int i = 0; i < samples; i++) {

        int raw = 0;
        int voltage_mV = 0;

        ESP_ERROR_CHECK( adc_oneshot_read(adc_handle,channel,&raw));

        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle,raw,&voltage_mV));

        float adcVoltage = voltage_mV / 1000.0f;

        voltageSum += adcVoltage;
    }

    return voltageSum / samples;
}


// LEER VOLTAJE ACS712


float readCurrentSensorVoltage(int samples) {

    
    float adcVoltage = readADCVoltage(ACS712_CHANNEL, samples);

    return adcVoltage * DIVIDER_FACTOR;
}

// LEER VOLTAJE DE LA FUENTE  12 V


float readSourceVoltage(int samples) {

    float adcVoltage =
        readADCVoltage(VOLTAGE_CHANNEL, samples);

    return adcVoltage * VOLTAGE_DIVIDER_FACTOR;
}


// CALIBRAR ACS712

void calibrateACS712() {

    printf("\nCalibrando ACS712...\n");
    printf("No debe circular corriente.\n");

    vTaskDelay(pdMS_TO_TICKS(5000));

    zeroVoltage = readCurrentSensorVoltage(ZERO_SAMPLES);

    printf("Calibracion completada\n");
    printf("Voltaje cero: %.4f V\n", zeroVoltage);
}

static void oled_command(uint8_t cmd) {
    if (!oled_disponible) return;
    uint8_t data[2] = {0x00, cmd};
    ESP_ERROR_CHECK(i2c_master_transmit(oled_handle, data, sizeof(data), 1000));
}

void oled_init() {

    if (!oled_disponible) return;

    const uint8_t commands[] = {

        0xAE,       // Display OFF
        0xD5, 0x80, // Clock
        0xA8, 0x3F, // Multiplex 64
        0xD3, 0x00, // Display offset
        0x40,       // Start line
        0x8D, 0x14, // Charge pump
        0x20, 0x02, // Page addressing
        0xA1,       // Segment remap
        0xC8,       // COM scan
        0xDA, 0x12, // COM pins
        0x81, 0x7F, // Contrast
        0xD9, 0xF1, // Precharge
        0xDB, 0x40, // VCOM
        0xA4,       // RAM display
        0xA6,       // Normal display
        0x2E,       // Scroll OFF
        0xAF        // Display ON
    };

    for (size_t i = 0;
         i < sizeof(commands); i++) {

        oled_command(commands[i]);
    }

    memset(oledBuffer, 0, sizeof(oledBuffer));

    printf("OLED SSD1306 inicializada\n");
}

// ============================================
// FUENTE DE CARACTERES 5x7
// ============================================

const uint8_t* getGlyph(char c) {

    static const uint8_t blank[5] =
        {0,0,0,0,0};

    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E}, // 0
        {0x00,0x42,0x7F,0x40,0x00}, // 1
        {0x42,0x61,0x51,0x49,0x46}, // 2
        {0x21,0x41,0x45,0x4B,0x31}, // 3
        {0x18,0x14,0x12,0x7F,0x10}, // 4
        {0x27,0x45,0x45,0x45,0x39}, // 5
        {0x3C,0x4A,0x49,0x49,0x30}, // 6
        {0x01,0x71,0x09,0x05,0x03}, // 7
        {0x36,0x49,0x49,0x49,0x36}, // 8
        {0x06,0x49,0x49,0x29,0x1E}  // 9
    };

    if (c >= '0' && c <= '9') {
        return digits[c - '0'];
    }

    static const uint8_t A[5] =
        {0x7E,0x11,0x11,0x11,0x7E};

    static const uint8_t C[5] =
        {0x3E,0x41,0x41,0x41,0x22};

    static const uint8_t E[5] =
        {0x7F,0x49,0x49,0x49,0x41};

    static const uint8_t I[5] =
        {0x00,0x41,0x7F,0x41,0x00};

    static const uint8_t J[5] =
        {0x20,0x40,0x41,0x3F,0x01};

    static const uint8_t L[5] =
        {0x7F,0x40,0x40,0x40,0x40};

    static const uint8_t N[5] =
        {0x7F,0x02,0x0C,0x10,0x7F};

    static const uint8_t O[5] =
        {0x3E,0x41,0x41,0x41,0x3E};

    static const uint8_t P[5] =
        {0x7F,0x09,0x09,0x09,0x06};

    static const uint8_t R[5] =
        {0x7F,0x09,0x19,0x29,0x46};

    static const uint8_t T[5] =
        {0x01,0x01,0x7F,0x01,0x01};

    static const uint8_t V[5] =
        {0x1F,0x20,0x40,0x20,0x1F};

    static const uint8_t W[5] =
        {0x7F,0x20,0x18,0x20,0x7F};

    static const uint8_t colon[5] =
        {0x00,0x36,0x36,0x00,0x00};

    static const uint8_t dot[5] =
        {0x00,0x60,0x60,0x00,0x00};

    static const uint8_t minus[5] =
        {0x08,0x08,0x08,0x08,0x08};

    switch (c) {

        case 'A': return A;
        case 'C': return C;
        case 'E': return E;
        case 'I': return I;
        case 'J': return J;
        case 'L': return L;
        case 'N': return N;
        case 'O': return O;
        case 'P': return P;
        case 'R': return R;
        case 'T': return T;
        case 'V': return V;
        case 'W': return W;
        case ':': return colon;
        case '.': return dot;
        case '-': return minus;

        default: return blank;
    }
}


// TEXTO NORMAL 6x8


void oled_text(int x, int page, const char* str) {

    if (page < 0 || page > 7) return;

    while (*str && x < OLED_WIDTH) {

        const uint8_t* glyph = getGlyph(*str);

        for (int i = 0; i < 5; i++) {

            if (x >= 0 && x < OLED_WIDTH) {

                oledBuffer[page * 128 + x] =
                    glyph[i];
            }

            x++;
        }

        if (x >= 0 && x < OLED_WIDTH) {
            oledBuffer[page * 128 + x] = 0;
        }

        x++;
        str++;
    }
}

// TEXTO GRANDE 12x16



void oled_text_big(int x, int page,
                   const char* str) {

    if (page < 0 || page > 6) return;

    while (*str && x + 12 <= OLED_WIDTH) {

        const uint8_t* glyph = getGlyph(*str);

        for (int col = 0; col < 6; col++) {

            uint8_t pixels =
                (col < 5) ? glyph[col] : 0;

            uint16_t expanded = 0;

            // Escalar verticalmente x2
            for (int bit = 0; bit < 8; bit++) {

                if (pixels & (1 << bit)) {

                    expanded |=
                        (uint16_t)3 << (bit * 2);
                }
            }

            // Escalar horizontalmente x2
            for (int dx = 0; dx < 2; dx++) {

                int px = x + col * 2 + dx;

                oledBuffer[page * 128 + px] =
                    expanded & 0xFF;

                oledBuffer[(page + 1) * 128 + px] =
                    (expanded >> 8) & 0xFF;
            }
        }

        x += 12;
        str++;
    }
}


// ACTUALIZAR PANTALLA


void oled_update() {
    if (!oled_disponible) return;

    for (int page = 0; page < 8; page++) {

        oled_command(0xB0 + page);

        oled_command(0x00);
        oled_command(0x10);

        uint8_t data[129];

        data[0] = 0x40;

        memcpy(
            &data[1],
            &oledBuffer[page * 128],
            128
        );

        ESP_ERROR_CHECK(
            i2c_master_transmit(
                oled_handle,
                data,
                sizeof(data),
                1000
            )
        );
    }
}


// MOSTRAR VOLTAJE, CORRIENTE Y POTENCIA


void oled_show(float voltaje,
               float corriente,
               float potencia) {

    memset(oledBuffer, 0, sizeof(oledBuffer));

    char line[20];

    // VOLTAJE


    oled_text_big(0, 0, "V");

    snprintf(
        line,
        sizeof(line),
        "%.2f",
        voltaje
    );

    oled_text_big(55, 0, line);

    // CORRIENTE
  
    oled_text_big(0, 3, "A");

    snprintf(
        line,
        sizeof(line),
        "%.3f",
        corriente
    );

    oled_text_big(55, 3, line);

    // POTENCIA
 

    oled_text_big(0, 6, "W");

    snprintf(
        line,
        sizeof(line),
        "%.2f",
        potencia
    );

    oled_text_big(55, 6, line);

    oled_update();
}


//LCD expansión i2c
static esp_err_t lcd_expander(uint8_t b) {
    return i2c_master_transmit(lcd_handle, &b, 1, 1000);
}

//Funciones auxiliares lcd

static void lcd_nibble(uint8_t nibble, bool rs) {
    if (!lcd_disponible) return;
    uint8_t b = (uint8_t)((nibble & 0x0F) << 4);
    b |= LCD_BL | (rs ? LCD_RS : 0);
    lcd_expander(b | LCD_EN);
    esp_rom_delay_us(2);
    lcd_expander(b & (uint8_t)~LCD_EN);
    esp_rom_delay_us(50);
}

static void lcd_byte(uint8_t b, bool rs) {
    lcd_nibble(b >> 4, rs);
    lcd_nibble(b & 0x0F, rs);
}

static void lcd_cmd(uint8_t c) {
    lcd_byte(c, false);
    if (c == 0x01 || c == 0x02) vTaskDelay(pdMS_TO_TICKS(3));
}

static void lcd_data(uint8_t c) { lcd_byte(c, true); }



//Inicializar LCD

static void lcd_init() {
    if (!lcd_disponible) return;
    vTaskDelay(pdMS_TO_TICKS(60));
    lcd_nibble(0x03, false);
    vTaskDelay(pdMS_TO_TICKS(5));
    lcd_nibble(0x03, false);
    esp_rom_delay_us(200);
    lcd_nibble(0x03, false);
    lcd_nibble(0x02, false);  // Interfaz de 4 bits
    lcd_cmd((LCD_ROWS > 1) ? 0x28 : 0x20);
    lcd_cmd(0x08);  // Display off
    lcd_cmd(0x01);  // Clear
    lcd_cmd(0x06);  // Cursor incrementa
    lcd_cmd(0x0C);  // Display on, cursor off
}


//LCD posicion
static void lcd_pos(uint8_t col, uint8_t fila) {
    static const uint8_t offsets[4] = {0x00, 0x40, 0x14, 0x54};
    if (fila >= LCD_ROWS) return;
    lcd_cmd((uint8_t)(0x80 | (offsets[fila] + col)));
}


// Rellena con espacios para borrar los caracteres antiguos de la fila.
static void lcd_linea(uint8_t fila, const char *texto) {
    if (!lcd_disponible || fila >= LCD_ROWS) return;
    lcd_pos(0, fila);
    size_t n = strlen(texto);
    for (int col = 0; col < LCD_COLS; ++col)
        lcd_data((uint8_t)(col < (int)n ? texto[col] : ' '));
}



//Función para leer senosres
static void leer_sensores() {
    for (uint8_t i = 0; i < NUM_SENSORS; ++i) {
        mediciones[i].valido = false;
        esp_err_t err = seleccionar_canal(INA_CHANNELS[i]);
        if (err != ESP_OK) {
            printf("Error TCA canal %u: %s\n", INA_CHANNELS[i], esp_err_to_name(err));
            continue;
        }

        // Evita transacciones de registro cuando no responde un INA.
        err = i2c_master_probe(bus_handle, INA219_ADDR, 100);
        if (err != ESP_OK) {
            printf("INA219 canal %u no responde (0x40)\n", INA_CHANNELS[i]);
            continue;
        }
        uint16_t shunt_u = 0, bus_u = 0;
        esp_err_t e1 = readRegister(REG_SHUNT, &shunt_u);
        esp_err_t e2 = readRegister(REG_BUS, &bus_u);
        if (e1 != ESP_OK || e2 != ESP_OK) {
            printf("Error leyendo INA219 %u: %s / %s\n", i + 1,
                   esp_err_to_name(e1), esp_err_to_name(e2));
            continue;
        }
        int16_t raw_shunt = (int16_t)shunt_u;
        float v_shunt = raw_shunt * 0.00001f;

        float corriente = lowPassFilter(
            v_shunt / SHUNT_RESISTOR, ina_current_filters[i], INA_FILTER_ALPHA);
            if (fabsf(corriente) < INA_ZERO_THRESHOLD) {
                         corriente = 0.0f;
            }

        float voltaje = lowPassFilter(
            (bus_u >> 3) * 0.004f, ina_voltage_filters[i], INA_FILTER_ALPHA);
        float potencia = voltaje * corriente;
        mediciones[i] = {voltaje, corriente, potencia, true};


    }
}


static void lcd_mostrar(uint8_t sensor) {
    if (!lcd_disponible) return;
    const uint8_t i = sensor % NUM_SENSORS;
    char linea[32];
    if (!mediciones[i].valido) {
        snprintf(linea, sizeof(linea), "INA%u SIN SENAL", (unsigned)(i + 1));
        lcd_linea(0, linea);
        lcd_linea(1, "Revisar I2C 0x40");
        return;
    }

    snprintf(linea, sizeof(linea), "INA%u V:%.2fV",
             (unsigned)(i + 1), mediciones[i].voltaje);
    lcd_linea(0, linea);

    snprintf(linea, sizeof(linea), "A:%.4f W:%.3f",
             mediciones[i].corriente, mediciones[i].potencia);
    lcd_linea(1, linea);
}
    


extern "C" void app_main() {

    esp_reset_reason_t reason = esp_reset_reason();
    printf("\nRESET REASON: %d\n", (int)reason);

    esp_task_wdt_deinit();
   
    pwm_init();
    adc_init();
    i2c_init();
    calibrateACS712();  
    oled_init();
    lcd_init();
    configure_sensors();
    set_pwm(LEDC_CHANNEL_0, LED_1_DUTY);  // GPIO2
    set_pwm(LEDC_CHANNEL_1, LED_2_DUTY);  // GPIO5
    set_pwm(LEDC_CHANNEL_2, LED_3_DUTY);  // GPIO18
    set_pwm(LEDC_CHANNEL_3, MOSFET_DUTY); // GPIO4
    puts("CSV,Tiempo_s,ACS_V,ACS_A,ACS_W,INA1_V,INA1_A,INA1_W,INA2_V,INA2_A,INA2_W,INA3_V,INA3_A,INA3_W");

    startPeriodicTimer(&measurement_timer_handle, measurementTimerInterrupt,   "measurement", 10000);
    startPeriodicTimer(&lcd_timer_handle, lcdTimerInterrupt, "lcd", 2000000);

    uint8_t sensor_visible = 0;
    while (true) {
        if (measurement_interrupt_flag) {
            measurement_interrupt_flag = false;
            const int64_t inicio_medicion = esp_timer_get_time();
            // Medicion analogica ACS712, voltaje de entrada y potencia.
            const int64_t inicio_adc = esp_timer_get_time();
            
    float v_acs = lowPassFilter(
    readCurrentSensorVoltage(NUM_SAMPLES),
    current_voltage_filter,
    ADC_FILTER_ALPHA
);

            float current_acs = (v_acs - zeroVoltage) / SENSITIVITY;

            // THRESHOLD PARA EL ACS712
            if (fabsf(current_acs) < ACS_ZERO_THRESHOLD) {
                current_acs = 0.0f;
            }

            printf("ACS Vout: %.5f V | Offset: %.5f V | Diferencia: %.5f V\n",v_acs, zeroVoltage, v_acs - zeroVoltage);

            float v_source = lowPassFilter(readSourceVoltage(NUM_SAMPLES),source_voltage_filter, ADC_FILTER_ALPHA );

            float power_acs = v_source * current_acs;


            const int64_t fin_adc = esp_timer_get_time();
            const double duracion_adc_ms = (fin_adc - inicio_adc) / 1000.0;



            //  INA219 via TCA9548A.
            const int64_t inicio_ina = esp_timer_get_time();
            leer_sensores();
            const int64_t fin_ina = esp_timer_get_time();
            const double duracion_ina_ms = (fin_ina - inicio_ina) / 1000.0;
            const double duracion_total_ms = (fin_ina - inicio_medicion) / 1000.0;
            const double time_s = esp_timer_get_time() / 1000000.0;
            oled_show(v_source, current_acs, power_acs);


            
            printf("\n---------- MEDICION FrED ----------\n");
            printf("Tiempo: %.3f s | Energía_total | V: %.3f V | I: %.6f A | P: %.5f W\n",
                   time_s, v_source, current_acs, power_acs);
            for (int i = 0; i < NUM_SENSORS; ++i) {
                if (mediciones[i].valido) {
                    printf("Tiempo: %.3f s | INA%d | V: %.3f V | I: %.6f A | P: %.5f W\n",
                           time_s, i + 1, mediciones[i].voltaje,
                           mediciones[i].corriente, mediciones[i].potencia);
                } else {
                    printf("Tiempo: %.3f s | INA%d | SIN SENAL\n", time_s, i + 1);
                }
            }
            printf("Duracion lectura ADC: %.3f ms\n", duracion_adc_ms);
            printf("Duracion lectura INA219: %.3f ms\n", duracion_ina_ms);
            printf("Duracion medicion total (sin pantallas): %.3f ms\n", duracion_total_ms);
            // Fila CSV: mantenerla para extraerla del monitor serial.
            printf("CSV,%.3f,%.4f,%.5f,%.4f", time_s, v_source, current_acs, power_acs);
            for (int i=0; i<NUM_SENSORS; i++) {
                if (mediciones[i].valido) {
                    printf(",%.4f,%.5f,%.4f", mediciones[i].voltaje,
                           mediciones[i].corriente, mediciones[i].potencia);
                } else {
                    printf(",,,"); //  si falta el sensor
                }
            }
            printf("\n");
        }
        if (lcd_interrupt_flag) {
            lcd_interrupt_flag = false;
            lcd_mostrar(sensor_visible);
            sensor_visible = (uint8_t)((sensor_visible + 1) % NUM_SENSORS);
        }
        vTaskDelay(1);
    }
}
