#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_log.h"

static const char *TAG = "OLED";

// I2C Configuration
#define I2C_MASTER_SCL_IO           9      // GPIO number for I2C master clock
#define I2C_MASTER_SDA_IO           8      // GPIO number for I2C master data
#define I2C_MASTER_NUM              I2C_NUM_0
#define I2C_MASTER_FREQ_HZ          400000
#define I2C_MASTER_TX_BUF_DISABLE   0
#define I2C_MASTER_RX_BUF_DISABLE   0
#define I2C_MASTER_TIMEOUT_MS       1000

// SSD1306 Configuration
#define SSD1306_I2C_ADDR            0x3C    // Usually 0x3C or 0x3D
#define SSD1306_WIDTH               128
#define SSD1306_HEIGHT              64

// SSD1306 Commands
#define SSD1306_CMD_DISPLAY_OFF     0xAE
#define SSD1306_CMD_DISPLAY_ON      0xAF
#define SSD1306_CMD_SET_CONTRAST    0x81
#define SSD1306_CMD_SET_MUX_RATIO   0xA8
#define SSD1306_CMD_SET_OFFSET      0xD3
#define SSD1306_CMD_SET_START_LINE  0x40
#define SSD1306_CMD_SET_SEG_REMAP   0xA1
#define SSD1306_CMD_SET_COM_SCAN    0xC8
#define SSD1306_CMD_SET_COM_PINS    0xDA
#define SSD1306_CMD_SET_CLK_DIV     0xD5
#define SSD1306_CMD_SET_PRECHARGE   0xD9
#define SSD1306_CMD_SET_VCOM_DESEL  0xDB
#define SSD1306_CMD_CHARGE_PUMP     0x8D
#define SSD1306_CMD_MEM_MODE        0x20
#define SSD1306_CMD_COL_ADDR        0x21
#define SSD1306_CMD_PAGE_ADDR       0x22

// Simple 5x7 font for ASCII characters (space to ~)
static const uint8_t font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // Space
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // %
    {0x36, 0x49, 0x55, 0x22, 0x50}, // &
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // )
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // +
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ,
    {0x08, 0x08, 0x08, 0x08, 0x08}, // -
    {0x00, 0x60, 0x60, 0x00, 0x00}, // .
    {0x20, 0x10, 0x08, 0x04, 0x02}, // /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x36, 0x36, 0x00, 0x00}, // :
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ;
    {0x08, 0x14, 0x22, 0x41, 0x00}, // <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // =
    {0x00, 0x41, 0x22, 0x14, 0x08}, // >
    {0x02, 0x01, 0x51, 0x09, 0x06}, // ?
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // @
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // C
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // F
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x46, 0x49, 0x49, 0x49, 0x31}, // S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // V
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // X
    {0x07, 0x08, 0x70, 0x08, 0x07}, // Y
    {0x61, 0x51, 0x49, 0x45, 0x43}, // Z
    {0x00, 0x7F, 0x41, 0x41, 0x00}, // [
    {0x02, 0x04, 0x08, 0x10, 0x20}, // Backslash
    {0x00, 0x41, 0x41, 0x7F, 0x00}, // ]
    {0x04, 0x02, 0x01, 0x02, 0x04}, // ^
    {0x40, 0x40, 0x40, 0x40, 0x40}, // _
    {0x00, 0x01, 0x02, 0x04, 0x00}, // `
    {0x20, 0x54, 0x54, 0x54, 0x78}, // a
    {0x7F, 0x48, 0x44, 0x44, 0x38}, // b
    {0x38, 0x44, 0x44, 0x44, 0x20}, // c
    {0x38, 0x44, 0x44, 0x48, 0x7F}, // d
    {0x38, 0x54, 0x54, 0x54, 0x18}, // e
    {0x08, 0x7E, 0x09, 0x01, 0x02}, // f
    {0x0C, 0x52, 0x52, 0x52, 0x3E}, // g
    {0x7F, 0x08, 0x04, 0x04, 0x78}, // h
    {0x00, 0x44, 0x7D, 0x40, 0x00}, // i
    {0x20, 0x40, 0x44, 0x3D, 0x00}, // j
    {0x7F, 0x10, 0x28, 0x44, 0x00}, // k
    {0x00, 0x41, 0x7F, 0x40, 0x00}, // l
    {0x7C, 0x04, 0x18, 0x04, 0x78}, // m
    {0x7C, 0x08, 0x04, 0x04, 0x78}, // n
    {0x38, 0x44, 0x44, 0x44, 0x38}, // o
    {0x7C, 0x14, 0x14, 0x14, 0x08}, // p
    {0x08, 0x14, 0x14, 0x18, 0x7C}, // q
    {0x7C, 0x08, 0x04, 0x04, 0x08}, // r
    {0x48, 0x54, 0x54, 0x54, 0x20}, // s
    {0x04, 0x3F, 0x44, 0x40, 0x20}, // t
    {0x3C, 0x40, 0x40, 0x20, 0x7C}, // u
    {0x1C, 0x20, 0x40, 0x20, 0x1C}, // v
    {0x3C, 0x40, 0x30, 0x40, 0x3C}, // w
    {0x44, 0x28, 0x10, 0x28, 0x44}, // x
    {0x0C, 0x50, 0x50, 0x50, 0x3C}, // y
    {0x44, 0x64, 0x54, 0x4C, 0x44}, // z
};

static uint8_t buffer[SSD1306_WIDTH * SSD1306_HEIGHT / 8];

// I2C write command
static esp_err_t ssd1306_write_cmd(uint8_t cmd)
{
    uint8_t data[2] = {0x00, cmd};
    return i2c_master_write_to_device(I2C_MASTER_NUM, SSD1306_I2C_ADDR, data, 2, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
}

// I2C write data
static esp_err_t ssd1306_write_data(uint8_t *data, size_t len)
{
    uint8_t *buf = malloc(len + 1);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }
    
    buf[0] = 0x40; // Data mode
    memcpy(buf + 1, data, len);
    
    esp_err_t ret = i2c_master_write_to_device(I2C_MASTER_NUM, SSD1306_I2C_ADDR, buf, len + 1, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
    free(buf);
    return ret;
}

// Initialize I2C
static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) {
        return err;
    }
    
    return i2c_driver_install(I2C_MASTER_NUM, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0);
}

// Initialize SSD1306
static esp_err_t ssd1306_init(void)
{
    esp_err_t ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_DISPLAY_OFF);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_MUX_RATIO);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x3F); // 64 lines
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_OFFSET);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x00);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_START_LINE | 0x00);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_SEG_REMAP);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_COM_SCAN);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_COM_PINS);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x12);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_CONTRAST);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x7F);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(0xA4); // Display RAM content
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(0xA6); // Normal display
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_SET_CLK_DIV);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x80);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_CHARGE_PUMP);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x14); // Enable charge pump
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_MEM_MODE);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0x00); // Horizontal addressing mode
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_DISPLAY_ON);
    if (ret != ESP_OK) return ret;
    
    return ESP_OK;
}

// Clear display buffer
static void ssd1306_clear_buffer(void)
{
    memset(buffer, 0, sizeof(buffer));
}

// Helper to print a byte in binary format: 00000000
void print_binary(uint8_t n) {
    for (int i = 7; i >= 0; i--) {
        printf("%d", (n >> i) & 1);
    }
}
// Helper to print a byte in binary (e.g., 00111000)
void print_bin(uint8_t n) {
    for (int i = 7; i >= 0; i--) printf("%d", (n >> i) & 1);
}

void debug_draw_char_terminal(uint8_t x, uint8_t y, char c) {
    // Let's use the letter 'e' as the example: {0x38, 0x54, 0x54, 0x54, 0x18}

    printf("\nVisualizing Character: '%c' at position (%d, %d)\n", c, x, y);
    printf("------------------------------------------------------------\n");
      if (c < ' ' || c > 'z') {
        c = ' ';
    }
    
    const uint8_t *glyph = font5x7[c - ' '];

    for (int i = 0; i < 5; i++) { // Loop through 5 columns
        uint8_t current_col = glyph[i];
        printf("\nCOLUMN %d (Hex: 0x%02X | Binary: ", i, current_col);
        print_bin(current_col);
        printf(")\n");

        for (int j = 0; j < 8; j++) { // Loop through 8 bits (rows)
            uint8_t mask = (1 << j);
            uint8_t is_pixel_on = current_col & mask;

            // Math for the buffer
            int byte_index = (y + j) / 8 * SSD1306_WIDTH + (x + i);
            int bit_index = (y + j) % 8;

            printf("\nbyte_index = (y + j) / 8 * SSD1306_WIDTH + (x + i): %d\n", byte_index);
            printf("bit_index = (y + j) modulo 8: %d\n", bit_index);

            if (is_pixel_on) {
                buffer[byte_index] |= (1 << bit_index);
               // buffer[byte_index] |= (1 << bit_index);
                printf("Postion: (%d, %d)", x, y);
                printf("  [BIT %d: ON ] ", j);
                printf("Mask: "); print_bin(mask);
                printf(" -> Buffer[%d], flip bit %d\n", byte_index, bit_index);
            } else {
                printf("Postion: (%d, %d)", x, y);
                printf("  [BIT %d: OFF] ", j);
                printf("Mask: "); print_bin(mask);
                printf(" -> Buffer[%d],  off bit %d (Skip)\n", byte_index, bit_index);
               // printf(" -> (Skip)\n");
            }
        }
    }
}
// Draw character at position
/*
static void ssd1306_draw_char(uint8_t x, uint8_t y, char c)
{
    if (c < ' ' || c > 'z') {
        c = ' ';
    }
    
    const uint8_t *glyph = font5x7[c - ' '];
    
    for (int i = 0; i < 5; i++) {
        if (x + i >= SSD1306_WIDTH) break;
        
        for (int j = 0; j < 8; j++) {
            if (y + j >= SSD1306_HEIGHT) break;
            
            if (glyph[i] & (1 << j)) {
                int byte_index = (y + j) / 8 * SSD1306_WIDTH + (x + i);
                int bit_index = (y + j) % 8;
                buffer[byte_index] |= (1 << bit_index);
            }
        }
    }
}
*/
static void ssd1306_draw_char_with_logs(uint8_t x, uint8_t y, char c) {
    // ... (safety checks) ...
    const uint8_t *glyph = font5x7[c - ' '];

    printf("\n******** Char: %c ************\n", c);

    for (int i = 0; i < 5; i++) {
        printf("\n--- Drawing Column %d (Hex: 0x%02X, Binary: ", i, glyph[i]);
        print_binary(glyph[i]);
        printf(") ---\n");

        for (int j = 0; j < 8; j++) {
            uint8_t mask = (1 << j);
            uint8_t result = glyph[i] & mask;

            if (result) {
                int byte_index = (y + j) / 8 * SSD1306_WIDTH + (x + i);
                int bit_index = (y + j) % 8;
                
                printf("  [MATCH] Row %d | Mask: ", j);
                print_binary(mask);
                printf(" | Result: ");
                print_binary(result);
                
                printf("\n    -> Writing to Buffer[%d] bit %d\n", byte_index, bit_index);
                printf("    -> Buffer Before: "); print_binary(buffer[byte_index]);
                
                buffer[byte_index] |= (1 << bit_index);
                
                printf(" | Buffer After: "); print_binary(buffer[byte_index]);
                printf("\n");
            } else {
                // Optional: Log the skips to see the mask moving
                printf("  [SKIP ] Row %d | Mask: ", j);
                print_binary(mask);
                printf(" | Result: 00000000\n");
            }
        }
    }
}
// Draw string at position
static void ssd1306_draw_string(uint8_t x, uint8_t y, const char *str)
{
    while (*str) {
       // ssd1306_draw_char(x, y, *str);
      //  ssd1306_draw_char_with_logs(x, y, *str);
        debug_draw_char_terminal(x, y, *str);
        x += 6; // 5 pixel width + 1 pixel spacing
        str++;
    }
}

// Update display with buffer content
static esp_err_t ssd1306_update_display(void)
{
    esp_err_t ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_COL_ADDR);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(SSD1306_WIDTH - 1);
    if (ret != ESP_OK) return ret;
    
    ret = ssd1306_write_cmd(SSD1306_CMD_PAGE_ADDR);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd(0);
    if (ret != ESP_OK) return ret;
    ret = ssd1306_write_cmd((SSD1306_HEIGHT / 8) - 1);
    if (ret != ESP_OK) return ret;
    
    return ssd1306_write_data(buffer, sizeof(buffer));
}

void app_main(void)
{
    ESP_LOGI(TAG, "Initializing I2C...");
    ESP_ERROR_CHECK(i2c_master_init());
    
    ESP_LOGI(TAG, "Initializing SSD1306 OLED...");
    ESP_ERROR_CHECK(ssd1306_init());
    
    ESP_LOGI(TAG, "Displaying 'Hello, world from Shaheen'");
    ssd1306_clear_buffer();
    ssd1306_draw_string(0, 0, "SARA");
    ESP_ERROR_CHECK(ssd1306_update_display());
    
    ESP_LOGI(TAG, "Done!");
}