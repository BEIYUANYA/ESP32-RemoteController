/**
 * @file nrf24.c
 * @brief nRF24L01+ 无线模块完整驱动实现
 *
 * 参考 Nordic nRF24L01+ Product Specification (v1.0)
 *
 * SPI 传输协议：
 *   - CSN 由软件手动控制（普通 GPIO）
 *   - 每次传输：CSN↓ → 命令字节（MISO 返回 STATUS）→ 读/写数据字节 → CSN↑
 *   - 第一个字节返回的永远是 STATUS，这是 nRF24 的设计
 *
 * CE 引脚时序：
 *   - 进入 RX 模式：CE 持续拉高 + CONFIG.PRIM_RX=1 + CONFIG.PWR_UP=1
 *   - 触发 TX：TX FIFO 有 payload → CE 拉高 ≥10μs → 芯片自动发射 → CE 拉低
 *   - TX 模式是"一次性"的，发完自动回到 STANDBY-I
 *
 * 功耗注意：
 *   POWERDOWN：0.1μA（寄存器保持）
 *   STANDBY-I：22μA（PWR_UP=1, CE=0）
 *   RX：12.3mA @ 2Mbps
 *   TX：11.3mA @ 0dBm / 17.7mA @ +20dBm
 *
 * Enhanced ShockBurst TX 流程：
 *   1. 确保 STANDBY（CE=0）
 *   2. W_REGISTER TX_ADDR（目标地址，若和上次相同可省）
 *   3. FLUSH_TX（清旧数据）
 *   4. W_TX_PAYLOAD（最多 32 字节）
 *   5. CE 拉高 ≥10μs → 自动发射 → 自动回到 STANDBY
 *   6. 轮询 STATUS：TX_DS（成功）或 MAX_RT（重传超限）
 *
 * RX 流程：
 *   1. 确保 STANDBY（CE=0）
 *   2. 配置 RX pipe 地址（至少 P0 必须配）
 *   3. CONFIG.PRIM_RX=1, CONFIG.PWR_UP=1, CE=1
 *   4. 芯片持续监听，收到数据后自动写入 RX FIFO，拉低 IRQ
 *   5. 轮询 STATUS.RX_DR 或检查 FIFO_STATUS.RX_EMPTY
 *   6. R_RX_PAYLOAD 读出数据 + 清 RX_DR 标志
 */
#include "nrf24.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "pins.h"
#include "spi.h"

static const char *TAG = "NRF24";

/* ========== 寄存器地址 ========== */

#define NRF_REG_CONFIG       0x00
#define NRF_REG_EN_AA        0x01
#define NRF_REG_EN_RXADDR    0x02
#define NRF_REG_SETUP_AW     0x03
#define NRF_REG_SETUP_RETR   0x04
#define NRF_REG_RF_CH        0x05
#define NRF_REG_RF_SETUP     0x06
#define NRF_REG_STATUS       0x07
#define NRF_REG_OBSERVE_TX   0x08
#define NRF_REG_CD           0x09
#define NRF_REG_RX_ADDR_P0   0x0A
#define NRF_REG_RX_ADDR_P1   0x0B
#define NRF_REG_RX_ADDR_P2   0x0C
#define NRF_REG_RX_ADDR_P3   0x0D
#define NRF_REG_RX_ADDR_P4   0x0E
#define NRF_REG_RX_ADDR_P5   0x0F
#define NRF_REG_TX_ADDR      0x10
#define NRF_REG_RX_PW_P0     0x11
#define NRF_REG_RX_PW_P1     0x12
#define NRF_REG_RX_PW_P2     0x13
#define NRF_REG_RX_PW_P3     0x14
#define NRF_REG_RX_PW_P4     0x15
#define NRF_REG_RX_PW_P5     0x16
#define NRF_REG_FIFO_STATUS  0x17
#define NRF_REG_DYNPD        0x1C
#define NRF_REG_FEATURE      0x1D

/* ========== SPI 命令 ========== */

#define NRF_CMD_R_REG(addr)   (0x00 | ((addr) & 0x1F))
#define NRF_CMD_W_REG(addr)   (0x20 | ((addr) & 0x1F))
#define NRF_CMD_R_RX_PAYLOAD  0x61
#define NRF_CMD_W_TX_PAYLOAD  0xA0
#define NRF_CMD_FLUSH_TX      0xE1
#define NRF_CMD_FLUSH_RX      0xE2
#define NRF_CMD_NOP           0xFF

/* ========== CONFIG 寄存器位 ========== */

#define NRF_CONFIG_MASK_RX_DR    (1 << 6)
#define NRF_CONFIG_MASK_TX_DS    (1 << 5)
#define NRF_CONFIG_MASK_MAX_RT   (1 << 4)
#define NRF_CONFIG_EN_CRC        (1 << 3)
#define NRF_CONFIG_CRCO          (1 << 2)
#define NRF_CONFIG_PWR_UP        (1 << 1)
#define NRF_CONFIG_PRIM_RX       (1 << 0)

/* ========== RF_SETUP 寄存器位 ========== */

#define NRF_RF_SETUP_RF_DR       (1 << 3)
#define NRF_RF_SETUP_RF_PWR(x)   (((x) & 0x03) << 1)
#define NRF_RF_SETUP_RF_DR_250K  (1 << 5)

/* ========== 私有变量 ========== */

static spi_device_handle_t nrf_dev = NULL;
static nrf24_aw_t s_aw = NRF24_AW_5B;

/* ========== 底层 SPI 辅助 ========== */

static inline void csn_low(void)
{
    gpio_set_level(NRF24_CSN_GPIO, 0);
    esp_rom_delay_us(1);
}

static inline void csn_high(void)
{
    gpio_set_level(NRF24_CSN_GPIO, 1);
    esp_rom_delay_us(1);
}

/* nRF24 单次 SPI 事务最大 32 字节（R_RX_PAYLOAD 一次读 32 字节）。
 * 用 4 字节对齐的静态缓冲，保证 DMA 可以直接用，不必让 SPI 驱动
 * 临时从内部 RAM malloc 中转块。
 *
 * 之前 tx/rx 用的是调用者栈上的数组（自然对齐只有 1 字节），
 * SPI 驱动认为不可 DMA，每次事务都 malloc 一块内部 RAM——
 * 而板子内部 RAM 只剩几 KB，偶发分配失败后
 * spi_device_polling_transmit 拿到空描述符直接 panic。
 * nrf24 只在一个任务里用，静态缓冲不会有竞争。 */
#define NRF_SPI_MAX 40
static uint8_t s_tx_align[NRF_SPI_MAX] __attribute__((aligned(4)));
static uint8_t s_rx_align[NRF_SPI_MAX] __attribute__((aligned(4)));

static void spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    /* nrf24_init() 探测失败时会 spi_bus_remove_device() 并把句柄置 NULL，
     * 之后任何寄存器操作都必须安静地跳过，否则 spi_device_polling_transmit
     * 拿到 NULL 句柄会直接 panic 重启。 */
    if (nrf_dev == NULL) return;
    if (len > NRF_SPI_MAX) {
        ESP_LOGE(TAG, "spi_transfer len=%u 超缓冲", (unsigned)len);
        return;
    }

    if (tx) memcpy(s_tx_align, tx, len);
    else    memset(s_tx_align, 0xFF, len);
    if (rx) memset(s_rx_align, 0x00, len);

    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = s_tx_align,
        .rx_buffer = rx ? s_rx_align : NULL,
    };
    spi_device_polling_transmit(nrf_dev, &t);

    if (rx) memcpy(rx, s_rx_align, len);
}

/* ========== 寄存器读写 ========== */

static uint8_t reg_read(uint8_t reg)
{
    uint8_t tx_buf[2] = { NRF_CMD_R_REG(reg), NRF_CMD_NOP };
    uint8_t rx_buf[2] = {0xFF, 0x00};
    if (nrf_dev == NULL) return 0x00;
    csn_low();
    spi_transfer(tx_buf, rx_buf, 2);
    csn_high();
    return rx_buf[1];
}

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    if (nrf_dev == NULL) return ESP_ERR_INVALID_STATE;
    uint8_t tx_buf[2] = { NRF_CMD_W_REG(reg), val };
    uint8_t rx_buf[2];
    csn_low();
    spi_transfer(tx_buf, rx_buf, 2);
    csn_high();
    return ESP_OK;
}

static esp_err_t reg_write_multi(uint8_t reg_start, const uint8_t *data, size_t len)
{
    if (nrf_dev == NULL) return ESP_ERR_INVALID_STATE;
    uint8_t cmd = NRF_CMD_W_REG(reg_start);
    csn_low();
    uint8_t dummy_rx;
    spi_transfer(&cmd, &dummy_rx, 1);
    for (size_t i = 0; i < len; i++) {
        spi_transfer(&data[i], &dummy_rx, 1);
    }
    csn_high();
    return ESP_OK;
}

static uint8_t exec_command(uint8_t cmd)
{
    if (nrf_dev == NULL) return 0x00;
    uint8_t tx = cmd, rx;
    csn_low();
    spi_transfer(&tx, &rx, 1);
    csn_high();
    return rx;
}

static uint8_t read_status_internal(void)
{
    return exec_command(NRF_CMD_NOP);
}

/* ========== 初始化 ========== */

esp_err_t nrf24_init(void)
{
    /* ---- 1. CSN + CE 配置为输出 ---- */
    gpio_config_t io_out = {
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << NRF24_CSN_GPIO) |
                        (1ULL << NRF24_CE_GPIO),
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_out), TAG, "out gpio config failed");

    /* ---- 2. IRQ 配置为输入 + 上拉 ---- */
    gpio_config_t io_in = {
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
        .pin_bit_mask = (1ULL << NRF24_IRQ_GPIO),
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_in), TAG, "in gpio config failed");

    /* ---- 3. 初始电平：CSN=1, CE=0 ---- */
    gpio_set_level(NRF24_CSN_GPIO, 1);
    gpio_set_level(NRF24_CE_GPIO, 0);

    /* ---- 4. 挂载 SPI 设备 ---- */
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 10 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(
        spi_bus_add_device(SPI_BUS_HOST, &dev_cfg, &nrf_dev),
        TAG, "spi device add failed");

    /* ---- 5. 读 STATUS 验证芯片存在 ---- */
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t status = read_status_internal();
    if (status == 0xFF) {
        ESP_LOGE(TAG, "SPI 通信失败 (STATUS=0xFF)，检查接线 MOSI/MISO/SCK/CSN");
        spi_bus_remove_device(nrf_dev);
        nrf_dev = NULL;
        return ESP_ERR_NOT_FOUND;
    }

    /* ---- 6. 默认配置：CRC 开启 2 字节，IRQ 不屏蔽，切 STANDBY 上电 ---- */
    ESP_RETURN_ON_ERROR(nrf24_set_address_width(NRF24_AW_5B), TAG, "set address width failed");
    ESP_RETURN_ON_ERROR(nrf24_set_channel(76), TAG, "set channel failed");
    ESP_RETURN_ON_ERROR(nrf24_set_data_rate(NRF24_RATE_2M), TAG, "set data rate failed");
    ESP_RETURN_ON_ERROR(nrf24_set_pa_level(NRF24_PA_0), TAG, "set pa level failed");
    ESP_RETURN_ON_ERROR(nrf24_set_retries(1000, 10), TAG, "set retries failed");
    ESP_RETURN_ON_ERROR(nrf24_enable_auto_ack(NRF24_PIPE_ALL), TAG, "enable auto ack failed");
    ESP_RETURN_ON_ERROR(nrf24_enable_rx_pipe(NRF24_PIPE_ALL), TAG, "enable rx pipes failed");

    uint8_t config_default = NRF_CONFIG_EN_CRC | NRF_CONFIG_CRCO;
    reg_write(NRF_REG_CONFIG, config_default);

    ESP_RETURN_ON_ERROR(nrf24_set_mode(NRF24_MODE_STANDBY), TAG, "set standby failed");

    ESP_LOGI(TAG, "nRF24 初始化完成（CSN=%d，CE=%d，IRQ=%d，10MHz，状态=0x%02X）",
             NRF24_CSN_GPIO, NRF24_CE_GPIO, NRF24_IRQ_GPIO, status);
    ESP_LOGI(TAG, "默认参数：地址宽=5 字节 通道=76 速率=2Mbps 功率=0dBm 重发=1ms*10 待机");
    return ESP_OK;
}

/* ========== 基础配置 ========== */

esp_err_t nrf24_set_address_width(nrf24_aw_t width)
{
    if (width < 3 || width > 5) return ESP_ERR_INVALID_ARG;
    uint8_t aw_reg = (width - 2) & 0x03;
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_SETUP_AW, aw_reg), TAG, "SETUP_AW write failed");
    s_aw = width;
    ESP_LOGD(TAG, "地址宽度 %d 字节", width);
    return ESP_OK;
}

esp_err_t nrf24_set_channel(uint8_t channel)
{
    if (channel > NRF24_CH_MAX) return ESP_ERR_INVALID_ARG;
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_RF_CH, channel), TAG, "RF_CH write failed");
    ESP_LOGD(TAG, "通道 %d (2.%03d GHz)", channel, 2400 + channel);
    return ESP_OK;
}

esp_err_t nrf24_set_data_rate(nrf24_rate_t rate)
{
    uint8_t rf_setup = reg_read(NRF_REG_RF_SETUP);
    rf_setup &= ~(NRF_RF_SETUP_RF_DR | NRF_RF_SETUP_RF_DR_250K);

    switch (rate) {
        case NRF24_RATE_250K:  rf_setup |= NRF_RF_SETUP_RF_DR_250K; break;
        case NRF24_RATE_1M:    break;
        case NRF24_RATE_2M:    rf_setup |= NRF_RF_SETUP_RF_DR; break;
        default: return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_RF_SETUP, rf_setup), TAG, "RF_SETUP write failed");

    const char *rate_str;
    switch (rate) {
        case NRF24_RATE_250K: rate_str = "250Kbps"; break;
        case NRF24_RATE_1M:   rate_str = "1Mbps"; break;
        case NRF24_RATE_2M:   rate_str = "2Mbps"; break;
        default: rate_str = "?";
    }
    ESP_LOGD(TAG, "速率 %s", rate_str);
    return ESP_OK;
}

esp_err_t nrf24_set_pa_level(nrf24_pa_t pa)
{
    uint8_t rf_setup = reg_read(NRF_REG_RF_SETUP);
    rf_setup &= ~NRF_RF_SETUP_RF_PWR(0xFF);
    rf_setup |= NRF_RF_SETUP_RF_PWR(pa);
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_RF_SETUP, rf_setup), TAG, "RF_SETUP write failed");
    ESP_LOGD(TAG, "PA 功率 %d", pa);
    return ESP_OK;
}

esp_err_t nrf24_set_retries(uint16_t delay_us, uint8_t count)
{
    if (delay_us > 5000) delay_us = 5000;
    if (count > 15) count = 15;

    uint8_t ard = (delay_us / 250) - 1;
    if (ard > 15) ard = 15;

    uint8_t reg_val = (ard << 4) | (count & 0x0F);
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_SETUP_RETR, reg_val), TAG, "SETUP_RETR write failed");
    ESP_LOGD(TAG, "重传间隔 %d us x %d 次", (ard + 1) * 250, count);
    return ESP_OK;
}

esp_err_t nrf24_enable_auto_ack(uint8_t pipe_mask)
{
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_EN_AA, pipe_mask & 0x3F), TAG, "EN_AA write failed");
    ESP_LOGD(TAG, "自动应答管道=0x%02X", pipe_mask & 0x3F);
    return ESP_OK;
}

esp_err_t nrf24_enable_rx_pipe(uint8_t pipe_mask)
{
    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_EN_RXADDR, pipe_mask & 0x3F), TAG, "EN_RXADDR write failed");
    ESP_LOGD(TAG, "接收管道=0x%02X", pipe_mask & 0x3F);
    return ESP_OK;
}

esp_err_t nrf24_set_rx_pipe(uint8_t pipe, const uint8_t *addr, uint8_t addr_len, uint8_t payload_len)
{
    if (pipe > 5) return ESP_ERR_INVALID_ARG;
    if (addr == NULL) return ESP_ERR_INVALID_ARG;
    if (addr_len != s_aw) return ESP_ERR_INVALID_SIZE;
    if (payload_len > NRF24_MAX_PAYLOAD) return ESP_ERR_INVALID_SIZE;

    uint8_t addr_reg = NRF_REG_RX_ADDR_P0 + pipe;
    reg_write_multi(addr_reg, addr, s_aw);

    uint8_t pw_reg = NRF_REG_RX_PW_P0 + pipe;
    reg_write(pw_reg, payload_len);

    ESP_LOGD(TAG, "接收管道 %d：负载长度=%d", pipe, payload_len);
    return ESP_OK;
}

esp_err_t nrf24_set_tx_address(const uint8_t *addr, uint8_t addr_len)
{
    if (addr == NULL) return ESP_ERR_INVALID_ARG;
    if (addr_len != s_aw) return ESP_ERR_INVALID_SIZE;
    reg_write_multi(NRF_REG_TX_ADDR, addr, s_aw);
    ESP_LOGD(TAG, "发送地址已设置");
    return ESP_OK;
}

/* ========== 模式控制 ========== */

esp_err_t nrf24_set_mode(nrf24_mode_t mode)
{
    uint8_t config = reg_read(NRF_REG_CONFIG);

    switch (mode) {
        case NRF24_MODE_POWERDOWN:
            gpio_set_level(NRF24_CE_GPIO, 0);
            config &= ~NRF_CONFIG_PWR_UP;
            config &= ~NRF_CONFIG_PRIM_RX;
            break;

        case NRF24_MODE_STANDBY:
            gpio_set_level(NRF24_CE_GPIO, 0);
            config |= NRF_CONFIG_PWR_UP;
            break;

        case NRF24_MODE_RX:
            config |= NRF_CONFIG_PWR_UP;
            config |= NRF_CONFIG_PRIM_RX;
            break;

        case NRF24_MODE_TX:
            config |= NRF_CONFIG_PWR_UP;
            config &= ~NRF_CONFIG_PRIM_RX;
            gpio_set_level(NRF24_CE_GPIO, 0);
            break;

        default:
            return ESP_ERR_INVALID_ARG;
    }

    ESP_RETURN_ON_ERROR(reg_write(NRF_REG_CONFIG, config), TAG, "CONFIG write failed");

    if (mode == NRF24_MODE_RX) {
        gpio_set_level(NRF24_CE_GPIO, 1);
    }

    if (mode == NRF24_MODE_POWERDOWN) {
        vTaskDelay(pdMS_TO_TICKS(10));
    } else {
        esp_rom_delay_us(200);
    }

    ESP_LOGD(TAG, "当前模式 = %d", mode);
    return ESP_OK;
}

/* ========== 状态 & 中断 ========== */

uint8_t nrf24_read_status(void)
{
    return read_status_internal();
}

esp_err_t nrf24_clear_flags(uint8_t flags)
{
    uint8_t status = read_status_internal();
    uint8_t to_clear = status & (flags & NRF24_FLAG_ALL);
    if (to_clear) {
        return reg_write(NRF_REG_STATUS, to_clear);
    }
    return ESP_OK;
}

bool nrf24_available(void)
{
    uint8_t fifo = reg_read(NRF_REG_FIFO_STATUS);
    return !(fifo & 0x01);
}

uint8_t nrf24_read_fifo_status(void)
{
    return reg_read(NRF_REG_FIFO_STATUS);
}

uint8_t nrf24_read_observe_tx(void)
{
    return reg_read(NRF_REG_OBSERVE_TX);
}

uint8_t nrf24_read_rx_pipe_number(void)
{
    uint8_t status = read_status_internal();
    return (status >> 1) & 0x07;
}

/* ========== 发送 ========== */

esp_err_t nrf24_write(const uint8_t *addr, const uint8_t *data, uint8_t len)
{
    if (data == NULL || len == 0 || len > NRF24_MAX_PAYLOAD) {
        return ESP_ERR_INVALID_ARG;
    }

    if (addr != NULL) {
        nrf24_set_tx_address(addr, s_aw);
    }

    /* 1. 确保 STANDBY 模式 + TX 方向 */
    nrf24_set_mode(NRF24_MODE_STANDBY);
    uint8_t config = reg_read(NRF_REG_CONFIG);
    if (config & NRF_CONFIG_PRIM_RX) {
        config &= ~NRF_CONFIG_PRIM_RX;
        reg_write(NRF_REG_CONFIG, config);
    }

    /* 2. FLUSH_TX 清旧数据 */
    exec_command(NRF_CMD_FLUSH_TX);

    /* 3. W_TX_PAYLOAD */
    uint8_t cmd = NRF_CMD_W_TX_PAYLOAD;
    csn_low();
    uint8_t dummy;
    spi_transfer(&cmd, &dummy, 1);
    spi_transfer(data, &dummy, len);
    csn_high();

    /* 4. CE 脉冲触发发射 */
    gpio_set_level(NRF24_CE_GPIO, 1);
    esp_rom_delay_us(15);
    gpio_set_level(NRF24_CE_GPIO, 0);

    /* 5. 轮询等完成，超时 100ms */
    int64_t t0 = esp_timer_get_time();
    const int64_t timeout_us = 100000;
    esp_err_t ret = ESP_ERR_TIMEOUT;

    while ((esp_timer_get_time() - t0) < timeout_us) {
        uint8_t status = read_status_internal();

        if (status & NRF24_FLAG_TX_DS) {
            reg_write(NRF_REG_STATUS, NRF24_FLAG_TX_DS);
            ret = ESP_OK;
            break;
        }

        if (status & NRF24_FLAG_MAX_RT) {
            reg_write(NRF_REG_STATUS, NRF24_FLAG_MAX_RT);
            exec_command(NRF_CMD_FLUSH_TX);
            ret = ESP_FAIL;
            break;
        }

        esp_rom_delay_us(100);
    }

    nrf24_clear_flags(NRF24_FLAG_ALL);
    return ret;
}

/* ========== 接收 ========== */

esp_err_t nrf24_read(uint8_t *buf, uint8_t buf_size, uint8_t *out_len, uint8_t *out_pipe)
{
    if (buf == NULL) return ESP_ERR_INVALID_ARG;

    if (!nrf24_available()) {
        if (out_len) *out_len = 0;
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t to_read = (buf_size < NRF24_MAX_PAYLOAD) ? buf_size : NRF24_MAX_PAYLOAD;
    uint8_t cmd = NRF_CMD_R_RX_PAYLOAD;
    csn_low();
    uint8_t dummy;
    spi_transfer(&cmd, &dummy, 1);
    spi_transfer(NULL, buf, to_read);
    csn_high();

    nrf24_clear_flags(NRF24_FLAG_RX_DR);

    if (out_pipe) {
        *out_pipe = nrf24_read_rx_pipe_number();
    }
    if (out_len) {
        *out_len = to_read;
    }

    return ESP_OK;
}

esp_err_t nrf24_flush_rx(void)
{
    exec_command(NRF_CMD_FLUSH_RX);
    return ESP_OK;
}

esp_err_t nrf24_flush_tx(void)
{
    exec_command(NRF_CMD_FLUSH_TX);
    return ESP_OK;
}