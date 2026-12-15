/**
 * @file nrf_rc.c
 * @brief 2.4G 遥控协议实现（主机侧）
 *
 * 协议细节见 nrf_rc.h 和 协议说明.md。这里只说实现要点：
 *
 *  1. **回包走 ACK 载荷，不另开方向**。nRF24L01+ 在增强型 ShockBurst 下，
 *     从机只要把 W_ACK_PAYLOAD（0xA8|pipe）写进 TX FIFO，它回的 ACK 就自带
 *     那点数据；主机在 PTX 模式下会自动把它收进 RX FIFO（pipe0）。
 *     前提：主机的 RX_ADDR_P0 必须等于 TX_ADDR，RX_PW_P0 必须等于回包长度。
 *     —— 这两个就是 nrf_rc_begin() 里干的事。
 *
 *  2. **每次发之前不 flush RX FIFO**。回包可能比我们收得快（FIFO 有 3 级），
 *     万一上一次没读干净，下一次读到的就是旧包。所以每次发完最多读 3 个，
 *     取最后一个帧头/CRC 都对的。
 *
 *  3. 发送失败（MAX_RT）时也去读一下 RX FIFO：某些时序下 ACK 已经收到但
 *     TX_DS 标志被清掉了，能捞回来一个回包。
 */
#include "nrf_rc.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "nrf24.h"

#define TAG "NRF_RC"

/** 5 字节地址：0x59 'Y' | 'K' | 'Q' | 通道 | 0x01 */
static uint8_t s_addr[5] = { 0x59, 0x4B, 0x51, 76, 0x01 };

static uint8_t  s_seq;
static uint8_t  s_up[NRF_RC_UP_LEN];

static nrf_rc_reply_t s_reply;
static bool           s_reply_valid;

static uint32_t s_sent, s_ok, s_fail, s_replies;

/* CRC-8，多项式 0x07、初值 0x00（和 DS18B20/常见 nRF 例程一致，好抄） */
static uint8_t crc8(const uint8_t *d, size_t n)
{
    uint8_t c = 0;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++) {
            c = (c & 0x80) ? (uint8_t)((c << 1) ^ 0x07) : (uint8_t)(c << 1);
        }
    }
    return c;
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

esp_err_t nrf_rc_begin(uint8_t channel, uint8_t rx_pipe_mask)
{
    s_addr[3] = channel;
    s_seq = 0;
    s_sent = s_ok = s_fail = s_replies = 0;
    s_reply_valid = false;

    nrf24_set_address_width(NRF24_AW_5B);
    nrf24_set_channel(channel);

    /* 自动 ACK 至少要开 pipe0 —— 回包全靠它 */
    nrf24_enable_auto_ack((uint8_t)((rx_pipe_mask | 0x01) & NRF24_PIPE_ALL));

    /* TX 地址 = 从机的 RX 地址 */
    nrf24_set_tx_address(s_addr, 5);

    /* 关键：pipe0 的地址和 TX 一样、载荷宽度 = 回包长度，
     * 这样从机塞进 ACK 的那 8 字节才会落到我们的 RX FIFO 里 */
    nrf24_set_rx_pipe(NRF24_PIPE_0, s_addr, 5, NRF_RC_DOWN_LEN);

    nrf24_enable_rx_pipe((uint8_t)((rx_pipe_mask | 0x01) & NRF24_PIPE_ALL));

    nrf24_flush_tx();
    nrf24_flush_rx();
    nrf24_clear_flags(NRF24_FLAG_ALL);
    nrf24_set_mode(NRF24_MODE_STANDBY);

    ESP_LOGI(TAG, "2.4G 遥控链路就绪：通道=%u 地址=%02X:%02X:%02X:%02X:%02X "
                  "上行=%dB 回包=%dB",
             (unsigned)channel, s_addr[0], s_addr[1], s_addr[2], s_addr[3],
             s_addr[4], NRF_RC_UP_LEN, NRF_RC_DOWN_LEN);
    return ESP_OK;
}

void nrf_rc_end(void)
{
    nrf24_set_mode(NRF24_MODE_POWERDOWN);
    s_reply_valid = false;
    s_sent = s_ok = s_fail = s_replies = 0;
}

/** 把 RX FIFO 里现有的包都读掉，保留最后一个合法的回包 */
static void drain_replies(void)
{
    uint8_t buf[NRF24_MAX_PAYLOAD];
    uint8_t len = 0, pipe = 0;

    for (int i = 0; i < 3; i++) {
        if (!nrf24_available()) {
            break;
        }
        len = 0;
        if (nrf24_read(buf, sizeof(buf), &len, &pipe) != ESP_OK) {
            break;
        }
        if (len < NRF_RC_DOWN_LEN) {
            continue;
        }
        if (buf[0] != NRF_RC_MAGIC_DOWN || buf[1] != NRF_RC_VERSION) {
            ESP_LOGW(TAG, "回包帧头不对：%02X %02X", buf[0], buf[1]);
            continue;
        }
        if (crc8(buf, NRF_RC_DOWN_LEN - 1) != buf[NRF_RC_DOWN_LEN - 1]) {
            ESP_LOGW(TAG, "回包 CRC 不对");
            continue;
        }
        s_reply.seq    = buf[2];
        s_reply.status = buf[3];
        s_reply.data[0] = buf[4];
        s_reply.data[1] = buf[5];
        s_reply.data[2] = buf[6];
        s_reply.age_ms = now_ms();
        s_reply_valid  = true;
        s_replies++;
    }
}

uint8_t nrf_rc_crc8(const uint8_t *d, size_t n)
{
    return crc8(d, n);
}

void nrf_rc_build_frame(const nrf_rc_input_t *in, uint8_t seq, uint8_t *out)
{
    out[0]  = NRF_RC_MAGIC_UP;
    out[1]  = NRF_RC_VERSION;
    out[2]  = seq;
    out[3]  = in->ljx;
    out[4]  = in->ljy;
    out[5]  = in->rjx;
    out[6]  = in->rjy;
    out[7]  = in->knl;
    out[8]  = in->knr;
    out[9]  = (uint8_t)(in->lever  & 0x0F);
    out[10] = (uint8_t)(in->button & 0x0F);
    out[11] = crc8(out, NRF_RC_UP_LEN - 1);
}

bool nrf_rc_send(const nrf_rc_input_t *in)
{
    if (in == NULL) {
        return false;
    }

    nrf_rc_build_frame(in, ++s_seq, s_up);

    s_sent++;
    esp_err_t ret = nrf24_write(s_addr, s_up, NRF_RC_UP_LEN);

    /* 不管发没发成功都看一眼 RX FIFO：ACK 载荷就在里面 */
    drain_replies();

    if (ret == ESP_OK) {
        s_ok++;
        return true;
    }

    s_fail++;
    ESP_LOGD(TAG, "发送失败 seq=%u 原因=%s", (unsigned)s_seq,
             esp_err_to_name(ret));
    return false;
}

bool nrf_rc_last_reply(nrf_rc_reply_t *out)
{
    if (!s_reply_valid) {
        return false;
    }
    uint32_t age = now_ms() - s_reply.age_ms;
    if (age > 1000) {
        return false;                     /* 一秒没回包就当丢了 */
    }
    if (out != NULL) {
        *out = s_reply;
        out->age_ms = age;
    }
    return true;
}

void nrf_rc_stats(uint32_t *sent, uint32_t *ok, uint32_t *fail, uint32_t *replies)
{
    if (sent)    *sent = s_sent;
    if (ok)      *ok = s_ok;
    if (fail)    *fail = s_fail;
    if (replies) *replies = s_replies;
}

const uint8_t *nrf_rc_address(void)
{
    return s_addr;
}
