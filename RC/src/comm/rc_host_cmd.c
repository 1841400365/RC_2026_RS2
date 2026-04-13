#include "comm/rc_host_cmd.h"

#include "usart.h"
#include <stdlib.h>
#include <string.h>

#define RC_HOST_CMD_RX_LINE_MAX_LEN 64U

static uint8_t s_rx_byte = 0U;
static char s_rx_line_buf[RC_HOST_CMD_RX_LINE_MAX_LEN];
static char s_ready_line_buf[RC_HOST_CMD_RX_LINE_MAX_LEN];
static uint8_t s_rx_line_len = 0U;
static volatile uint8_t s_line_ready = 0U;

static void rc_host_cmd_restart_rx_it(void);
static void rc_host_cmd_push_rx_char(char ch);
static void rc_host_cmd_copy_line_from_isr(void);
static RcHostCmd_t rc_host_cmd_parse_line(const char *line);
static uint8_t rc_host_cmd_parse_prefixed_float(const char *line,
                                                const char *prefix,
                                                float *out_value_rad);
static void rc_host_cmd_sanitize_line(const char *line,
                                      char *out_line,
                                      size_t out_line_size);
static char rc_host_cmd_ascii_to_upper(char ch);

/**
 * @brief 初始化上位机串口命令接收
 *
 * @note
 * 1. 当前复用 USART1：TX 继续用于调试输出，RX 用于接收上位机命令。
 * 2. 接收采用“1 字节中断 + 行缓冲”的直白方案，便于后续维护和抓包排查。
 */
void rc_host_cmd_init(void)
{
    s_rx_byte = 0U;
    s_rx_line_len = 0U;
    s_line_ready = 0U;
    memset(s_rx_line_buf, 0, sizeof(s_rx_line_buf));
    memset(s_ready_line_buf, 0, sizeof(s_ready_line_buf));

    rc_host_cmd_restart_rx_it();
}

void rc_host_cmd_process_rx_complete(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) {
        return;
    }

    rc_host_cmd_push_rx_char((char)s_rx_byte);
    rc_host_cmd_restart_rx_it();
}

void rc_host_cmd_process_uart_error(UART_HandleTypeDef *huart)
{
    if (huart != &huart1) {
        return;
    }

    rc_host_cmd_restart_rx_it();
}

uint8_t rc_host_cmd_fetch(RcHostCmd_t *out_cmd)
{
    RcHostCmd_t parsed_cmd;
    char local_line_buf[RC_HOST_CMD_RX_LINE_MAX_LEN];

    if (out_cmd == NULL) {
        return 0U;
    }

    if (s_line_ready == 0U) {
        return 0U;
    }

    __disable_irq();
    memcpy(local_line_buf, s_ready_line_buf, sizeof(local_line_buf));
    s_line_ready = 0U;
    __enable_irq();

    parsed_cmd = rc_host_cmd_parse_line(local_line_buf);
    if (parsed_cmd.type == RC_HOST_CMD_NONE) {
        return 0U;
    }

    *out_cmd = parsed_cmd;
    return 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    rc_host_cmd_process_rx_complete(huart);
}

static void rc_host_cmd_restart_rx_it(void)
{
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}

static void rc_host_cmd_push_rx_char(char ch)
{
    if ((ch == '\r') || (ch == '\n')) {
        if (s_rx_line_len == 0U) {
            return;
        }

        s_rx_line_buf[s_rx_line_len] = '\0';
        rc_host_cmd_copy_line_from_isr();
        s_rx_line_len = 0U;
        return;
    }

    if (s_rx_line_len >= (RC_HOST_CMD_RX_LINE_MAX_LEN - 1U)) {
        s_rx_line_len = 0U;
        return;
    }

    s_rx_line_buf[s_rx_line_len] = ch;
    s_rx_line_len++;
}

static void rc_host_cmd_copy_line_from_isr(void)
{
    memcpy(s_ready_line_buf, s_rx_line_buf, sizeof(s_ready_line_buf));
    s_line_ready = 1U;
}

static RcHostCmd_t rc_host_cmd_parse_line(const char *line)
{
    RcHostCmd_t cmd;
    float parsed_value_rad = 0.0f;
    char sanitized_line[RC_HOST_CMD_RX_LINE_MAX_LEN];

    cmd.type = RC_HOST_CMD_NONE;
    cmd.value_rad = 0.0f;

    if (line == NULL) {
        return cmd;
    }

    rc_host_cmd_sanitize_line(line, sanitized_line, sizeof(sanitized_line));
    if (sanitized_line[0] == '\0') {
        return cmd;
    }

    /* 短命令优先，便于串口工具直接手敲。
     * 这里额外容忍首尾空格和小写输入，减少串口工具设置差异带来的误操作。 */
    if (strcmp(sanitized_line, "ZS") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_SAVE_CURRENT;
        return cmd;
    }

    if (strcmp(sanitized_line, "ZG") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_GET;
        return cmd;
    }

    if (strcmp(sanitized_line, "ZC") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_CLEAR;
        return cmd;
    }

    if (rc_host_cmd_parse_prefixed_float(sanitized_line, "ZR=", &parsed_value_rad)) {
        cmd.type = RC_HOST_CMD_ZERO_SET_RAD;
        cmd.value_rad = parsed_value_rad;
        return cmd;
    }

    /* 保留旧命令兼容，避免已有上位机脚本失效。 */
    if (strcmp(sanitized_line, "ZERO SAVE") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_SAVE_CURRENT;
        return cmd;
    }

    if (strcmp(sanitized_line, "ZERO GET") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_GET;
        return cmd;
    }

    if (strcmp(sanitized_line, "ZERO CLEAR") == 0) {
        cmd.type = RC_HOST_CMD_ZERO_CLEAR;
        return cmd;
    }

    if (rc_host_cmd_parse_prefixed_float(sanitized_line, "ZERO SET ", &parsed_value_rad)) {
        cmd.type = RC_HOST_CMD_ZERO_SET_RAD;
        cmd.value_rad = parsed_value_rad;
    }

    return cmd;
}

static uint8_t rc_host_cmd_parse_prefixed_float(const char *line,
                                                const char *prefix,
                                                float *out_value_rad)
{
    char *parse_end = NULL;
    float parsed_value_rad = 0.0f;
    size_t prefix_len = 0U;

    if ((line == NULL) || (prefix == NULL) || (out_value_rad == NULL)) {
        return 0U;
    }

    prefix_len = strlen(prefix);
    if (strncmp(line, prefix, prefix_len) != 0) {
        return 0U;
    }

    parsed_value_rad = strtof(&line[prefix_len], &parse_end);
    if ((parse_end == NULL) || (*parse_end != '\0')) {
        return 0U;
    }

    *out_value_rad = parsed_value_rad;
    return 1U;
}

static void rc_host_cmd_sanitize_line(const char *line,
                                      char *out_line,
                                      size_t out_line_size)
{
    size_t start_index = 0U;
    size_t end_index = 0U;
    size_t out_index = 0U;

    if ((line == NULL) || (out_line == NULL) || (out_line_size == 0U)) {
        return;
    }

    while ((line[start_index] == ' ') || (line[start_index] == '\t')) {
        start_index++;
    }

    end_index = strlen(line);
    while (end_index > start_index) {
        char tail_ch = line[end_index - 1U];
        if ((tail_ch != ' ') && (tail_ch != '\t')) {
            break;
        }
        end_index--;
    }

    while ((start_index < end_index) && (out_index < (out_line_size - 1U))) {
        out_line[out_index] = rc_host_cmd_ascii_to_upper(line[start_index]);
        out_index++;
        start_index++;
    }

    out_line[out_index] = '\0';
}

static char rc_host_cmd_ascii_to_upper(char ch)
{
    if ((ch >= 'a') && (ch <= 'z')) {
        return (char)(ch - ('a' - 'A'));
    }

    return ch;
}
