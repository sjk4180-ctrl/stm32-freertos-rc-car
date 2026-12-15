#include "comm_task.h"
#include "../../message.h"
#include "usart.h"
#include <string.h>

/* USART1은 Bluetooth 데이터 수신 전용. USART2는 USB VCP를 유지한다. */
static osMessageQId rx_queue;
static uint8_t bt_byte, pc_byte;
static char pc_line[16];
static unsigned pc_length;
static uint8_t pc_overflow;

osMessageQDef(uartRx, 64, uint32_t);

void comm_task_init(void)
{
    rx_queue = osMessageCreate(osMessageQ(uartRx), NULL);
    if (rx_queue == NULL) return;

    HAL_UART_Receive_IT(&huart1, &bt_byte, 1);
    HAL_UART_Receive_IT(&huart2, &pc_byte, 1);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1) {
        osMessagePut(rx_queue, 0x100U | bt_byte, 0);
        HAL_UART_Receive_IT(uart, &bt_byte, 1);
    } else if (uart == &huart2) {
        osMessagePut(rx_queue, pc_byte, 0);
        HAL_UART_Receive_IT(uart, &pc_byte, 1);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart1 || uart == &huart2) {
        HAL_UART_Receive_IT(uart, uart == &huart1 ? &bt_byte : &pc_byte, 1);
    }
}

static void send_command(comm_status_t command, uint32_t data)
{
    osMessagePut(commQueueHandle, (data << 8) | (uint32_t)command, 0);
}

static void handle_bt(uint8_t byte)
{
    /* '0'~'9' 및 'P'를 PWM 듀티 0~100%로 변환한다. */
    if (byte == 'P') {
        send_command(COMM_SPEED, 1000U);
        return;
    }
    if (byte >= '0' && byte <= '9') {
        send_command(COMM_SPEED, (uint32_t)(byte - '0') * 100U);
        return;
    }
    switch (byte) {
    case 'R': send_command(COMM_RUN, 1); break;
    case 'Y': send_command(COMM_BACK, 1); break;
    case 'G': send_command(COMM_LEFT, 1); break;
    case 'B': send_command(COMM_RIGHT, 1); break;
    case 'r': case 'y': case 'g': case 'b': case 'S':
        send_command(COMM_STOP, 0);
        break;
    }
}

static void handle_pc(uint8_t byte)
{
    if (byte == '*' || byte == '\r' || byte == '\n') {
        pc_line[pc_length] = '\0';
        if (!pc_overflow) {
            if (strcmp(pc_line, "RUN") == 0) send_command(COMM_RUN, 0);
            else if (strcmp(pc_line, "STOP") == 0) send_command(COMM_STOP, 0);
            else if (pc_length == 6 && strncmp(pc_line, "SPD", 3) == 0 &&
                     pc_line[3] >= '0' && pc_line[3] <= '9' &&
                     pc_line[4] >= '0' && pc_line[4] <= '9' &&
                     pc_line[5] >= '0' && pc_line[5] <= '9') {
                uint32_t duty = (pc_line[3] - '0') * 100U +
                                (pc_line[4] - '0') * 10U + (pc_line[5] - '0');
                send_command(COMM_SPEED, duty);
            }
        }
        pc_length = 0;
        pc_overflow = 0;
    } else if (pc_length < sizeof(pc_line) - 1U) {
        pc_line[pc_length++] = (char)byte;
    } else {
        pc_overflow = 1;
    }
}

void comm_task(void)
{
    if (rx_queue == NULL) return;
    osEvent event = osMessageGet(rx_queue, 10);
    if (event.status != osEventMessage) return;
    if (event.value.v & 0x100U) handle_bt((uint8_t)event.value.v);
    else handle_pc((uint8_t)event.value.v);
}
