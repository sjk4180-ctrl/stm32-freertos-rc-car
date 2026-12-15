/*
 * manual_task.c
 *
 *  파트너의 motor_control_task 로직을 옮긴 것. 모터를 직접 돌리지 않고
 *  directionQueue로 바퀴 속도만 보낸다. 버튼과 통신 명령을 여기서 한 곳에서 받아
 *  자율/수동 모드도 함께 관리한다.
 *
 *  모드 전환 규칙
 *   - 전원 ON          : 자율 모드, 정지
 *   - MODE 버튼(PC0)   : 자율 <-> 수동 전환. 어느 쪽으로 바뀌든 정지 상태에서 시작
 *   - 자율 모드에서
 *       RUN/STOP 버튼  : 자율 주행 시작 <-> 정지
 *       BT/PC 정지(S)  : 자율 주행 정지 (안전용)
 *       BT/PC 이동 명령, LEFT/RIGHT 버튼 : 무시 (속도 명령은 저장해 뒀다가 수동 모드에서 사용)
 *   - 수동 모드에서
 *       파트너 코드와 같은 동작 (RUN/STOP 버튼 = 전진 <-> 정지, LEFT/RIGHT 버튼, BT/PC 명령,
 *       블루투스 이동 명령이 2초 동안 없으면 정지, 좌/우는 한쪽 바퀴 정지 + 속도 150 추가)
 */

#include "manual_task.h"
#include "../../message.h"
#include "cmsis_os.h"
#include "stm32f4xx_hal.h"

#define BT_MOTION_LIMIT_MS  2000U   /* 블루투스 이동 명령이 이만큼 안 오면 정지 */
#define MANUAL_TURN_BOOST    150    /* 수동 좌/우 회전 시 속도 추가 */
#define RESEND_MS            100U   /* 수동 모드에서 같은 명령도 주기적으로 다시 보냄 */

static manual_state_t state = MAN_STOP;
static int16_t  manual_speed = 450;
static uint8_t  bluetooth_motion;
static uint32_t last_bt_motion;
static uint32_t last_cmd = 0xFFFFFFFFu;
static uint32_t last_send_ms;

/* 수동 모드로 전환: 자율 주행은 멈추고, 수동은 정지 상태에서 시작 */
static void enter_manual(void)
{
	car_status.running = 0;
	car_status.mode = MODE_MANUAL;
	state = MAN_STOP;
	bluetooth_motion = 0;
	last_cmd = 0xFFFFFFFFu;            /* 다음 주기에 반드시 명령을 보내게 함 */
}

/* 자율 모드로 복귀: 정지 상태에서 시작 */
static void enter_auto(void)
{
	uint32_t stop = MOTOR_CMD(0, 0);
	state = MAN_STOP;
	bluetooth_motion = 0;
	car_status.running = 0;
	car_status.mode = MODE_AUTO;
	xQueueOverwrite(directionQueueHandle, &stop);   /* 자율 쪽이 STOP을 보내기 전에 바로 멈춤 */
}

static void handle_button(uint32_t btn)
{
	bluetooth_motion = 0;

	if (btn == BTN_MODE) {
		if (car_status.mode == MODE_AUTO) enter_manual();
		else enter_auto();
		return;
	}

	if (car_status.mode == MODE_AUTO) {           /* 자율 모드: 출발/정지만 */
		if (btn == BTN_RUN_STOP) car_status.running = !car_status.running;
		return;
	}

	switch (btn) {                                /* 수동 모드: 파트너 코드와 같음 */
	case BTN_RUN_STOP: state = (state == MAN_STOP)  ? MAN_RUN : MAN_STOP;  break;
	case BTN_LEFT:     state = (state == MAN_LEFT)  ? MAN_RUN : MAN_LEFT;  break;
	case BTN_RIGHT:    state = (state == MAN_RIGHT) ? MAN_RUN : MAN_RIGHT; break;
	default: break;
	}
}

/* 수동 상태 + 속도 -> 좌우 바퀴 속도 (파트너 dc_motor 동작과 같게: 회전은 한쪽 바퀴 정지) */
static uint32_t manual_to_cmd(void)
{
	int16_t d = manual_speed;
	int16_t t = (d > 0) ? (int16_t)(d + MANUAL_TURN_BOOST) : 0;

	switch (state) {
	case MAN_RUN:   return MOTOR_CMD( d,  d);
	case MAN_BACK:  return MOTOR_CMD(-d, -d);
	case MAN_LEFT:  return MOTOR_CMD( 0,  t);
	case MAN_RIGHT: return MOTOR_CMD( t,  0);
	case MAN_STOP:
	default:        return MOTOR_CMD( 0,  0);
	}
}

void manual_task_init(void)
{
	state = MAN_STOP;
	car_status.manual_state = MAN_STOP;
	car_status.manual_speed = manual_speed;
}

void manual_task(void)
{
	/* ---------- 버튼 ---------- */
	osEvent button = osMessageGet(btnQueHandle, 0);
	if (button.status == osEventMessage) handle_button(button.value.v);

	/* ---------- 블루투스 / PC 명령 (한 주기에 밀린 것 모두 처리, STOP 우선) ---------- */
	uint8_t stop_requested = 0;
	for (unsigned i = 0; i < 16; ++i) {
		osEvent command = osMessageGet(commQueueHandle, 0);
		if (command.status != osEventMessage) break;
		uint32_t data = command.value.v >> 8;
		uint32_t code = command.value.v & 0xffU;
		if (code == COMM_STOP)  { stop_requested = 1; continue; }
		if (code == COMM_SPEED) { manual_speed = (int16_t)data; continue; }
		if (car_status.mode != MODE_MANUAL) continue;   /* 자율 모드에서는 이동 명령 무시 */
		switch (code) {
		case COMM_RUN:   state = MAN_RUN;   break;
		case COMM_BACK:  state = MAN_BACK;  break;
		case COMM_LEFT:  state = MAN_LEFT;  break;
		case COMM_RIGHT: state = MAN_RIGHT; break;
		default: continue;
		}
		bluetooth_motion = data != 0;
		last_bt_motion = HAL_GetTick();
	}
	if (stop_requested) {
		if (car_status.mode == MODE_MANUAL) state = MAN_STOP;
		else car_status.running = 0;           /* 자율 주행 중에도 S로 멈출 수 있게 */
		bluetooth_motion = 0;
	}
	if (bluetooth_motion && HAL_GetTick() - last_bt_motion >= BT_MOTION_LIMIT_MS) {
		state = MAN_STOP;
		bluetooth_motion = 0;
	}

	car_status.manual_state = (uint8_t)state;
	car_status.manual_speed = manual_speed;

	/* ---------- 수동 모드일 때만 모터 명령 ---------- */
	if (car_status.mode != MODE_MANUAL) return;

	uint32_t cmd = manual_to_cmd();
	uint32_t now = HAL_GetTick();
	if (cmd != last_cmd || now - last_send_ms >= RESEND_MS) {
		xQueueOverwrite(directionQueueHandle, &cmd);
		last_cmd = cmd;
		last_send_ms = now;
	}
}
