/*
 * direction_control.c
 *
 *  [자율 모드] distQue(거리 3개) -> 방향 결정 -> 바퀴 속도 -> directionQueue
 *
 *  동작 요약
 *   0) 모드/런스탑: car_status.mode가 AUTO이고 car_status.running이 1일 때만 주행.
 *                  (버튼/통신 처리와 모드 전환은 ManualTask가 함. 수동 모드면 모터 명령을 안 보냄)
 *   1) 직선 구간 : 좌/우 45도 센서 값의 차이로 통로 가운데를 유지 (SLIGHT_LEFT / SLIGHT_RIGHT)
 *   2) 접근 구간 : 정면이 FRONT_SLOW_CM 안으로 들어오면 감속하고,
 *                  이때 어느 쪽이 열려 있는지(코너 방향)를 미리 기억해 둔다 (hint)
 *   3) 코너      : 정면이 FRONT_TURN_CM 안으로 들어오면 제자리 회전 시작.
 *                  좌/우 회전은 TURN_90_MS가 지나거나, 정면이 FRONT_CLEAR_CM 이상 뚫리면 끝 (먼저 되는 쪽)
 *                  U턴은 정면이 FRONT_CLEAR_CM 이상 뚫릴 때까지 돈다
 *   4) 비상      : 너무 가까우면 잠깐 후진, 옆 벽에 붙으면 반대쪽으로 회전
 *   5) 센서 끊김 : 거리 데이터가 RX_MISS_MAX번 연속 안 오면 정지, 다시 오면 자동 재개
 */

#include "direction_control.h"
#include "../../message.h"
#include "cmsis_os.h"
#include "stm32f4xx_hal.h"
#include <stdbool.h>

/* ===================== 튜닝 값 (cm, ms) ===================== */
#define DIST_MAX_CM      150   /* 이보다 큰 값(측정 실패 400 포함)은 이 값으로 자름 */

#define FRONT_SLOW_CM     45   /* 정면이 이보다 가까우면 감속 + 코너 방향 관찰 시작 */
#define FRONT_TURN_CM     30   /* 정면이 이보다 가까우면 회전 시작 (감속 없이 달려오므로 일찍) */
#define FRONT_BACK_CM      6   /* 정면이 이보다 가까우면 후진 */
#define FRONT_CLEAR_CM    40   /* 회전 중 정면이 이보다 멀어지면 회전 끝 (좌/우는 시간과 둘 중 먼저) */

#define SIDE_TARGET_CM    25   /* 통로 정중앙에 똑바로 놓았을 때 L/R 센서 값 (LCD로 보고 맞출 것) */
#define SIDE_OPEN_CM      50   /* 옆 센서가 이보다 멀면 "그쪽은 벽이 없다"로 판단 */
#define SIDE_BLOCK_CM     30   /* 회전 시작 시 양쪽 다 이보다 가까우면 막다른 길 -> U턴 */
#define SIDE_DANGER_CM     9   /* 옆 센서가 이보다 가까우면 반대쪽으로 급회전 */

#define ERR_ON_CM          4   /* 중앙에서 이만큼 벗어나면 보정 시작 */
#define ERR_OFF_CM         2   /* 이 안으로 돌아오면 보정 끝 (히스테리시스) */

#define HINT_MARGIN_CM     8   /* 접근 구간에서 좌우 차이가 이만큼 나면 열린 쪽으로 1표 */
#define HINT_MIN           2   /* 이만큼 표가 모이면 코너 방향 확정 */
#define HINT_MAX           5

#define TURN_90_MS       265   /* 좌/우 90도 회전 시간. 덜 돌면 올리고 더 돌면 내림 (20~30ms씩)
                                  회전 속도(motor_control_task의 RIGHT/LEFT)를 바꾸면 다시 맞출 것 */
#define TURN_MIN_MS      150   /* U턴 최소 시간 */
#define TURN_MAX_MS     1500   /* U턴 최대 시간 (안전장치) */
#define BACK_MS          250   /* 후진 시간 */

#define RX_TIMEOUT_MS    100   /* 거리 데이터 대기 시간 */
#define RX_MISS_MAX        3   /* 이만큼 연속으로 안 오면 센서 끊김으로 보고 정지 */
/* ============================================================ */

/* 방향별 바퀴 속도 (+전진, -후진). 예전 motor_control_task의 속도표를 여기로 옮김 */
typedef struct {
	int16_t left;
	int16_t right;
} wheel_speed_t;

static const wheel_speed_t speed_table[] = {
	[FAST_FORWARD] = {  900,  900 },
	[SLOW_FORWARD] = {  900,  900 },
	[RIGHT]        = {  600, -600 },
	[LEFT]         = { -600,  600 },
	[SLIGHT_RIGHT] = {  900,  800 },
	[SLIGHT_LEFT]  = {  800,  900 },
	[BACKWARD]     = { -600, -600 },
	[U_TURN]       = {  700, -700 },
	[STOP]         = {    0,    0 },
};

typedef enum { ST_DRIVE, ST_TURN, ST_BACK } dc_state_t;

/* 튀는 값 제거용 3개 중앙값 필터 */
typedef struct {
	uint16_t buf[3];
	uint8_t  idx;
	bool     fresh;   /* true면 다음 값 하나로 버퍼 3칸을 모두 채움 (회전 직후 옛날 값 버리기) */
} med_t;

static med_t      mf, ml, mr;
static bool       running;           /* true: 자율 주행 중 (모드 AUTO + running) */
static dc_state_t state;
static uint32_t   state_ms;          /* 현재 상태에 들어온 시각 */
static uint32_t   turn_dir;          /* 지금 하고 있는 회전 (RIGHT / LEFT / U_TURN) */
static int8_t     hint;              /* + : 오른쪽이 열림, - : 왼쪽이 열림 */
static int8_t     steer;             /* -1: 좌 보정 중, 0: 직진, +1: 우 보정 중 */
static uint32_t   last_sent;
static uint8_t    miss;              /* 거리 데이터가 연속으로 안 온 횟수 */

static void med_reset(med_t *m)
{
	m->buf[0] = m->buf[1] = m->buf[2] = DIST_MAX_CM;
	m->idx = 0;
	m->fresh = false;
}

static uint16_t med_push(med_t *m, uint16_t v)
{
	if (v > DIST_MAX_CM) v = DIST_MAX_CM;
	if (m->fresh) {
		m->buf[0] = m->buf[1] = m->buf[2] = v;
		m->fresh = false;
		return v;
	}
	m->buf[m->idx] = v;
	m->idx = (uint8_t)((m->idx + 1) % 3);

	uint16_t a = m->buf[0], b = m->buf[1], c = m->buf[2];
	if (a > b) { uint16_t t = a; a = b; b = t; }
	if (b > c) { b = c; }
	return (a > b) ? a : b;
}

/* 방향이 바뀌었을 때만 큐로 보냄.
 * directionQueue는 길이 1이라 xQueueOverwrite로 덮어써서 항상 바로 전달되게 함
 * (xQueueSend는 큐가 차 있으면 실패해서 다음 거리 값까지 약 50ms 늦어질 수 있음) */
static void send_dir(uint32_t dir)
{
	if (car_status.mode != MODE_AUTO) return;      /* 수동 모드면 모터는 ManualTask 몫 */
	if (dir > STOP) return;
	if (dir == last_sent) return;
	uint32_t cmd = MOTOR_CMD(speed_table[dir].left, speed_table[dir].right);
	xQueueOverwrite(directionQueueHandle, &cmd);
	last_sent = dir;
	car_status.dir = (uint8_t)dir;
}

static void enter_state(dc_state_t st, uint32_t dir, uint32_t now)
{
	state = st;
	state_ms = now;
	if (st == ST_TURN) turn_dir = dir;
	send_dir(dir);
}

/* 주행 상태를 처음(직진 판단)으로 되돌림 */
static void reset_drive(void)
{
	state = ST_DRIVE;
	state_ms = HAL_GetTick();
	hint = 0;
	steer = 0;
}

/* 모드와 런/스탑 상태 확인 (ManualTask가 바꿈) */
static void poll_mode(void)
{
	bool auto_mode = (car_status.mode == MODE_AUTO);
	bool run_now   = auto_mode && car_status.running;

	if (!auto_mode) last_sent = 0xFFFFFFFFu;   /* 자율로 돌아오면 첫 명령을 반드시 다시 보냄 */
	if (run_now && !running) reset_drive();    /* 출발할 때마다 직진 판단부터 */
	running = run_now;
}

/* 좌/우 90도 회전 중이면 true */
static bool in_timed_turn(void)
{
	return running && state == ST_TURN && turn_dir != U_TURN;
}

/* 회전을 끝내고 주행 판단으로 돌아감.
 * 필터에 남은 회전 전/중의 거리 값(정면 벽 등)을 버려서, 돌자마자 또 도는 일을 막음 */
static void end_turn(void)
{
	state = ST_DRIVE;
	hint = 0;
	steer = 0;
	mf.fresh = ml.fresh = mr.fresh = true;
}

/* 코너에서 어느 쪽으로 돌지 결정 */
static uint32_t pick_turn(uint16_t l, uint16_t r)
{
	if (hint >=  HINT_MIN) return RIGHT;       /* 접근하면서 미리 본 방향이 최우선 */
	if (hint <= -HINT_MIN) return LEFT;
	if (l < SIDE_BLOCK_CM && r < SIDE_BLOCK_CM) return U_TURN;   /* 막다른 길 */
	return (r >= l) ? RIGHT : LEFT;
}

void direction_control_init(void)
{
	med_reset(&mf);
	med_reset(&ml);
	med_reset(&mr);
	running = false;                 /* 버튼을 누르기 전에는 출발하지 않음 */
	reset_drive();
	last_sent = 0xFFFFFFFFu;
	miss = 0;
}

void direction_control_task(void)
{
	distance_data d;

	poll_mode();
	if (!running) send_dir(STOP);              /* 자율 모드 정지 (수동 모드면 send_dir이 무시) */

	/* 좌/우 회전 중에는 거리 값을 기다리다 회전 시간을 넘기지 않도록,
	 * 남은 회전 시간만큼만 기다린다 (거리 값은 약 50ms마다 와서 그대로면 최대 50ms 더 돎) */
	uint32_t wait = RX_TIMEOUT_MS;
	if (in_timed_turn()) {
		uint32_t el = HAL_GetTick() - state_ms;
		wait = (el >= TURN_90_MS) ? 0 : (TURN_90_MS - el);
		if (wait > RX_TIMEOUT_MS) wait = RX_TIMEOUT_MS;
	}

	/* 새 거리 값이 올 때까지 대기, 밀린 값이 있으면 가장 최신 것만 사용 */
	if (xQueueReceive(distQueHandle, &d, pdMS_TO_TICKS(wait)) != pdTRUE) {
		if (in_timed_turn() && HAL_GetTick() - state_ms >= TURN_90_MS) {
			end_turn();                    /* 회전 시간 끝 -> 바로 직진, 다음 거리 값부터 보정 */
			send_dir(FAST_FORWARD);
			return;
		}
		if (miss < 255) miss++;
		if (running && miss >= RX_MISS_MAX) {      /* 센서 끊김 -> 안 보이는 채로 달리지 않음 */
			reset_drive();
			send_dir(STOP);
		}
		return;
	}
	while (xQueueReceive(distQueHandle, &d, 0) == pdTRUE) { }
	miss = 0;

	uint16_t f = med_push(&mf, d.d_front);
	uint16_t l = med_push(&ml, d.d_left);
	uint16_t r = med_push(&mr, d.d_right);
	uint32_t now = HAL_GetTick();

	/* LCD 표시용 (정지 중에도 갱신되므로 세워 놓고 센서 값을 확인할 수 있음) */
	car_status.d_front = f;
	car_status.d_left  = l;
	car_status.d_right = r;

	if (!running) return;

	/* ---------- 후진 중 ---------- */
	if (state == ST_BACK) {
		if (now - state_ms < BACK_MS) return;
		enter_state(ST_TURN, pick_turn(l, r), now);     /* 후진 끝 -> 바로 회전 */
		return;
	}

	/* ---------- 회전 중 (방향 고정) ---------- */
	if (state == ST_TURN) {
		uint32_t elapsed = now - state_ms;
		bool done;
		if (turn_dir == U_TURN) {
			done = (elapsed >= TURN_MIN_MS && f > FRONT_CLEAR_CM) || (elapsed >= TURN_MAX_MS);
		} else {
			done = (elapsed >= TURN_90_MS) ||                          /* 시간이 다 됐거나 */
			       (elapsed >= TURN_MIN_MS && f > FRONT_CLEAR_CM);     /* 정면이 열렸으면 끝 */
		}
		if (!done) return;
		end_turn();
		/* 아래 주행 로직으로 바로 이어짐 */
	}

	/* ---------- 주행 ---------- */
	if (f < FRONT_BACK_CM) {
		enter_state(ST_BACK, BACKWARD, now);
		return;
	}

	bool approach = (f < FRONT_SLOW_CM);

	/* 접근 구간에서 열린 쪽 관찰: 벽에 가까워지면 45도 센서 둘 다 정면 벽을 보게 돼서
	 * 구분이 안 되므로, 멀리 있을 때 미리 모아 둔다 */
	if (approach) {
		if (r > l + HINT_MARGIN_CM)      { if (hint <  HINT_MAX) hint++; }
		else if (l > r + HINT_MARGIN_CM) { if (hint > -HINT_MAX) hint--; }
	} else {
		hint = 0;
	}

	if (f < FRONT_TURN_CM) {
		enter_state(ST_TURN, pick_turn(l, r), now);
		return;
	}

	/* 옆 벽에 너무 붙음 -> 반대쪽으로 급회전 (한 주기씩) */
	if (l < SIDE_DANGER_CM || r < SIDE_DANGER_CM) {
		steer = 0;
		send_dir((l < r) ? RIGHT : LEFT);
		return;
	}

	/* 중앙 유지: err > 0 이면 왼쪽에 여유가 더 많음 -> 왼쪽으로 보정 */
	bool lw = (l < SIDE_OPEN_CM);
	bool rw = (r < SIDE_OPEN_CM);
	if (approach && hint >=  HINT_MIN) rw = false;   /* 코너가 열린 쪽은 무시하고 */
	if (approach && hint <= -HINT_MIN) lw = false;   /* 바깥쪽 벽만 따라감 (안쪽 모서리 긁힘 방지) */

	int16_t err;
	if (lw && rw)  err = (int16_t)(((int16_t)l - (int16_t)r) / 2);
	else if (lw)   err = (int16_t)((int16_t)l - SIDE_TARGET_CM);
	else if (rw)   err = (int16_t)(SIDE_TARGET_CM - (int16_t)r);
	else           err = 0;

	if (steer == 0) {
		if (err >  ERR_ON_CM)      steer = -1;
		else if (err < -ERR_ON_CM) steer =  1;
	} else if (steer < 0) {
		if (err <  ERR_OFF_CM) steer = 0;
	} else {
		if (err > -ERR_OFF_CM) steer = 0;
	}

	if (steer < 0)      send_dir(SLIGHT_LEFT);
	else if (steer > 0) send_dir(SLIGHT_RIGHT);
	else                send_dir(approach ? SLOW_FORWARD : FAST_FORWARD);
}
