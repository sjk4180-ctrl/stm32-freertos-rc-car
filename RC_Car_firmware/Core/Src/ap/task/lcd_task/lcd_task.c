/*
 * lcd_task.c
 *
 *  화면 구성 (16x2)
 *    0행 : 자율  "AUTO S-RIGHT" / "AUTO STOP"
 *          수동  "MANU FWD    450"  (상태 + 속도)
 *    1행 : "F 35 L 24 R 26"   (정면 / 좌 / 우 거리 cm)
 *
 *  모터 제어에 부담을 안 주기 위한 장치
 *    - 250ms에 한 번만 갱신
 *    - 직전 화면과 비교해서 바뀐 글자만 전송 (I2C 글자당 약 1.2ms)
 *    - snprintf 없이 직접 문자 조립
 *    - 낮은 우선순위 태스크에서 돌리면 I2C 전송 중에도 센서/모터 태스크가 끼어들 수 있음
 */

#include "lcd_task.h"
#include "../../../driver/lcd/lcd.h"
#include "../../message.h"
#include "cmsis_os.h"
#include <string.h>

#define LCD_COLS           16
#define LCD_PERIOD_MS      250
#define LCD_MUTEX_WAIT_MS  100

static char shadow[2][LCD_COLS];   /* 지금 LCD에 떠 있는 내용 */

static const char * const dir_name[] = {
	[FAST_FORWARD] = "FAST",
	[SLOW_FORWARD] = "SLOW",
	[RIGHT]        = "RIGHT",
	[LEFT]         = "LEFT",
	[SLIGHT_RIGHT] = "S-RIGHT",
	[SLIGHT_LEFT]  = "S-LEFT",
	[BACKWARD]     = "BACK",
	[U_TURN]       = "U-TURN",
	[STOP]         = "WAIT",
};

static const char * const man_name[] = {
	[MAN_STOP]  = "STOP",
	[MAN_RUN]   = "FWD",
	[MAN_BACK]  = "BACK",
	[MAN_LEFT]  = "LEFT",
	[MAN_RIGHT] = "RIGHT",
};

static void put_str(char *dst, const char *s)
{
	while (*s) *dst++ = *s++;
}

/* 0~999를 오른쪽 정렬 3칸으로 */
static void put_u3(char *dst, uint16_t v)
{
	if (v > 999) v = 999;
	dst[0] = (v >= 100) ? (char)('0' + v / 100) : ' ';
	dst[1] = (v >= 10)  ? (char)('0' + (v / 10) % 10) : ' ';
	dst[2] = (char)('0' + v % 10);
}

/* 바뀐 글자만 LCD로 전송 */
static void flush_row(uint8_t row, const char *line)
{
	if (memcmp(line, shadow[row], LCD_COLS) == 0) return;
	if (osMutexWait(lcdMutexHandle, LCD_MUTEX_WAIT_MS) != osOK) return;

	int cursor = -1;   /* LCD 커서가 가 있는 열 */
	for (int c = 0; c < LCD_COLS; c++) {
		if (line[c] == shadow[row][c]) continue;
		if (c != cursor) Lcd_gotoXY(row, (uint8_t)c);
		Lcd_writeCharData((uint8_t)line[c]);
		shadow[row][c] = line[c];
		cursor = c + 1;
	}
	osMutexRelease(lcdMutexHandle);
}

void lcd_task_init(void)
{
	/* 0으로 채워 두면 첫 갱신 때 화면 전체를 한 번 다시 그림 */
	memset(shadow, 0, sizeof(shadow));
}

void lcd_task(void)
{
	char line[LCD_COLS];

	uint8_t  mode    = car_status.mode;
	uint8_t  running = car_status.running;
	uint8_t  dir     = car_status.dir;
	uint8_t  mstate  = car_status.manual_state;
	int16_t  mspeed  = car_status.manual_speed;
	uint16_t f = car_status.d_front;
	uint16_t l = car_status.d_left;
	uint16_t r = car_status.d_right;

	/* 0행: 모드 + 상태 */
	memset(line, ' ', LCD_COLS);
	if (mode == MODE_MANUAL) {
		put_str(&line[0], "MANU");
		put_str(&line[5], (mstate <= MAN_RIGHT) ? man_name[mstate] : "?");
		put_u3(&line[12], (uint16_t)(mspeed < 0 ? 0 : mspeed));
	} else {
		put_str(&line[0], "AUTO");
		put_str(&line[5], running ? ((dir <= STOP) ? dir_name[dir] : "?") : "STOP");
	}
	flush_row(0, line);

	/* 1행: 거리 */
	memset(line, ' ', LCD_COLS);
	line[0]  = 'F'; put_u3(&line[1],  f);
	line[5]  = 'L'; put_u3(&line[6],  l);
	line[10] = 'R'; put_u3(&line[11], r);
	flush_row(1, line);

	osDelay(LCD_PERIOD_MS);
}
