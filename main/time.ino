// 时间相关函数
// Time related functions

#include <esp_timer.h>

float loopRate; // Hz
static int64_t lastStepUs = -1;

void step() {
	int64_t nowUs = esp_timer_get_time();
	if (lastStepUs < 0 || isnan(t)) {
		dt = 0; // assume dt to be zero on first step and on reset
	} else {
		int64_t deltaUs = nowUs - lastStepUs;
		dt = (deltaUs > 0) ? (deltaUs / 1000000.0f) : 0.0f;
	}
	lastStepUs = nowUs;
	t = (float)(nowUs / 1000000.0);

	computeLoopRate();
}

void computeLoopRate() {
	static int64_t windowStartUs = -1;
	static uint32_t rate = 0;
	int64_t nowUs = (lastStepUs >= 0) ? lastStepUs : esp_timer_get_time();
	if (windowStartUs < 0) {
		windowStartUs = nowUs;
	}
	rate++;
	if (nowUs - windowStartUs >= 1000000LL) { // 1 second window
		loopRate = rate;
		windowStartUs = nowUs;
		rate = 0;
	}
}
