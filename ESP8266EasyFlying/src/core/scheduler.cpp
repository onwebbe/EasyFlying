#include "scheduler.h"

bool Scheduler::addTask(TaskFn fn, uint32_t period_us, const char* name) {
    if (_count >= MAX_TASKS || fn == nullptr) return false;
    _tasks[_count].fn        = fn;
    _tasks[_count].name      = name;
    _tasks[_count].period_us = period_us;
    _tasks[_count].nextRun_us= micros() + period_us;
    _count++;
    return true;
}

void Scheduler::tick() {
    const uint32_t now = micros();

    // 一轮 tick 内 fire 所有到期任务 (而不是只跑 index 0 的那个).
    // 原来的 break 会让高频 500Hz 任务 (index 0) 持续抢占, 100Hz 任务
    // (index 1+) 被饿死 → 姿态欧拉角不更新, Setup 页立方体不转.
    for (uint8_t i = 0; i < _count; ++i) {
        Task& t = _tasks[i];
        if ((int32_t)(now - t.nextRun_us) >= 0) {
            uint32_t jitter = now - t.nextRun_us;
            if (jitter > _lastJitterUs) _lastJitterUs = jitter;

            uint32_t t0 = micros();
            t.fn();
            uint32_t dt = micros() - t0;
            _busy_us_window += dt;

            t.nextRun_us += t.period_us;
            // 若滞后超过 1 周期, 重基准到 now, 防止集中补齐导致雪崩
            if ((int32_t)(micros() - t.nextRun_us) > (int32_t)t.period_us) {
                t.nextRun_us = micros() + t.period_us;
            }
        }
    }

    // 100ms 滚动窗口统计 CPU 占用
    if (now - _window_start >= 100000UL) {
        _cpuLoadPct = (uint8_t)((_busy_us_window * 100UL) / (now - _window_start));
        _busy_us_window = 0;
        _window_start   = now;
    }
}
