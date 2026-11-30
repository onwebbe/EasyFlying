#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <Arduino.h>

using TaskFn = void(*)();

class Scheduler {
public:
    static constexpr uint8_t MAX_TASKS = 12;

    bool addTask(TaskFn fn, uint32_t period_us, const char* name);
    void tick();

    uint32_t getLastJitterUs() const { return _lastJitterUs; }
    uint8_t  getCpuLoadPct()   const { return _cpuLoadPct;  }

private:
    struct Task {
        TaskFn      fn        = nullptr;
        const char* name      = "";
        uint32_t    period_us = 0;
        uint32_t    nextRun_us= 0;
    };
    Task     _tasks[MAX_TASKS];
    uint8_t  _count         = 0;
    uint32_t _busy_us_window= 0;
    uint32_t _window_start  = 0;
    uint32_t _lastJitterUs  = 0;
    uint8_t  _cpuLoadPct    = 0;
};

#endif // SCHEDULER_H
