#if defined(PLATFORM_ESP32)
#include "hwTimer.h"
#include "logging.h"

void (*hwTimer::callbackTick)() = nullptr;
void (*hwTimer::callbackTock)() = nullptr;

volatile bool hwTimer::running = false;
volatile bool hwTimer::isTick = false;

volatile uint32_t hwTimer::HWtimerInterval = TimerIntervalUSDefault;
volatile int32_t hwTimer::PhaseShift = 0;
volatile int32_t hwTimer::FreqOffset = 0;
volatile uint32_t hwTimer::TickOffsetNext = 0;
static uint32_t tickOffsetCur = 0; // ticks from this frame's tock to its tick; 0 = half interval
#if !defined(TARGET_TX)
static int32_t alarmCarry = 0; // RX: ticks the alarm floor cut off, owed by the next alarm
#endif

// Internal implementation specific variables
static hw_timer_t *timer = NULL;
static portMUX_TYPE isrMutex = portMUX_INITIALIZER_UNLOCKED;

#if defined(TARGET_RX)
#define HWTIMER_TICKS_PER_US 5
#else
#define HWTIMER_TICKS_PER_US 1
#endif

void ICACHE_RAM_ATTR hwTimer::init(void (*callbackTick)(), void (*callbackTock)())
{

    if (!timer)
    {
        hwTimer::callbackTick = callbackTick;
        hwTimer::callbackTock = callbackTock;
        timer = timerBegin(0, (APB_CLK_FREQ / 1000000 / HWTIMER_TICKS_PER_US), true);
        timerAttachInterrupt(timer, hwTimer::callback, true);
        DBGLN("hwTimer Init");
    }
}

void ICACHE_RAM_ATTR hwTimer::stop()
{
    if (timer && running)
    {
        running = false;
        timerAlarmDisable(timer);
        DBGLN("hwTimer stop");
    }
}

void ICACHE_RAM_ATTR hwTimer::resume()
{
    if (timer && !running)
    {
        // The timer must be restarted so that the new timerAlarmWrite() period is set.
        timerRestart(timer);
#if defined(TARGET_TX)
        timerAlarmWrite(timer, HWtimerInterval, true);
#else
        // We want the timer to fire tock() ASAP after enabling
        // tock() should always be the first event to maintain consistency
        isTick = false;
        alarmCarry = 0;
        // When using EDGE triggered timer, enabling the timer causes an edge so the interrupt
        // is fired immediately
        // Unlike the 8266 timer, the ESP32 timer can be started without delay.
        // It does not interrupt the currently running IsrCallback(), but triggers immediately once it has completed.
        timerAlarmWrite(timer, 0 * HWTIMER_TICKS_PER_US, true);
#endif
        running = true;
        timerAlarmEnable(timer);
        DBGLN("hwTimer resume");
    }
}

void ICACHE_RAM_ATTR hwTimer::updateInterval(uint32_t time)
{
    // timer should not be running when updateInterval() is called
    HWtimerInterval = time * HWTIMER_TICKS_PER_US;
    if (timer)
    {
        DBGLN("hwTimer interval: %d", time);
        timerAlarmWrite(timer, HWtimerInterval, true);
    }
}

void ICACHE_RAM_ATTR hwTimer::phaseShift(int32_t newPhaseShift)
{
    int32_t minTicks = -(HWtimerInterval >> 2);
    int32_t maxTicks = (HWtimerInterval >> 2);

    // Convert microseconds to ticks first, then clamp to the valid tick range
    int32_t newPhaseShiftTicks = newPhaseShift * HWTIMER_TICKS_PER_US;
    PhaseShift = constrain(newPhaseShiftTicks, minTicks, maxTicks);
}

#if !defined(TARGET_TX)
// An MLINK tick can sit as little as 1 ms after the tock, while a phase shift can pull up to a quarter frame (37 ms at
// M150): the sum must not go negative, or as an unsigned alarm it arms the timer ~14 minutes out. What the floor cuts
// off is carried into the next alarm (alarmCarry), so a large shift still lands in full.
static inline uint32_t ICACHE_RAM_ATTR alarmTicks(int32_t ticks)
{
    const int32_t minTicks = 100 * HWTIMER_TICKS_PER_US;
    ticks += alarmCarry;
    alarmCarry = 0;
    if (ticks < minTicks)
    {
        alarmCarry = ticks - minTicks;
        return minTicks;
    }
    return (uint32_t)ticks;
}

void ICACHE_RAM_ATTR hwTimer::setIntervalNoAlarm(uint32_t us)
{
    // Caller holds isrMutex (called from hwTimer::callbackTick). Clear stale carry, clamp PhaseShift to the new
    // quarter-frame, and rescale per-frame FreqOffset so jumping e.g. 150 -> 20 ms cannot collapse frames.
    const uint32_t oldInterval = HWtimerInterval;
    const uint32_t newInterval = us * HWTIMER_TICKS_PER_US;
    HWtimerInterval = newInterval;
    alarmCarry = 0;
    const int32_t lim = (int32_t)(newInterval >> 2);
    if (PhaseShift < -lim)
        PhaseShift = -lim;
    else if (PhaseShift > lim)
        PhaseShift = lim;
    FreqOffset = oldInterval ? (int32_t)(((int64_t)FreqOffset * newInterval) / oldInterval) : 0;
}
#endif

void ICACHE_RAM_ATTR hwTimer::callback(void)
{
    if (running)
    {
        portENTER_CRITICAL_ISR(&isrMutex);
#if defined(TARGET_TX)
        callbackTock();
#else
        if (hwTimer::isTick)
        {
            // tick -> next tock: the rest of the interval
            int32_t toTock = (int32_t)(tickOffsetCur ? (HWtimerInterval - tickOffsetCur) : (HWtimerInterval >> 1));
            timerAlarmWrite(timer, alarmTicks(toTock + FreqOffset), true);
            hwTimer::callbackTick();
        }
        else
        {
            // tock -> tick: mid-interval, or where the frame plan put it
            tickOffsetCur = (TickOffsetNext && TickOffsetNext < HWtimerInterval) ? TickOffsetNext : 0;
            int32_t toTick = (int32_t)(tickOffsetCur ? tickOffsetCur : (HWtimerInterval >> 1));
            timerAlarmWrite(timer, alarmTicks(toTick + FreqOffset + PhaseShift), true);
            PhaseShift = 0;
            hwTimer::callbackTock();
        }
        hwTimer::isTick = !hwTimer::isTick;
#endif
        portEXIT_CRITICAL_ISR(&isrMutex);
    }
}

#endif
