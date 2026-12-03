# Clock {#KERNEL_DPL_CLOCK_PAGE}

[TOC]

## Features Supported

- Provide system tick functionality using a single timer to periodically interrupt the CPU
- Default tick period is 1000 usecs
- Using this system tick,
  - Users can create arbitrary number of clock objects
  - When a clock object expires, a user specified callback is called
  - Clock expiry time is specified in units of clock ticks
  - Each clock can be started in one-shot callback or periodic callback mode
- Provides APIs to wait 'n' clock ticks, get current clock ticks
- Provides APIs to convert clock ticks to time in usecs and vica versa
- API to get current time in units of usecs

## Features NOT Supported

NA

## Important Usage Guidelines

- The user specific callback can be called in interrupt, SWI or task context depending on the underlying RTOS that is used
  - In no-RTOS case, the callback is called in interrupt context
  - It is recommended to assume that the callback is called in ISR context and not block within the callback.
  - Typically one should do very limited work within the callback itself and defer the larger part of the work to a task via a semaphore post.
- \ref ClockP_usleep and \ref ClockP_sleep will block until the user specified time is expired.
  - In no-RTOS case, there is only a single main task and that will block or spin until the ticks have elasped
  - In RTOS case, the current executing task will 'pend' and schedular will switch to another ready task
  - In both cases ISR's are still active
  - In RTOS case, actual sleep will be in the range of `sleep time - ClockP_ticksToUsec(1)` to `sleep time`. If you need to guarantee atleast minimum
    sleep of `sleep time`, you need to sleep for `sleep time + ClockP_ticksToUsec(1)`, i.e there will be a error on 1 OS tick at max.
  - In FreeRTOS case, \ref ClockP_usleep does not sleep accurately, because it is based on OS ticks:
    - If `sleep time` is one tick or more, only the whole number of ticks (`sleep time / ClockP_ticksToUsec(1)`, rounded down) is slept and the sub-tick remainder is dropped.
      The sleep starts at an arbitrary point within the current tick, so the first tick is only partial and the sleep can return up to 1 OS tick earlier than requested.
      E.g. with a 1000us tick, `ClockP_usleep(1900)` sleeps for 1 tick, which is anywhere between 0us and 1000us.
    - If `sleep time` is less than one tick, the task busy-waits on the high resolution time and this is accurate, but the CPU is not released to other tasks.
    - The sleep can also return later than requested if the task is delayed by ISRs or higher priority tasks.
  - In FreeRTOS case, if precise sleep time is needed (sleep must never return earlier than requested), use `ClockP_usleep_precision` instead of \ref ClockP_usleep
- `ClockP_usleep_precision` (FreeRTOS only) behaves like \ref ClockP_usleep but guarantees that the sleep never returns earlier than the requested time.
  - The whole ticks are slept (task is 'pended' in RTOS case) and the remaining sub-tick duration is busy-waited on the high resolution time
- When using multiple CPUs, make sure each CPU uses a different HW timer else the tick ISR will not trigger as expected.
- Recommended value of tick period is 1ms or 1000us
- Adding any module in SysConfig, automatically adds a clock module with a timer configured for 1ms. The default timer is chosen
  such that it does not overlap with a timer from another CPU.
\cond !SOC_AM65X
- In M4F, the M4F internal SysTick timer is used.
\endcond
\cond !SOC_AM62X
- In R5F, one of the many SOC level timer is used.
\endcond
- \ref ClockP_getTimeUsec shouldn't be called from an ISR with priority higher than that of Tick Interrupt. This is because Tick interrupt won't be able to preempt the current ISR and \ref ClockP_getTimeUsec may return incorrect value.

## Example Usage

Include the below file to access the APIs,
\snippet ClockP_sample.c include

Example callback that increments a global counter based on the clock that invoked the callback
\snippet ClockP_sample.c callback

Example usage to create a clock in one shot mode wit timer expiery of 10ms
\snippet ClockP_sample.c oneshot mode

Example usage to create a clock in one shot mode with timer period of 100ms
\snippet ClockP_sample.c periodic mode

Example usage to measure time and profile a function
\snippet ClockP_sample.c time

## API

\ref KERNEL_DPL_CLOCK