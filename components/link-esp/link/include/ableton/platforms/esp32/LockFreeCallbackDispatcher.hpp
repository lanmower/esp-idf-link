/* Copyright 2020, Ableton AG, Berlin. All rights reserved.
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 *  If you would like to incorporate Link into a proprietary software application,
 *  please contact <link-devs@ableton.com>.
 */

#pragma once

#include <ableton/platforms/esp32/Hooks.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace ableton
{
namespace platforms
{
namespace esp32
{

// Runs a callback on a task owned by this instance whenever invoke() is called, and at
// least once per fallbackPeriod.
//
// Upstream signals a condition variable under try_lock(), so a signal is dropped
// whenever the lock is contended and the callback then waits out the fallback period.
// A FreeRTOS direct-to-task notification never blocks the caller, is safe from a task
// or an ISR, and is never lost (several invokes coalesce into one wake-up), so a commit
// from the real-time thread reaches the Link task within one scheduling slot.
template <typename Callback, typename Duration>
class LockFreeCallbackDispatcher
{
public:
  LockFreeCallbackDispatcher(Callback callback, Duration fallbackPeriod)
    : mCallback(std::move(callback))
    , mFallbackPeriod(std::move(fallbackPeriod))
    , mRunning(false)
    , mTaskHandle(nullptr)
    , mExited(xSemaphoreCreateBinaryStatic(&mExitedBuffer))
  {
  }

  ~LockFreeCallbackDispatcher() { stop(); }

  LockFreeCallbackDispatcher(const LockFreeCallbackDispatcher&) = delete;
  LockFreeCallbackDispatcher& operator=(const LockFreeCallbackDispatcher&) = delete;

  void start()
  {
    if (mRunning.exchange(true))
    {
      return;
    }
    TaskHandle_t handle = nullptr;
    xTaskCreatePinnedToCore(run,
                            "link_cb",
                            LINK_ESP_DISPATCH_STACK,
                            this,
                            LINK_ESP_DISPATCH_PRIORITY,
                            &handle,
                            LINK_ESP_TASK_CORE_ID);
    mTaskHandle.store(handle);
  }

  // Lets the task finish its current callback and exit on its own: deleting it from
  // outside could leave a lock it holds taken forever.
  void stop()
  {
    if (!mRunning.exchange(false))
    {
      return;
    }
    TaskHandle_t handle = mTaskHandle.exchange(nullptr);
    if (handle == nullptr)
    {
      return;
    }
    xTaskNotifyGive(handle);
    if (xSemaphoreTake(mExited, pdMS_TO_TICKS(1000)) != pdTRUE)
    {
      vTaskDelete(handle);
    }
  }

  void invoke()
  {
    TaskHandle_t handle = mTaskHandle.load();
    if (handle == nullptr)
    {
      return;
    }
    if (xPortInIsrContext())
    {
      BaseType_t woken = pdFALSE;
      vTaskNotifyGiveFromISR(handle, &woken);
      portYIELD_FROM_ISR(woken);
    }
    else
    {
      xTaskNotifyGive(handle);
    }
  }

private:
  static void run(void* userData)
  {
    auto dispatcher = static_cast<LockFreeCallbackDispatcher*>(userData);
    const auto fallbackMs =
      std::chrono::duration_cast<std::chrono::milliseconds>(dispatcher->mFallbackPeriod)
        .count();
    const TickType_t fallbackTicks =
      fallbackMs > 0 ? std::max<TickType_t>(1, pdMS_TO_TICKS(fallbackMs)) : 1;
    while (dispatcher->mRunning.load())
    {
      ulTaskNotifyTake(pdTRUE, fallbackTicks);
      if (!dispatcher->mRunning.load())
      {
        break;
      }
      dispatcher->mCallback();
    }
    xSemaphoreGive(dispatcher->mExited);
    vTaskDelete(nullptr);
  }

  Callback mCallback;
  Duration mFallbackPeriod;
  std::atomic<bool> mRunning;
  std::atomic<TaskHandle_t> mTaskHandle;
  StaticSemaphore_t mExitedBuffer;
  SemaphoreHandle_t mExited;
};

} // namespace esp32
} // namespace platforms
} // namespace ableton
