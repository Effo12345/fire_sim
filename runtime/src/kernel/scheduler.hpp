#pragma once
// A FreeRTOS look-alike on a virtual clock.
//
// Every task has its own OS thread, but only the one holding the run token executes, so all state here is owned by the
// token holder and needs no locks. Time moves in two ways: each PROS call costs a little, and when every task waits
// the clock jumps to the next tick. Nothing depends on real time, so runs repeat exactly.
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <semaphore>
#include <string>
#include <vector>

namespace fire_sim {

inline constexpr std::uint32_t kForever = 0xFFFFFFFF; // TIMEOUT_MAX
inline constexpr std::uint32_t kMaxPriority = 15;     // FreeRTOS clamps to configMAX_PRIORITIES - 1

struct SchedulerSettings {
    // Virtual time one PROS call takes, us. Assumed: real calls vary and nobody measured them. It only has to be above
    // zero, so that a loop polling a sensor without a delay still makes time pass
    std::uint32_t call_cost = 2;

    // Real time a task may run without calling PROS before the program is stopped, s
    double watchdog = 5;
};

// Values match task_state_e_t
enum class TaskState : std::uint8_t { Running, Ready, Blocked, Suspended, Deleted };

// Values match notify_action_e_t
enum class NotifyAction : std::uint8_t { None, Bits, Increment, Overwrite, NoOverwrite };

struct Queue;
struct Task;

struct DeletionNotice {
    Task *task = nullptr;
    std::uint32_t value = 0;
    NotifyAction action = NotifyAction::None;
};

struct Task {
    enum class Wait : std::uint8_t { None, Delay, Receive, Send, Notification };

    std::string name;
    void (*function)(void *) = nullptr;
    void *parameter = nullptr;
    std::uint32_t priority = 0; // Without priority inheritance

    TaskState state = TaskState::Ready;
    Wait wait = Wait::None;
    Queue *queue = nullptr;      // While waiting to receive or send
    std::uint64_t wake_tick = 0; // While blocked with a timeout
    bool wakes = false;          // False: blocked without a timeout
    bool aborted = false;
    std::uint64_t turn = 0; // Order among equal priorities, lowest first

    std::uint32_t notification = 0;
    bool notified = false;
    std::vector<DeletionNotice> deletion_notices;

    bool started = false;
    std::binary_semaphore token{0};
};

// Queues, semaphores and mutexes are one thing, as in FreeRTOS. A mutex holds one empty item while it is free.
struct Queue {
    std::size_t length = 0;
    std::size_t item_size = 0;
    std::vector<std::byte> storage;
    std::size_t head = 0;
    std::size_t count = 0;

    bool mutex = false;
    Task *holder = nullptr;
    std::uint32_t recursion = 0;
};

class Scheduler {
  public:
    // Created on first use and never destroyed: global constructors create tasks, and parked threads outlive main
    static Scheduler &get();

    SchedulerSettings settings;
    std::function<void(std::uint64_t tick)> on_tick;
    std::function<void(const std::string &task)> on_stuck; // Runs on the watchdog's thread

    // Hands the calling thread's control to the tasks. Never returns
    [[noreturn]] void run();

    bool running() const {
        return running_;
    }

    // Charges one PROS call, and lets a task that became due take over. Every API function starts with this
    void enter();

    // Tells the watchdog that the simulator itself is holding time still
    void alive() {
        progress_.fetch_add(1, std::memory_order_relaxed);
    }

    std::uint64_t tick() const {
        return tick_;
    }

    std::uint64_t micros() const {
        return now_;
    }

    Task *create(void (*function)(void *), void *parameter, std::uint32_t priority, const char *name);
    void remove(Task *task);
    void suspend(Task *task);
    void resume(Task *task);
    void setPriority(Task *task, std::uint32_t priority);
    std::uint32_t priority(const Task *task) const;
    Task *current() const;
    Task *find(const std::string &name) const;
    std::uint32_t count() const;

    void delay(std::uint32_t ticks);
    void delayUntil(std::uint32_t *previous, std::uint32_t delta);
    bool abortDelay(Task *task);

    bool notify(Task *task, std::uint32_t value, NotifyAction action, std::uint32_t *previous);
    std::uint32_t takeNotification(bool clear, std::uint32_t timeout);
    bool clearNotification(Task *task);
    void notifyWhenDeleting(Task *target, Task *listener, std::uint32_t value, NotifyAction action);
    void join(Task *task);

    static Queue *createQueue(std::size_t length, std::size_t item_size);
    static Queue *createSemaphore(std::uint32_t limit, std::uint32_t initial);
    static Queue *createMutex();
    void destroy(Queue *queue);
    void reset(Queue *queue);

    bool send(Queue *queue, const void *item, std::uint32_t timeout, bool to_front = false);
    bool receive(Queue *queue, void *item, std::uint32_t timeout, bool peek = false);
    bool takeRecursive(Queue *mutex, std::uint32_t timeout);
    bool giveRecursive(Queue *mutex);

  private:
    Scheduler() = default;

    void advanceTick();
    void reschedule();
    void switchTo(Task *next);
    Task *pick() const;
    void makeReady(Task *task);
    bool block(Task::Wait wait, Queue *queue, std::uint32_t timeout);
    bool deliver(Task *task, std::uint32_t value, NotifyAction action);
    void wakeOne(Queue *queue, Task::Wait wait);
    bool canWait(std::uint32_t timeout);
    void watch();
    static void runTask(Task *task);

    std::vector<Task *> tasks_; // Never shrinks while running, except for deleted tasks
    std::atomic<Task *> current_{nullptr};
    std::atomic<std::uint64_t> progress_{0};
    bool running_ = false;
    bool warned_early_wait_ = false;
    std::uint64_t now_ = 0;  // us
    std::uint64_t tick_ = 0; // ms
    std::uint64_t next_turn_ = 0;
};

} // namespace fire_sim
