#include "kernel/scheduler.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <exception>
#include <thread>

namespace fire_sim {
namespace {
constexpr std::uint64_t kTickMicros = 1000; // configTICK_RATE_HZ is 1000
constexpr std::size_t kMaxNameLength = 31;  // configMAX_TASK_NAME_LEN counts the terminator

// How much of a timeout is left, counted from the tick the call started on
std::uint32_t remaining(std::uint32_t timeout, std::uint64_t start, std::uint64_t now) {
    if (timeout == kForever) {
        return kForever;
    }

    const std::uint64_t elapsed = now - start;

    return elapsed >= timeout ? 0 : timeout - static_cast<std::uint32_t>(elapsed);
}
} // namespace

Scheduler &Scheduler::get() {
    static Scheduler *scheduler = new Scheduler;

    return *scheduler;
}

//================================ Switching ================================//

void Scheduler::run() {
    running_ = true;
    std::thread([this] { watch(); }).detach();

    Task *first = pick();
    while (!first) {
        now_ = (tick_ + 1) * kTickMicros;
        advanceTick();
        first = pick();
    }

    switchTo(first);

    // The program ends from inside a task, so this thread only has to stay out of the way
    for (;;) {
        std::this_thread::sleep_for(std::chrono::hours(1));
    }
}

void Scheduler::enter() {
    if (!running_) {
        return;
    }

    progress_.fetch_add(1, std::memory_order_relaxed);
    now_ += settings.call_cost;

    if (now_ / kTickMicros > tick_) {
        while (now_ / kTickMicros > tick_) {
            advanceTick();
        }

        // The tick ends this task's time slice
        current()->turn = next_turn_++;
        reschedule();
    }
}

void Scheduler::advanceTick() {
    ++tick_;
    progress_.fetch_add(1, std::memory_order_relaxed);

    if (on_tick) {
        on_tick(tick_);
    }

    for (Task *task : tasks_) {
        if (task->state == TaskState::Blocked && task->wakes && task->wake_tick <= tick_) {
            makeReady(task);
        }
    }
}

// Runs the best ready task, letting time pass until there is one
void Scheduler::reschedule() {
    if (!running_) {
        return;
    }

    Task *next = pick();
    while (!next) {
        now_ = (tick_ + 1) * kTickMicros;
        advanceTick();
        next = pick();
    }

    if (next != current()) {
        switchTo(next);
    }
}

void Scheduler::switchTo(Task *next) {
    Task *previous = current();
    if (previous && previous->state == TaskState::Running) {
        previous->state = TaskState::Ready;
    }

    next->state = TaskState::Running;
    current_.store(next, std::memory_order_release);

    if (!next->started) {
        next->started = true;
        std::thread(runTask, next).detach();
    }

    next->token.release();

    // A deleted task never gets the token back, so its thread stays parked here. That matches FreeRTOS, where deleting
    // a task doesn't run its destructors
    if (previous) {
        previous->token.acquire();
    }
}

Task *Scheduler::pick() const {
    Task *best = nullptr;
    std::uint32_t best_priority = 0;

    for (Task *task : tasks_) {
        if (task->state != TaskState::Ready && task->state != TaskState::Running) {
            continue;
        }

        const std::uint32_t p = priority(task);
        if (!best || p > best_priority || (p == best_priority && task->turn < best->turn)) {
            best = task;
            best_priority = p;
        }
    }

    return best;
}

void Scheduler::makeReady(Task *task) {
    task->state = TaskState::Ready;
    task->wait = Task::Wait::None;
    task->queue = nullptr;
    task->wakes = false;
    task->turn = next_turn_++;
}

// Returns false if abortDelay ended the wait
bool Scheduler::block(Task::Wait wait, Queue *queue, std::uint32_t timeout) {
    Task *task = current();
    task->aborted = false;
    task->state = TaskState::Blocked;
    task->wait = wait;
    task->queue = queue;
    task->wakes = timeout != kForever;
    task->wake_tick = tick_ + timeout;

    reschedule();

    return !task->aborted;
}

// Before main there is no scheduler to wait on. The real kernel misbehaves here, so say so and carry on
bool Scheduler::canWait(std::uint32_t timeout) {
    if (timeout == 0) {
        return false;
    }

    if (!running_ && !warned_early_wait_) {
        warned_early_wait_ = true;
        std::fprintf(stderr, "fire_sim: a global object waits or delays in its constructor, before PROS has started. "
                             "Move that into initialize().\n");
    }

    return running_;
}

void Scheduler::runTask(Task *task) {
    task->token.acquire();

    // Same handling as task_fn_wrapper in PROS: report, then end only this task
    try {
        task->function(task->parameter);
    } catch (const std::exception &error) {
        std::fprintf(stderr, "fire_sim: task \"%s\" ended with an exception: %s\n", task->name.c_str(), error.what());
    } catch (...) {
        std::fprintf(stderr, "fire_sim: task \"%s\" ended with an unknown exception\n", task->name.c_str());
    }

    get().remove(task);
}

void Scheduler::watch() {
    constexpr auto kPeriod = std::chrono::milliseconds(100);
    std::uint64_t seen = 0;
    double stuck = 0;

    // Counts its own wakeups instead of reading a clock, so a laptop that slept doesn't look like a stuck task
    for (;;) {
        std::this_thread::sleep_for(kPeriod);

        const std::uint64_t progress = progress_.load(std::memory_order_relaxed);
        stuck = progress == seen ? stuck + std::chrono::duration<double>(kPeriod).count() : 0;
        seen = progress;

        const Task *task = current_.load(std::memory_order_acquire);
        if (stuck > settings.watchdog && task && on_stuck) {
            on_stuck(task->name);
        }
    }
}

//================================== Tasks ==================================//

Task *Scheduler::create(void (*function)(void *), void *parameter, std::uint32_t priority, const char *name) {
    Task *task = new Task;
    task->name = std::string(name ? name : "").substr(0, kMaxNameLength);
    task->function = function;
    task->parameter = parameter;
    task->priority = std::min(priority, kMaxPriority);
    task->turn = next_turn_++;
    tasks_.push_back(task);

    if (running_ && task->priority > this->priority(current())) {
        reschedule();
    }

    return task;
}

void Scheduler::remove(Task *task) {
    if (!task) {
        task = current();
    }

    if (!task || task->state == TaskState::Deleted) {
        return;
    }

    task->state = TaskState::Deleted;
    task->wait = Task::Wait::None;
    task->queue = nullptr;
    std::erase(tasks_, task);

    for (Task *other : tasks_) {
        std::erase_if(other->deletion_notices, [&](const DeletionNotice &n) { return n.task == task; });
    }

    const auto notices = std::move(task->deletion_notices);
    task->deletion_notices.clear();

    for (const DeletionNotice &notice : notices) {
        deliver(notice.task, notice.value, notice.action);
    }

    reschedule();
}

void Scheduler::suspend(Task *task) {
    if (!task) {
        task = current();
    }

    if (!task || task->state == TaskState::Deleted) {
        return;
    }

    task->state = TaskState::Suspended;
    task->wait = Task::Wait::None;
    task->queue = nullptr;
    task->wakes = false;

    reschedule();
}

// As in FreeRTOS, a task suspended during a delay doesn't finish that delay once it is resumed
void Scheduler::resume(Task *task) {
    if (!task || task->state != TaskState::Suspended) {
        return;
    }

    makeReady(task);
    reschedule();
}

void Scheduler::setPriority(Task *task, std::uint32_t priority) {
    if (!task) {
        task = current();
    }

    if (task) {
        task->priority = std::min(priority, kMaxPriority);
        reschedule();
    }
}

// A task holding a mutex inherits the priority of whoever waits for it
std::uint32_t Scheduler::priority(const Task *task) const {
    if (!task) {
        task = current();
    }

    if (!task) {
        return 0;
    }

    std::uint32_t highest = task->priority;
    for (const Task *other : tasks_) {
        if (other != task && other->wait == Task::Wait::Receive && other->queue->mutex &&
            other->queue->holder == task) {
            highest = std::max(highest, other->priority);
        }
    }

    return highest;
}

Task *Scheduler::current() const {
    return current_.load(std::memory_order_relaxed);
}

Task *Scheduler::find(const std::string &name) const {
    const auto it = std::find_if(tasks_.begin(), tasks_.end(), [&](const Task *t) { return t->name == name; });

    return it == tasks_.end() ? nullptr : *it;
}

std::uint32_t Scheduler::count() const {
    return static_cast<std::uint32_t>(tasks_.size());
}

//================================== Delays =================================//

void Scheduler::delay(std::uint32_t ticks) {
    if (ticks == 0) {
        if (running_) {
            current()->turn = next_turn_++;
            reschedule();
        }

        return;
    }

    if (canWait(ticks)) {
        block(Task::Wait::Delay, nullptr, ticks);
    }
}

void Scheduler::delayUntil(std::uint32_t *previous, std::uint32_t delta) {
    const std::uint32_t wake = *previous + delta;
    const std::uint32_t left = wake - static_cast<std::uint32_t>(tick_);
    *previous = wake;

    // Already late if the wake time is in the past, allowing for the 32-bit clock wrapping
    if (left > 0 && left <= delta) {
        delay(left);
    }
}

bool Scheduler::abortDelay(Task *task) {
    if (!task || task->state != TaskState::Blocked) {
        return false;
    }

    task->aborted = true;
    makeReady(task);
    reschedule();

    return true;
}

//============================== Notifications ==============================//

bool Scheduler::notify(Task *task, std::uint32_t value, NotifyAction action, std::uint32_t *previous) {
    if (!task || task->state == TaskState::Deleted) {
        return false;
    }

    if (previous) {
        *previous = task->notification;
    }

    const bool accepted = deliver(task, value, action);
    reschedule();

    return accepted;
}

bool Scheduler::deliver(Task *task, std::uint32_t value, NotifyAction action) {
    const bool accepted = action != NotifyAction::NoOverwrite || !task->notified;

    if (action == NotifyAction::Bits) {
        task->notification |= value;
    } else if (action == NotifyAction::Increment) {
        ++task->notification;
    } else if (action != NotifyAction::None && accepted) {
        task->notification = value;
    }

    task->notified = true;
    if (task->wait == Task::Wait::Notification) {
        makeReady(task);
    }

    return accepted;
}

std::uint32_t Scheduler::takeNotification(bool clear, std::uint32_t timeout) {
    Task *task = current();
    if (!task) {
        return 0;
    }

    if (task->notification == 0 && canWait(timeout)) {
        block(Task::Wait::Notification, nullptr, timeout);
    }

    const std::uint32_t value = task->notification;
    if (value != 0) {
        task->notification = clear ? 0 : value - 1;
    }

    task->notified = false;

    return value;
}

bool Scheduler::clearNotification(Task *task) {
    if (!task) {
        task = current();
    }

    if (!task) {
        return false;
    }

    const bool had_notification = task->notified;
    task->notified = false;

    return had_notification;
}

void Scheduler::notifyWhenDeleting(Task *target, Task *listener, std::uint32_t value, NotifyAction action) {
    target = target ? target : current();
    listener = listener ? listener : current();

    if (!target || !listener || target == listener || target->state == TaskState::Deleted) {
        return;
    }

    auto &notices = target->deletion_notices;
    const auto it = std::find_if(notices.begin(), notices.end(), [&](const auto &n) { return n.task == listener; });

    if (it != notices.end()) {
        *it = {listener, value, action};
    } else {
        notices.push_back({listener, value, action});
    }
}

void Scheduler::join(Task *task) {
    if (!task || task == current() || !canWait(kForever)) {
        return;
    }

    notifyWhenDeleting(task, nullptr, 1, NotifyAction::Increment);

    // PROS polls too, because another notification can end the wait early
    while (task->state != TaskState::Deleted) {
        takeNotification(true, 20);
    }
}

//======================= Queues, semaphores and mutexes ====================//

Queue *Scheduler::createQueue(std::size_t length, std::size_t item_size) {
    if (length == 0) {
        return nullptr;
    }

    Queue *queue = new Queue;
    queue->length = length;
    queue->item_size = item_size;
    queue->storage.resize(length * item_size);

    return queue;
}

Queue *Scheduler::createSemaphore(std::uint32_t limit, std::uint32_t initial) {
    if (initial > limit) {
        return nullptr;
    }

    Queue *queue = createQueue(limit, 0);
    if (queue) {
        queue->count = initial;
    }

    return queue;
}

Queue *Scheduler::createMutex() {
    Queue *queue = createSemaphore(1, 1);
    queue->mutex = true;

    return queue;
}

void Scheduler::destroy(Queue *queue) {
    if (!queue) {
        return;
    }

    // Waiting on a deleted queue is undefined in FreeRTOS. Here those tasks wait forever
    for (Task *task : tasks_) {
        if (task->queue == queue) {
            task->wait = Task::Wait::Delay;
            task->queue = nullptr;
            task->wakes = false;
        }
    }

    delete queue;
}

void Scheduler::reset(Queue *queue) {
    queue->count = 0;
    queue->head = 0;
    wakeOne(queue, Task::Wait::Send);
    reschedule();
}

void Scheduler::wakeOne(Queue *queue, Task::Wait wait) {
    Task *best = nullptr;

    for (Task *task : tasks_) {
        if (task->queue != queue || task->wait != wait) {
            continue;
        }

        if (!best || task->priority > best->priority || (task->priority == best->priority && task->turn < best->turn)) {
            best = task;
        }
    }

    if (best) {
        makeReady(best);
    }
}

bool Scheduler::send(Queue *queue, const void *item, std::uint32_t timeout, bool to_front) {
    if (!queue) {
        return false;
    }

    const std::uint64_t start = tick_;

    while (queue->count == queue->length) {
        const std::uint32_t left = remaining(timeout, start, tick_);
        if (!canWait(left)) {
            return false;
        }

        current()->turn = next_turn_++;
        if (!block(Task::Wait::Send, queue, left)) {
            return false;
        }
    }

    if (to_front) {
        queue->head = (queue->head + queue->length - 1) % queue->length;
    }

    const std::size_t slot = to_front ? queue->head : (queue->head + queue->count) % queue->length;
    if (queue->item_size > 0) {
        std::memcpy(&queue->storage[slot * queue->item_size], item, queue->item_size);
    }

    ++queue->count;
    queue->holder = nullptr;

    wakeOne(queue, Task::Wait::Receive);
    reschedule();

    return true;
}

bool Scheduler::receive(Queue *queue, void *item, std::uint32_t timeout, bool peek) {
    if (!queue) {
        return false;
    }

    const std::uint64_t start = tick_;

    while (queue->count == 0) {
        const std::uint32_t left = remaining(timeout, start, tick_);
        if (!canWait(left)) {
            return false;
        }

        current()->turn = next_turn_++;
        if (!block(Task::Wait::Receive, queue, left)) {
            return false;
        }
    }

    if (queue->item_size > 0) {
        std::memcpy(item, &queue->storage[queue->head * queue->item_size], queue->item_size);
    }

    if (peek) {
        wakeOne(queue, Task::Wait::Receive);
    } else {
        queue->head = (queue->head + 1) % queue->length;
        --queue->count;
        queue->holder = queue->mutex ? current() : nullptr;
        wakeOne(queue, Task::Wait::Send);
    }

    reschedule();

    return true;
}

bool Scheduler::takeRecursive(Queue *mutex, std::uint32_t timeout) {
    if (!mutex) {
        return false;
    }

    const bool mine = mutex->count == 0 && mutex->holder == current();
    if (!mine && !receive(mutex, nullptr, timeout)) {
        return false;
    }

    ++mutex->recursion;

    return true;
}

bool Scheduler::giveRecursive(Queue *mutex) {
    if (!mutex || mutex->count != 0 || mutex->holder != current() || mutex->recursion == 0) {
        return false;
    }

    if (--mutex->recursion == 0) {
        send(mutex, nullptr, 0);
    }

    return true;
}

} // namespace fire_sim
