// The task, mutex, semaphore and queue functions of pros/rtos.h and pros/apix.h, on top of the scheduler.
#include "pros/apix.h"

#include "kernel/scheduler.hpp"

using fire_sim::NotifyAction;
using fire_sim::Queue;
using fire_sim::Scheduler;

namespace {
fire_sim::Task *task(void *handle) {
    return static_cast<fire_sim::Task *>(handle);
}

Queue *queue(void *handle) {
    return static_cast<Queue *>(handle);
}

// Every call goes through here, so that it costs time
Scheduler &kernel() {
    Scheduler &scheduler = Scheduler::get();
    scheduler.enter();

    return scheduler;
}
} // namespace

namespace pros::c {
extern "C" {

//================================== Time ===================================//

std::uint32_t millis(void) {
    return static_cast<std::uint32_t>(kernel().tick());
}

std::uint64_t micros(void) {
    return kernel().micros();
}

void delay(const std::uint32_t milliseconds) {
    kernel().delay(milliseconds);
}

void task_delay(const std::uint32_t milliseconds) {
    kernel().delay(milliseconds);
}

void task_delay_until(std::uint32_t *const previous, const std::uint32_t delta) {
    kernel().delayUntil(previous, delta);
}

bool task_abort_delay(task_t handle) {
    return kernel().abortDelay(task(handle));
}

//================================== Tasks ==================================//

task_t task_create(task_fn_t function, void *const parameters, std::uint32_t priority, const std::uint16_t,
                   const char *const name) {
    return kernel().create(function, parameters, priority, name);
}

void task_delete(task_t handle) {
    kernel().remove(task(handle));
}

std::uint32_t task_get_priority(task_t handle) {
    return kernel().priority(task(handle));
}

void task_set_priority(task_t handle, std::uint32_t priority) {
    kernel().setPriority(task(handle), priority);
}

task_state_e_t task_get_state(task_t handle) {
    kernel();

    return handle ? static_cast<task_state_e_t>(task(handle)->state) : E_TASK_STATE_INVALID;
}

void task_suspend(task_t handle) {
    kernel().suspend(task(handle));
}

void task_resume(task_t handle) {
    kernel().resume(task(handle));
}

std::uint32_t task_get_count(void) {
    return kernel().count();
}

char *task_get_name(task_t handle) {
    fire_sim::Task *named = handle ? task(handle) : kernel().current();

    return named ? named->name.data() : nullptr;
}

task_t task_get_by_name(const char *name) {
    return kernel().find(name);
}

task_t task_get_current() {
    return kernel().current();
}

void task_join(task_t handle) {
    kernel().join(task(handle));
}

//============================== Notifications ==============================//

std::uint32_t task_notify(task_t handle) {
    return kernel().notify(task(handle), 0, NotifyAction::Increment, nullptr);
}

std::uint32_t task_notify_ext(task_t handle, std::uint32_t value, notify_action_e_t action, std::uint32_t *previous) {
    return kernel().notify(task(handle), value, static_cast<NotifyAction>(action), previous);
}

std::uint32_t task_notify_take(bool clear_on_exit, std::uint32_t timeout) {
    return kernel().takeNotification(clear_on_exit, timeout);
}

bool task_notify_clear(task_t handle) {
    return kernel().clearNotification(task(handle));
}

void task_notify_when_deleting(task_t target, task_t listener, std::uint32_t value, notify_action_e_t action) {
    kernel().notifyWhenDeleting(task(target), task(listener), value, static_cast<NotifyAction>(action));
}

//================================= Mutexes =================================//

mutex_t mutex_create(void) {
    kernel();

    return Scheduler::createMutex();
}

bool mutex_take(mutex_t mutex, std::uint32_t timeout) {
    return kernel().receive(queue(mutex), nullptr, timeout);
}

bool mutex_give(mutex_t mutex) {
    return kernel().send(queue(mutex), nullptr, 0);
}

mutex_t mutex_recursive_create(void) {
    return mutex_create();
}

bool mutex_recursive_take(mutex_t mutex, std::uint32_t timeout) {
    return kernel().takeRecursive(queue(mutex), timeout);
}

bool mutex_recursive_give(mutex_t mutex) {
    return kernel().giveRecursive(queue(mutex));
}

void mutex_delete(mutex_t mutex) {
    kernel().destroy(queue(mutex));
}

task_t mutex_get_owner(mutex_t mutex) {
    kernel();

    return mutex ? queue(mutex)->holder : nullptr;
}

//============================== Semaphores =================================//

sem_t sem_create(std::uint32_t max_count, std::uint32_t init_count) {
    kernel();

    return Scheduler::createSemaphore(max_count, init_count);
}

sem_t sem_binary_create(void) {
    return sem_create(1, 0);
}

void sem_delete(sem_t sem) {
    kernel().destroy(queue(sem));
}

bool sem_wait(sem_t sem, std::uint32_t timeout) {
    return kernel().receive(queue(sem), nullptr, timeout);
}

bool sem_post(sem_t sem) {
    return kernel().send(queue(sem), nullptr, 0);
}

std::uint32_t sem_get_count(sem_t sem) {
    return queue_get_waiting(sem);
}

//================================= Queues ==================================//

queue_t queue_create(std::uint32_t length, std::uint32_t item_size) {
    kernel();

    return Scheduler::createQueue(length, item_size);
}

bool queue_prepend(queue_t handle, const void *item, std::uint32_t timeout) {
    return kernel().send(queue(handle), item, timeout, true);
}

bool queue_append(queue_t handle, const void *item, std::uint32_t timeout) {
    return kernel().send(queue(handle), item, timeout);
}

bool queue_peek(queue_t handle, void *const buffer, std::uint32_t timeout) {
    return kernel().receive(queue(handle), buffer, timeout, true);
}

bool queue_recv(queue_t handle, void *const buffer, std::uint32_t timeout) {
    return kernel().receive(queue(handle), buffer, timeout);
}

std::uint32_t queue_get_waiting(const queue_t handle) {
    kernel();

    return static_cast<std::uint32_t>(queue(handle)->count);
}

std::uint32_t queue_get_available(const queue_t handle) {
    kernel();

    return static_cast<std::uint32_t>(queue(handle)->length - queue(handle)->count);
}

void queue_delete(queue_t handle) {
    kernel().destroy(queue(handle));
}

void queue_reset(queue_t handle) {
    kernel().reset(queue(handle));
}
}
} // namespace pros::c
