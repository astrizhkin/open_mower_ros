#ifndef EPOLL_EVENT_LOOP_HPP
#define EPOLL_EVENT_LOOP_HPP

#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <iostream>
#include <functional>
#include <vector>
#include <unistd.h>

using std::placeholders::_1;
using Callback = std::function<void(uint32_t)>;

class EpollEventLoop {
public:
    struct EventContext {
        int fd;
        Callback callback;
    };

    using EvtId = EventContext*;

    EpollEventLoop();

    ~EpollEventLoop();

    bool register_event(EvtId* p_evt, int fd, uint32_t events, const Callback& callback);

    bool deregister_event(EvtId evt);

    bool run_until_empty();

    // H3 addition, with the reason at the call sites in the two mains: `run_until_empty()` only
    // notices that its event set is empty when an event fires, so a thread running it cannot be
    // joined after the owner deregisters the events — it stays blocked in epoll_wait. Leaving
    // that thread joinable is what calls std::terminate at scope exit (review C11 carry-in), so
    // the mains join instead, and joining needs a wake-up. `stop()` requests the exit and wakes
    // the blocked epoll_wait; the wake-up fd is registered by run_until_empty() itself and torn
    // down by it, so an owner that never calls stop() behaves exactly as before.
    bool stop();

    void drop_event(EvtId evt);

private:
    bool ensure_wake_event();

    static constexpr size_t kMaxEventsPerIteration = 16;
    int epollfd = -1;
    int wake_fd_ = -1;
    EvtId wake_evt_ = nullptr;
    size_t n_events_ = 0;
    int n_triggered_events_ = 0;
    struct epoll_event triggered_events_[kMaxEventsPerIteration];
};

class EpollEvent {
public:
    bool init(EpollEventLoop* event_loop, const Callback& callback);
    void deinit();

    bool set();

private:
    void on_trigger(uint32_t event_id);

    EpollEventLoop* event_loop_;
    int fd_ = -1;
    EpollEventLoop::EventContext* evt_;
    Callback callback_;
};


#endif // EPOLL_EVENT_LOOP_HPP
