// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include <gtest/gtest.h>

#include "iox2/bb/optional.hpp"
#include "rmw_iceoryx2_cxx/impl/common/create.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/callback_thread.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/guard_condition.hpp"

#include <condition_variable>
#include <csignal>
#include <fstream>
#include <memory>
#include <mutex>
#include <semaphore.h>
#include <string>
#include <sys/syscall.h>
#include <unistd.h>

namespace
{

constexpr int SUCCESS = 0;
constexpr int INTERRUPTING_SIGNAL = SIGTERM;
constexpr int NOT_SHARED_WITH_OTHER_PROCESSES = 0;
constexpr unsigned int NOT_HANDLED = 0;
#ifdef SYS_epoll_wait
constexpr long WAIT_SET_SYSTEM_CALL = SYS_epoll_wait;
#else
constexpr long WAIT_SET_SYSTEM_CALL = SYS_epoll_pwait;
#endif

sem_t signal_handled;

auto waits_in_the_wait_set(pid_t thread_id) -> bool {
    std::ifstream file{"/proc/self/task/" + std::to_string(thread_id) + "/syscall"};
    long system_call{};
    return file >> system_call && system_call == WAIT_SET_SYSTEM_CALL;
}

TEST(CallbackThreadTest, creating_a_callback_thread_succeeds) {
    ::iox2::bb::Optional<rmw::iox2::Iceoryx2> iox2;
    ASSERT_TRUE(
        rmw::iox2::create_in_place(iox2, "CallbackThreadTest", rmw::iox2::Iceoryx2::Config::global_config().to_owned())
            .has_value());
    ASSERT_TRUE(rmw::iox2::create_shared<rmw::iox2::CallbackThread>(iox2.value().local()).has_value());
}

TEST(CallbackThreadTest, calls_callbacks_after_a_signal_interrupted_its_wait) {
    ::iox2::bb::Optional<rmw::iox2::Iceoryx2> iox2;
    ASSERT_TRUE(rmw::iox2::create_in_place(
                    iox2, "CallbackThreadSignalTest", rmw::iox2::Iceoryx2::Config::global_config().to_owned())
                    .has_value());
    auto thread = rmw::iox2::create_shared<rmw::iox2::CallbackThread>(iox2.value().local());
    ASSERT_TRUE(thread.has_value());
    ::iox2::bb::Optional<rmw::iox2::UserGuardCondition> guard_condition;
    ASSERT_TRUE(rmw::iox2::create_in_place(guard_condition).has_value());

    std::mutex mutex;
    std::condition_variable called;
    ::iox2::bb::Optional<pid_t> callback_thread_id;
    auto registration = thread.value()->add(guard_condition->file_descriptor(), [&] {
        (void)guard_condition->drain();
        std::lock_guard<std::mutex> lock{mutex};
        callback_thread_id.emplace(gettid());
        called.notify_all();
    });
    ASSERT_TRUE(registration.has_value());
    auto wake_up_and_wait_for_the_call = [&] {
        std::unique_lock<std::mutex> lock{mutex};
        callback_thread_id.reset();
        ASSERT_TRUE(guard_condition->trigger().has_value());
        called.wait(lock, [&] { return callback_thread_id.has_value(); });
    };

    ASSERT_EQ(sem_init(&signal_handled, NOT_SHARED_WITH_OTHER_PROCESSES, NOT_HANDLED), SUCCESS);
    struct sigaction action{};
    action.sa_handler = [](int) { (void)sem_post(&signal_handled); };
    struct sigaction previous_action{};
    ASSERT_EQ(sigaction(INTERRUPTING_SIGNAL, &action, &previous_action), SUCCESS);

    wake_up_and_wait_for_the_call();
    while (!waits_in_the_wait_set(callback_thread_id.value())) {
    }
    ASSERT_EQ(tgkill(getpid(), callback_thread_id.value(), INTERRUPTING_SIGNAL), SUCCESS);
    ASSERT_EQ(sem_wait(&signal_handled), SUCCESS);
    wake_up_and_wait_for_the_call();

    ASSERT_EQ(sigaction(INTERRUPTING_SIGNAL, &previous_action, nullptr), SUCCESS);
    ASSERT_EQ(sem_destroy(&signal_handled), SUCCESS);
}

} // namespace
