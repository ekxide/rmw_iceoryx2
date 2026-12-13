// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include <gtest/gtest.h>

#include "iox2/node.hpp"
#include "iox2/service_name.hpp"
#include "rmw/event.h"
#include "rmw/rmw.h"
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/events.hpp"
#include "rmw_iceoryx2_cxx_test_msgs/msg/defaults.hpp"
#include "testing/assertions.hpp"
#include "testing/base.hpp"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

namespace
{

using namespace rmw::iox2::testing;
using rmw_iceoryx2_cxx_test_msgs::msg::Defaults;

struct Calls
{
    std::mutex mutex;
    std::condition_variable called;
    size_t calls{0};
    size_t events{0};
};

void count_calls(const void* user_data, size_t number_of_events) {
    auto* calls = static_cast<Calls*>(const_cast<void*>(user_data));
    std::lock_guard<std::mutex> lock{calls->mutex};
    ++calls->calls;
    calls->events += number_of_events;
    calls->called.notify_all();
}

class RmwEventTest : public TestBase
{
protected:
    void SetUp() override {
        initialize();
    }

    void TearDown() override {
        cleanup();
        print_rmw_errors();
    }

    auto create_subscription() -> rmw_subscription_t* {
        auto qos = rmw_qos_profile_default;
        auto options = rmw_get_default_subscription_options();
        return rmw_create_subscription(
            test_node(), test_type_support<Defaults>(), create_test_topic().c_str(), &qos, &options);
    }

    auto create_publisher() -> rmw_publisher_t* {
        auto qos = rmw_qos_profile_default;
        auto options = rmw_get_default_publisher_options();
        return rmw_create_publisher(
            test_node(), test_type_support<Defaults>(), create_test_topic().c_str(), &qos, &options);
    }

    static auto take(rmw_event_t& event) -> rmw_matched_status_t {
        rmw_matched_status_t status{};
        bool taken{false};
        EXPECT_RMW_OK(rmw_take_event(&event, &status, &taken));
        EXPECT_TRUE(taken);
        return status;
    }

    auto is_ready(rmw_event_t& event) -> bool {
        void* events[1] = {&event};
        rmw_events_t rmw_events{1, events};
        auto* wait_set = rmw_create_wait_set(test_context(), 1);
        rmw_time_t no_wait{0, 0};
        auto result = rmw_wait(nullptr, nullptr, nullptr, nullptr, &rmw_events, wait_set, &no_wait);
        EXPECT_TRUE(result == RMW_RET_OK || result == RMW_RET_TIMEOUT);
        EXPECT_RMW_OK(rmw_destroy_wait_set(wait_set));
        return events[0] != nullptr;
    }

    static void wait_for_calls(Calls& calls, size_t number_of_calls) {
        std::unique_lock<std::mutex> lock{calls.mutex};
        calls.called.wait(lock, [&] { return calls.calls >= number_of_calls; });
    }
};

struct EventTypeSupport
{
    const char* name;
    rmw_event_type_t type;
    bool supported;
};

class RmwEventTypeSupportTest : public ::testing::TestWithParam<EventTypeSupport>
{
};

TEST_P(RmwEventTypeSupportTest, reports_whether_the_event_type_is_supported) {
    EXPECT_EQ(rmw_event_type_is_supported(GetParam().type), GetParam().supported);
}

INSTANTIATE_TEST_SUITE_P(
    EveryEventType,
    RmwEventTypeSupportTest,
    ::testing::Values(EventTypeSupport{"publication_matched", RMW_EVENT_PUBLICATION_MATCHED, true},
                      EventTypeSupport{"subscription_matched", RMW_EVENT_SUBSCRIPTION_MATCHED, true},
                      EventTypeSupport{"requested_qos_incompatible", RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE, true},
                      EventTypeSupport{"offered_qos_incompatible", RMW_EVENT_OFFERED_QOS_INCOMPATIBLE, true},
                      EventTypeSupport{"message_lost", RMW_EVENT_MESSAGE_LOST, true},
                      EventTypeSupport{"liveliness_changed", RMW_EVENT_LIVELINESS_CHANGED, false},
                      EventTypeSupport{"liveliness_lost", RMW_EVENT_LIVELINESS_LOST, false},
                      EventTypeSupport{"requested_deadline_missed", RMW_EVENT_REQUESTED_DEADLINE_MISSED, false},
                      EventTypeSupport{"offered_deadline_missed", RMW_EVENT_OFFERED_DEADLINE_MISSED, false},
                      EventTypeSupport{
                          "subscription_incompatible_type", RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE, true},
                      EventTypeSupport{"publisher_incompatible_type", RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE, true},
                      EventTypeSupport{"invalid", RMW_EVENT_INVALID, false}),
    [](const auto& info) { return std::string{info.param.name}; });

TEST_F(RmwEventTest, unsupported_event_types_are_refused) {
    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);

    auto event = rmw_get_zero_initialized_event();
    EXPECT_EQ(rmw_publisher_event_init(&event, publisher, RMW_EVENT_LIVELINESS_LOST), RMW_RET_UNSUPPORTED);

    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, publication_matched_reports_subscriptions_joining_and_leaving) {
    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));

    auto status = take(event);
    EXPECT_EQ(status.total_count, 0U);
    EXPECT_EQ(status.current_count, 0U);

    auto* first = create_subscription();
    auto* second = create_subscription();
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    status = take(event);
    EXPECT_EQ(status.total_count, 2U);
    EXPECT_EQ(status.total_count_change, 2U);
    EXPECT_EQ(status.current_count, 2U);
    EXPECT_EQ(status.current_count_change, 2);

    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), first));
    status = take(event);
    EXPECT_EQ(status.total_count, 2U);
    EXPECT_EQ(status.total_count_change, 0U);
    EXPECT_EQ(status.current_count, 1U);
    EXPECT_EQ(status.current_count_change, -1);

    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), second));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, subscription_matched_reports_publishers_joining_and_leaving) {
    auto* subscription = create_subscription();
    ASSERT_NE(subscription, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_SUBSCRIPTION_MATCHED));

    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto status = take(event);
    EXPECT_EQ(status.total_count, 1U);
    EXPECT_EQ(status.current_count, 1U);
    EXPECT_EQ(status.current_count_change, 1);

    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
    status = take(event);
    EXPECT_EQ(status.total_count, 1U);
    EXPECT_EQ(status.current_count, 0U);
    EXPECT_EQ(status.current_count_change, -1);

    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), subscription));
}

TEST_F(RmwEventTest, a_matched_event_is_ready_until_the_change_is_taken) {
    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));
    (void)take(event);
    EXPECT_FALSE(is_ready(event));

    auto* subscription = create_subscription();
    ASSERT_NE(subscription, nullptr);
    EXPECT_TRUE(is_ready(event));
    EXPECT_TRUE(is_ready(event));

    (void)take(event);
    EXPECT_FALSE(is_ready(event));

    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), subscription));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, concurrent_takes_of_a_matched_event_count_every_subscription_once) {
    constexpr int NUM_THREADS = 4;
    constexpr int NUM_TAKES = 2000;
    constexpr int NUM_SUBSCRIPTIONS = 16;

    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));

    std::atomic<size_t> joined{0};
    auto take_and_count = [&] {
        rmw_matched_status_t status{};
        bool taken{false};
        EXPECT_EQ(rmw_take_event(&event, &status, &taken), RMW_RET_OK);
        joined += status.total_count_change;
    };
    std::vector<std::thread> threads;
    for (int t = 0; t < NUM_THREADS; ++t) {
        threads.emplace_back([&] {
            for (int i = 0; i < NUM_TAKES; ++i) {
                take_and_count();
            }
        });
    }
    std::vector<rmw_subscription_t*> subscriptions;
    for (int i = 0; i < NUM_SUBSCRIPTIONS; ++i) {
        subscriptions.push_back(create_subscription());
        EXPECT_NE(subscriptions.back(), nullptr);
    }
    for (auto& thread : threads) {
        thread.join();
    }
    take_and_count();
    EXPECT_EQ(joined.load(), static_cast<size_t>(NUM_SUBSCRIPTIONS));

    for (auto* subscription : subscriptions) {
        EXPECT_RMW_OK(rmw_destroy_subscription(test_node(), subscription));
    }
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, the_matched_callback_is_called_once_for_every_change) {
    constexpr size_t CHANGES_AFTER_MATCH = 1;
    constexpr size_t CHANGES_AFTER_UNMATCH = 2;

    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));
    Calls calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &calls));

    auto* subscription = create_subscription();
    ASSERT_NE(subscription, nullptr);
    wait_for_calls(calls, CHANGES_AFTER_MATCH);
    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), subscription));
    wait_for_calls(calls, CHANGES_AFTER_UNMATCH);
    {
        std::lock_guard<std::mutex> lock{calls.mutex};
        EXPECT_EQ(calls.calls, CHANGES_AFTER_UNMATCH);
        EXPECT_EQ(calls.events, CHANGES_AFTER_UNMATCH);
    }

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, a_new_matched_callback_is_not_called_with_the_changes_of_the_previous_one) {
    constexpr size_t CHANGES_AFTER_MATCH = 1;

    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));
    Calls previous_calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &previous_calls));
    auto* subscription = create_subscription();
    ASSERT_NE(subscription, nullptr);
    wait_for_calls(previous_calls, CHANGES_AFTER_MATCH);

    Calls new_calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &new_calls));
    {
        std::lock_guard<std::mutex> lock{new_calls.mutex};
        EXPECT_EQ(new_calls.calls, 0U);
    }

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), subscription));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

TEST_F(RmwEventTest, the_matched_callback_reports_the_changes_since_the_last_take) {
    constexpr size_t CALLS_FOR_EARLIER_CHANGES = 1;
    constexpr size_t MATCHED_SUBSCRIPTIONS = 2;

    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));
    auto* first = create_subscription();
    auto* second = create_subscription();
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);

    Calls calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &calls));
    {
        std::lock_guard<std::mutex> lock{calls.mutex};
        EXPECT_EQ(calls.calls, CALLS_FOR_EARLIER_CHANGES);
        EXPECT_EQ(calls.events, MATCHED_SUBSCRIPTIONS);
    }

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), second));
    ASSERT_RMW_OK(rmw_destroy_subscription(test_node(), first));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}


TEST_F(RmwEventTest, a_matched_callback_adds_no_ports_to_the_graph_service) {
    auto* publisher = create_publisher();
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, RMW_EVENT_PUBLICATION_MATCHED));
    auto native_node = iox2::NodeBuilder().create<iox2::ServiceType::Ipc>().value();
    auto graph_service =
        native_node.service_builder(iox2::ServiceName::create(rmw::iox2::names::graph().c_str()).value())
            .event()
            .open();
    ASSERT_TRUE(graph_service.has_value());
    const auto notifiers = graph_service->dynamic_config().number_of_notifiers();
    const auto listeners = graph_service->dynamic_config().number_of_listeners();

    Calls calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &calls));
    EXPECT_EQ(graph_service->dynamic_config().number_of_notifiers(), notifiers);
    EXPECT_EQ(graph_service->dynamic_config().number_of_listeners(), listeners);

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_event_fini(&event));
    ASSERT_RMW_OK(rmw_destroy_publisher(test_node(), publisher));
}

enum class Endpoint : uint8_t { PUBLISHER, SUBSCRIPTION };

template <typename Status>
void expect_a_zero_status(rmw_event_t& event) {
    constexpr int32_t UNTOUCHED = 1;
    const Status zero{};
    Status status{};
    status.total_count = UNTOUCHED;
    status.total_count_change = UNTOUCHED;
    bool taken{false};
    ASSERT_RMW_OK(rmw_take_event(&event, &status, &taken));
    EXPECT_TRUE(taken);
    EXPECT_EQ(status.total_count, zero.total_count);
    EXPECT_EQ(status.total_count_change, zero.total_count_change);
}

struct NewEventType
{
    const char* name;
    rmw_event_type_t type;
    Endpoint endpoint;
    void (*expect_a_zero_status)(rmw_event_t&);
};

class RmwNewEventTypeTest : public RmwEventTest, public ::testing::WithParamInterface<NewEventType>
{
};

TEST_P(RmwNewEventTypeTest, inits_and_takes_a_zero_status_without_listening_to_the_graph) {
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());
    auto* subscription = create_default_subscriber<Defaults>(create_test_topic());
    ASSERT_NE(publisher, nullptr);
    ASSERT_NE(subscription, nullptr);
    auto native_node = iox2::NodeBuilder().create<iox2::ServiceType::Ipc>().value();
    auto graph_service =
        native_node.service_builder(iox2::ServiceName::create(rmw::iox2::names::graph().c_str()).value())
            .event()
            .open();
    ASSERT_TRUE(graph_service.has_value());
    const auto listeners = graph_service->dynamic_config().number_of_listeners();
    auto event = rmw_get_zero_initialized_event();
    switch (GetParam().endpoint) {
    case Endpoint::PUBLISHER:
        ASSERT_RMW_OK(rmw_publisher_event_init(&event, publisher, GetParam().type));
        break;
    case Endpoint::SUBSCRIPTION:
        ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, GetParam().type));
        break;
    }
    EXPECT_EQ(graph_service->dynamic_config().number_of_listeners(), listeners);

    GetParam().expect_a_zero_status(event);
    ASSERT_RMW_OK(rmw_event_fini(&event));
}

INSTANTIATE_TEST_SUITE_P(
    EveryNewEventType,
    RmwNewEventTypeTest,
    ::testing::Values(NewEventType{"requested_qos_incompatible",
                                   RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE,
                                   Endpoint::SUBSCRIPTION,
                                   expect_a_zero_status<rmw_requested_qos_incompatible_event_status_t>},
                      NewEventType{"offered_qos_incompatible",
                                   RMW_EVENT_OFFERED_QOS_INCOMPATIBLE,
                                   Endpoint::PUBLISHER,
                                   expect_a_zero_status<rmw_offered_qos_incompatible_event_status_t>},
                      NewEventType{"message_lost",
                                   RMW_EVENT_MESSAGE_LOST,
                                   Endpoint::SUBSCRIPTION,
                                   expect_a_zero_status<rmw_message_lost_status_t>},
                      NewEventType{"subscription_incompatible_type",
                                   RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE,
                                   Endpoint::SUBSCRIPTION,
                                   expect_a_zero_status<rmw_incompatible_type_status_t>},
                      NewEventType{"publisher_incompatible_type",
                                   RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE,
                                   Endpoint::PUBLISHER,
                                   expect_a_zero_status<rmw_incompatible_type_status_t>}),
    [](const auto& info) { return std::string{info.param.name}; });

class RmwMessageLostTest : public RmwEventTest
{
protected:
    static constexpr size_t DEPTH = 1;
    static constexpr size_t ONE_SAMPLE = 1;
    static constexpr size_t OVERWRITTEN = 3;
    static constexpr size_t NOTHING_LOST = 0;

    static auto qos() -> rmw_qos_profile_t {
        auto profile = rmw_qos_profile_default;
        profile.depth = DEPTH;
        return profile;
    }

    static void publish(rmw_publisher_t* publisher, size_t samples) {
        const Defaults message{};
        for (size_t i = 0; i < samples; ++i) {
            EXPECT_RMW_OK(rmw_publish(publisher, &message, nullptr));
        }
    }

    static auto take_samples(rmw_subscription_t* subscription) -> size_t {
        Defaults message{};
        size_t samples{0};
        while (true) {
            bool taken{false};
            EXPECT_RMW_OK(rmw_take(subscription, &message, &taken, nullptr));
            if (!taken) {
                return samples;
            }
            ++samples;
        }
    }

    static auto take_lost(rmw_event_t& event) -> rmw_message_lost_status_t {
        rmw_message_lost_status_t status{};
        bool taken{false};
        EXPECT_RMW_OK(rmw_take_event(&event, &status, &taken));
        EXPECT_TRUE(taken);
        return status;
    }
};

TEST_F(RmwMessageLostTest, counts_the_samples_overwritten_before_they_were_taken) {
    constexpr size_t ONE_CALL = 1;
    constexpr size_t NO_CHANGE = 0;

    auto* subscription = create_subscriber<Defaults>(create_test_topic(), qos());
    auto* publisher = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    ASSERT_NE(subscription, nullptr);
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_MESSAGE_LOST));
    Calls calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &calls));

    publish(publisher, ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    EXPECT_FALSE(is_ready(event));

    publish(publisher, OVERWRITTEN + ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    EXPECT_TRUE(is_ready(event));
    {
        std::lock_guard<std::mutex> lock{calls.mutex};
        EXPECT_EQ(calls.calls, ONE_CALL);
        EXPECT_EQ(calls.events, OVERWRITTEN);
    }
    auto status = take_lost(event);
    EXPECT_EQ(status.total_count, OVERWRITTEN);
    EXPECT_EQ(status.total_count_change, OVERWRITTEN);
    EXPECT_FALSE(is_ready(event));
    status = take_lost(event);
    EXPECT_EQ(status.total_count, OVERWRITTEN);
    EXPECT_EQ(status.total_count_change, NO_CHANGE);

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_event_fini(&event));
}

TEST_F(RmwMessageLostTest, a_new_callback_reports_the_samples_lost_since_the_last_take) {
    auto* subscription = create_subscriber<Defaults>(create_test_topic(), qos());
    auto* publisher = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    ASSERT_NE(subscription, nullptr);
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_MESSAGE_LOST));
    Calls replaced;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &replaced));
    publish(publisher, ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    publish(publisher, OVERWRITTEN + ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    publish(publisher, OVERWRITTEN + ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    (void)take_lost(event);
    publish(publisher, OVERWRITTEN + ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);

    Calls calls;
    ASSERT_RMW_OK(rmw_event_set_callback(&event, count_calls, &calls));
    {
        std::lock_guard<std::mutex> lock{calls.mutex};
        EXPECT_EQ(calls.events, OVERWRITTEN);
    }

    ASSERT_RMW_OK(rmw_event_set_callback(&event, nullptr, nullptr));
    ASSERT_RMW_OK(rmw_event_fini(&event));
}

TEST_F(RmwMessageLostTest, counts_the_samples_overwritten_before_a_loan_was_taken) {
    auto* subscription = create_subscriber<Defaults>(create_test_topic(), qos());
    auto* publisher = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    ASSERT_NE(subscription, nullptr);
    ASSERT_NE(publisher, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_MESSAGE_LOST));

    for (const size_t samples : {ONE_SAMPLE, OVERWRITTEN + ONE_SAMPLE}) {
        publish(publisher, samples);
        void* loan = nullptr;
        bool taken{false};
        ASSERT_RMW_OK(rmw_take_loaned_message(subscription, &loan, &taken, nullptr));
        ASSERT_TRUE(taken);
        ASSERT_RMW_OK(rmw_return_loaned_message_from_subscription(subscription, loan));
    }
    EXPECT_EQ(take_lost(event).total_count, OVERWRITTEN);

    ASSERT_RMW_OK(rmw_event_fini(&event));
}

TEST_F(RmwMessageLostTest, samples_lost_before_the_event_was_created_are_not_counted) {
    auto* subscription = create_subscriber<Defaults>(create_test_topic(), qos());
    auto* publisher = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    ASSERT_NE(subscription, nullptr);
    ASSERT_NE(publisher, nullptr);
    publish(publisher, ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    publish(publisher, OVERWRITTEN + ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);

    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_MESSAGE_LOST));
    publish(publisher, ONE_SAMPLE);
    EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    EXPECT_FALSE(is_ready(event));
    EXPECT_EQ(take_lost(event).total_count, NOTHING_LOST);

    ASSERT_RMW_OK(rmw_event_fini(&event));
}

TEST_F(RmwMessageLostTest, two_publishers_lose_nothing) {
    constexpr size_t BEFORE_THE_SUBSCRIPTION = 3;

    auto* first = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    auto* second = TestBase::create_publisher<Defaults>(create_test_topic(), qos());
    ASSERT_NE(first, nullptr);
    ASSERT_NE(second, nullptr);
    publish(second, BEFORE_THE_SUBSCRIPTION);
    auto* subscription = create_subscriber<Defaults>(create_test_topic(), qos());
    ASSERT_NE(subscription, nullptr);
    auto event = rmw_get_zero_initialized_event();
    ASSERT_RMW_OK(rmw_subscription_event_init(&event, subscription, RMW_EVENT_MESSAGE_LOST));

    for (auto* publisher : {first, second, first}) {
        publish(publisher, ONE_SAMPLE);
        EXPECT_EQ(take_samples(subscription), ONE_SAMPLE);
    }
    EXPECT_EQ(take_lost(event).total_count, NOTHING_LOST);

    ASSERT_RMW_OK(rmw_event_fini(&event));
}

TEST_F(RmwMessageLostTest, forgets_the_publishers_that_are_no_longer_matched) {
    constexpr uint8_t GONE = 1;
    constexpr uint8_t REPLACEMENT = 2;
    constexpr uint64_t FIRST_SAMPLE = 1;
    constexpr uint64_t AFTER_A_GAP = FIRST_SAMPLE + OVERWRITTEN + ONE_SAMPLE;

    const rmw::iox2::Events::Gid gone{GONE};
    const rmw::iox2::Events::Gid replacement{REPLACEMENT};
    std::set<rmw::iox2::Events::Gid> matched{gone};
    auto& context = *test_context()->impl;
    rmw::iox2::Events events{context.iox2(), context.graph_change_handler(), [&matched] { return matched; }};

    events.count_lost(gone, FIRST_SAMPLE);
    matched = {replacement};
    events.count_lost(replacement, AFTER_A_GAP);
    events.count_lost(gone, AFTER_A_GAP);
    EXPECT_FALSE(events.is_ready(RMW_EVENT_MESSAGE_LOST));
}

} // namespace
