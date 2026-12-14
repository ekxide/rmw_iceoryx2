// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include <gtest/gtest.h>

#include "rcutils/error_handling.h"
#include "rmw/rmw.h"
#include "rmw_iceoryx2_cxx_test_msgs/msg/defaults.h"
#include "rmw_iceoryx2_cxx_test_msgs/msg/defaults.hpp"
#include "rmw_iceoryx2_cxx_test_msgs/msg/strings.h"
#include "testing/assertions.hpp"
#include "testing/base.hpp"

#include <cstdlib>

namespace
{
using namespace rmw::iox2::testing;
using rmw_iceoryx2_cxx_test_msgs::msg::Defaults;

class RmwPublisherTest : public TestBase
{
protected:
    void SetUp() override {
        initialize();
    }

    void TearDown() override {
        cleanup();
        print_rmw_errors();
    }
};

// ---------------------------------------------------------------------------
// Creation
// ---------------------------------------------------------------------------


TEST_F(RmwPublisherTest, create_and_destroy) {
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());

    RMW_ASSERT_NE(publisher, nullptr);
    RMW_ASSERT_NE(publisher->implementation_identifier, nullptr);
    RMW_ASSERT_NE(publisher->data, nullptr);
    ASSERT_STREQ(publisher->topic_name, create_test_topic().c_str());
    RMW_ASSERT_TRUE(publisher->can_loan_messages);
}

TEST_F(RmwPublisherTest, create_with_c_type_support_leaves_no_error_behind) {
    const auto* self_contained = ROSIDL_GET_MSG_TYPE_SUPPORT(rmw_iceoryx2_cxx_test_msgs, msg, Defaults);
    const auto* not_self_contained = ROSIDL_GET_MSG_TYPE_SUPPORT(rmw_iceoryx2_cxx_test_msgs, msg, Strings);

    ASSERT_NE(create_publisher(self_contained, create_test_topic("/Defaults")), nullptr);
    EXPECT_FALSE(rcutils_error_is_set()) << rcutils_get_error_string().str;

    ASSERT_NE(create_publisher(not_self_contained, create_test_topic("/Strings")), nullptr);
    EXPECT_FALSE(rcutils_error_is_set()) << rcutils_get_error_string().str;
}

// ---------------------------------------------------------------------------
// get_actual_qos
// ---------------------------------------------------------------------------

TEST_F(RmwPublisherTest, borrow_and_return) {
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());
    void* loaned_message = nullptr;

    EXPECT_RMW_OK(rmw_borrow_loaned_message(publisher, test_type_support<Defaults>(), &loaned_message));
    EXPECT_RMW_OK(rmw_return_loaned_message_from_publisher(publisher, loaned_message));
}

TEST_F(RmwPublisherTest, properly_reports_reliability_best_effort) {
    auto profile = rmw_qos_profile_default;
    profile.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
}

TEST_F(RmwPublisherTest, properly_reports_durability_transient_local) {
    auto profile = rmw_qos_profile_default;
    profile.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.durability, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
}

TEST_F(RmwPublisherTest, properly_reports_history_depth) {
    auto profile = rmw_qos_profile_default;
    profile.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    profile.depth = 42;

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
    EXPECT_EQ(actual.depth, 42U);
}

TEST_F(RmwPublisherTest, properly_reports_deadline) {
    auto profile = rmw_qos_profile_default;
    profile.deadline = {5U, 250000000U};

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.deadline.sec, 5U);
    EXPECT_EQ(actual.deadline.nsec, 250000000U);
}

TEST_F(RmwPublisherTest, properly_reports_lifespan) {
    auto profile = rmw_qos_profile_default;
    profile.lifespan = {2U, 0U};

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.lifespan.sec, 2U);
    EXPECT_EQ(actual.lifespan.nsec, 0U);
}

TEST_F(RmwPublisherTest, properly_reports_liveliness_manual_by_topic) {
    auto profile = rmw_qos_profile_default;
    profile.liveliness = RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC;
    profile.liveliness_lease_duration = {1U, 0U};

    auto* pub = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(pub, nullptr);

    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(pub, &actual));
    EXPECT_EQ(actual.liveliness, RMW_QOS_POLICY_LIVELINESS_MANUAL_BY_TOPIC);
    EXPECT_EQ(actual.liveliness_lease_duration.sec, 1U);
    EXPECT_EQ(actual.liveliness_lease_duration.nsec, 0U);
}

TEST_F(RmwPublisherTest, reports_keep_all_history) {
    auto profile = rmw_qos_profile_default;
    profile.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;

    auto* endpoint = create_publisher<Defaults>(create_test_topic(), profile);
    ASSERT_NE(endpoint, nullptr);
    rmw_qos_profile_t actual = {};
    ASSERT_RMW_OK(rmw_publisher_get_actual_qos(endpoint, &actual));
    EXPECT_EQ(actual.history, RMW_QOS_POLICY_HISTORY_KEEP_ALL);
}

TEST_F(RmwPublisherTest, counts_matched_subscriptions) {
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());
    create_default_subscriber<Defaults>(create_test_topic());
    create_default_subscriber<Defaults>(create_test_topic());

    size_t count{0};
    ASSERT_RMW_OK(rmw_publisher_count_matched_subscriptions(publisher, &count));
    ASSERT_EQ(count, 2u);
}

TEST_F(RmwPublisherTest, wait_for_all_acked_returns_ok) {
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());

    EXPECT_RMW_OK(rmw_publisher_wait_for_all_acked(publisher, {0, 0}));
}

TEST_F(RmwPublisherTest, assert_liveliness_returns_ok_after_checking_its_argument) {
    constexpr const char* OTHER_IMPLEMENTATION = "rmw_other";
    auto* publisher = create_default_publisher<Defaults>(create_test_topic());
    auto other_publisher = *publisher;
    other_publisher.implementation_identifier = OTHER_IMPLEMENTATION;

    EXPECT_RMW_OK(rmw_publisher_assert_liveliness(publisher));
    EXPECT_RMW_ERR(RMW_RET_INVALID_ARGUMENT, rmw_publisher_assert_liveliness(nullptr));
    EXPECT_RMW_ERR(RMW_RET_INCORRECT_RMW_IMPLEMENTATION, rmw_publisher_assert_liveliness(&other_publisher));
}

// ---------------------------------------------------------------------------
// Environment configuration
// ---------------------------------------------------------------------------

class RmwPublisherEnvironmentConfigurationTest : public TestBase
{
protected:
    void SetUp() override {
        unset_environment("RMW_IOX2_QOS_MATCHING");
        unset_environment("RMW_IOX2_MAX_PUBLISHERS_PER_TOPIC");
        unset_environment("RMW_IOX2_MAX_SUBSCRIBERS_PER_TOPIC");
        unset_environment("RMW_IOX2_MAX_NODES_PER_SERVICE");
    }

    void TearDown() override {
        if (m_initialized) {
            cleanup();
        }
        restore_environment();
        print_rmw_errors();
    }

    void initialize_with_env() {
        initialize();
        m_initialized = true;
    }

private:
    bool m_initialized{false};
};

TEST_F(RmwPublisherEnvironmentConfigurationTest, caps_publishers_at_configured_max) {
    setenv("RMW_IOX2_MAX_PUBLISHERS_PER_TOPIC", "2", 1);
    initialize_with_env();

    auto topic = create_test_topic();
    EXPECT_NE(create_default_publisher<Defaults>(topic), nullptr);
    EXPECT_NE(create_default_publisher<Defaults>(topic), nullptr);
    EXPECT_EQ(create_default_publisher<Defaults>(topic), nullptr);
}

} // namespace
