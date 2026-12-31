// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include <gtest/gtest.h>
#include <gtest/internal/gtest-internal.h>

#include "assertions.hpp"
#include "iox2/log.hpp"
#include "rcutils/allocator.h"
#include "rcutils/strdup.h"
#include "rmw/rmw.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"

#include <algorithm>
#include <cstdlib>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace rmw::iox2::testing
{

constexpr const char* TEST_ENCLAVE = "/";

class TestBase : public ::testing::Test
{
protected:
    static void SetUpTestSuite() {
        ::iox2::set_log_level(::iox2::LogLevel::Info);
    }

    TestBase() {
        m_allocator = rcutils_get_default_allocator();
        m_unique_id = ::testing::UnitTest::GetInstance()->current_test_case()->total_test_count();

        m_test_topic = "/TestTopic" + std::to_string(m_unique_id);
    }

    rcutils_allocator_t& test_allocator() {
        return m_allocator;
    }

    uint32_t test_id() {
        return m_unique_id;
    }

    rmw_context_t* test_context() {
        return &m_test_context;
    }

    rmw_node_t* test_node() {
        return m_test_node;
    }

    template <typename MessageT>
    const rosidl_message_type_support_t* test_type_support() {
        return rosidl_typesupport_cpp::get_message_type_support_handle<MessageT>();
    }

    template <typename ServiceT>
    const rosidl_service_type_support_t* test_service_type_support() {
        return rosidl_typesupport_cpp::get_service_type_support_handle<ServiceT>();
    }

    void initialize() {
        initialize_test_context();
        initialize_test_node();
    }

    void initialize_init_options(rmw_init_options_t& options,
                                 rcutils_allocator_t allocator = rcutils_get_default_allocator()) {
        ASSERT_RMW_OK(rmw_init_options_init(&options, allocator));
        options.enclave = rcutils_strdup(TEST_ENCLAVE, allocator);
        ASSERT_NE(options.enclave, nullptr);
    }

    void initialize_test_context() {
        m_init_options = rmw_get_zero_initialized_init_options();
        initialize_init_options(m_init_options);
        m_init_options.instance_id = test_id();
        m_test_context = rmw_get_zero_initialized_context();
        ASSERT_RMW_OK(rmw_init(&m_init_options, &m_test_context));
    }

    void initialize_test_node() {
        m_test_node = rmw_create_node(&m_test_context, ("TestNode" + std::to_string(m_unique_id)).c_str(), "/RmwTest");
        m_nodes.push_back(m_test_node);
    }

    std::string create_test_topic(const std::string& name = "") {
        return "/TestId_" + std::to_string(test_id()) + name;
    }

    rmw_node_t* create_default_node(const std::string& node_name) {
        auto node = rmw_create_node(&m_test_context, node_name.c_str(), "/RmwTest");
        m_nodes.push_back(node);
        return node;
    }

    template <typename MessageType>
    rmw_publisher_t* create_default_publisher(const std::string& topic_name) {
        return create_publisher<MessageType>(topic_name, rmw_qos_profile_default);
    }

    template <typename MessageType>
    rmw_subscription_t* create_default_subscriber(const std::string& topic_name) {
        return create_subscriber<MessageType>(topic_name, rmw_qos_profile_default);
    }

    template <typename MessageType>
    rmw_publisher_t* create_publisher(const std::string& topic_name, const rmw_qos_profile_t& qos) {
        return create_publisher(test_type_support<MessageType>(), topic_name, qos);
    }

    rmw_publisher_t* create_publisher(const rosidl_message_type_support_t* type_support,
                                      const std::string& topic_name,
                                      const rmw_qos_profile_t& qos = rmw_qos_profile_default) {
        auto pub = rmw_create_publisher(test_node(), type_support, topic_name.c_str(), &qos, &m_publisher_options);
        if (pub != nullptr) {
            m_publishers.push_back(pub);
        }
        return pub;
    }

    template <typename MessageType>
    rmw_subscription_t* create_subscriber(const std::string& topic_name, const rmw_qos_profile_t& qos) {
        return create_subscriber(test_type_support<MessageType>(), topic_name, qos);
    }

    rmw_subscription_t* create_subscriber(const rosidl_message_type_support_t* type_support,
                                          const std::string& topic_name,
                                          const rmw_qos_profile_t& qos = rmw_qos_profile_default) {
        auto sub = rmw_create_subscription(test_node(), type_support, topic_name.c_str(), &qos, &m_subscriber_options);
        if (sub != nullptr) {
            m_subscribers.push_back(sub);
        }
        return sub;
    }

    template <typename ServiceType>
    rmw_service_t* create_service(const std::string& service_name,
                                  const rmw_qos_profile_t& qos = rmw_qos_profile_services_default) {
        auto service =
            rmw_create_service(test_node(), test_service_type_support<ServiceType>(), service_name.c_str(), &qos);
        if (service != nullptr) {
            m_services.push_back(service);
        }
        return service;
    }

    template <typename ServiceType>
    rmw_client_t* create_client(const std::string& service_name,
                                const rmw_qos_profile_t& qos = rmw_qos_profile_services_default) {
        auto client =
            rmw_create_client(test_node(), test_service_type_support<ServiceType>(), service_name.c_str(), &qos);
        if (client != nullptr) {
            m_clients.push_back(client);
        }
        return client;
    }

    void destroy_service(rmw_service_t* service) {
        m_services.erase(std::find(m_services.begin(), m_services.end(), service));
        EXPECT_RMW_OK(rmw_destroy_service(test_node(), service));
    }

    void destroy_client(rmw_client_t* client) {
        m_clients.erase(std::find(m_clients.begin(), m_clients.end(), client));
        EXPECT_RMW_OK(rmw_destroy_client(test_node(), client));
    }

    void cleanup_endpoints() {
        for (auto pub : m_publishers) {
            EXPECT_RMW_OK(rmw_destroy_publisher(test_node(), pub));
        }
        m_publishers.clear();
        for (auto sub : m_subscribers) {
            EXPECT_RMW_OK(rmw_destroy_subscription(test_node(), sub));
        }
        m_subscribers.clear();
        for (auto service : m_services) {
            EXPECT_RMW_OK(rmw_destroy_service(test_node(), service));
        }
        m_services.clear();
        for (auto client : m_clients) {
            EXPECT_RMW_OK(rmw_destroy_client(test_node(), client));
        }
        m_clients.clear();
    }

    void cleanup_test_context() {
        EXPECT_RMW_OK(rmw_shutdown(&m_test_context));
        EXPECT_RMW_OK(rmw_context_fini(&m_test_context));
        EXPECT_RMW_OK(rmw_init_options_fini(&m_init_options));
    }

    void cleanup_nodes() {
        for (auto* node : m_nodes) {
            EXPECT_RMW_OK(rmw_destroy_node(node));
        }
        m_nodes.clear();
        m_test_node = nullptr;
    }

    void cleanup() {
        // Endpoints first so their parent nodes aren't destroyed out from
        // under them; nodes next; context last.
        cleanup_endpoints();
        cleanup_nodes();
        cleanup_test_context();
    }

    void print_rmw_errors() {
        if (rcutils_error_is_set()) {
            std::cerr << rcutils_get_error_string().str << '\n';
            rcutils_reset_error();
        }
    }

    /// Snapshot the current value of `name` and unset it for the test.
    /// Restored via `restore_environment()`, typically from TearDown.
    void unset_environment(const char* name) {
        const char* current = std::getenv(name);
        m_env_snapshots.emplace_back(
            name, current == nullptr ? std::optional<std::string>{} : std::optional<std::string>{current});
        unsetenv(name);
    }

    /// Restore every env var snapshotted by `unset_environment`.
    void restore_environment() {
        for (const auto& [name, value] : m_env_snapshots) {
            if (value.has_value()) {
                setenv(name.c_str(), value->c_str(), 1);
            } else {
                unsetenv(name.c_str());
            }
        }
        m_env_snapshots.clear();
    }

private:
    rcutils_allocator_t m_allocator;
    rmw_init_options_t m_init_options;
    rmw_context_t m_test_context;
    rmw_node_t* m_test_node;
    std::string m_test_topic;
    std::vector<rmw_node_t*> m_nodes;
    std::vector<std::pair<std::string, std::optional<std::string>>> m_env_snapshots;
    const rmw_publisher_options_t m_publisher_options{rmw_get_default_publisher_options()};
    std::vector<rmw_publisher_t*> m_publishers;
    const rmw_subscription_options_t m_subscriber_options{rmw_get_default_subscription_options()};
    std::vector<rmw_subscription_t*> m_subscribers;
    std::vector<rmw_service_t*> m_services;
    std::vector<rmw_client_t*> m_clients;

private:
    uint32_t m_unique_id{0}; // avoid collisions between test cases
};

namespace names
{
std::string test_handle(uint32_t test_id);
}

} // namespace rmw::iox2::testing
