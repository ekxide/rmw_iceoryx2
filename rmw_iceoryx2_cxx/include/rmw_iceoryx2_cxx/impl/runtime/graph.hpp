// Copyright (c) 2026 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_RUNTIME_GRAPH_HPP_
#define RMW_IOX2_RUNTIME_GRAPH_HPP_

#include "iox2/bb/expected.hpp"
#include "iox2/unique_port_id.hpp"
#include "rmw/visibility_control.h"
#include "rmw_iceoryx2_cxx/impl/common/error.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/qos.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/node.hpp"
#include "rosidl_runtime_c/type_hash.h"

#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <tuple>
#include <vector>

namespace rmw::iox2
{

/// Name and namespace reported for an endpoint whose node is not a ROS node in the graph
constexpr const char* UNKNOWN_NODE_NAME = "_NODE_NAME_UNKNOWN_";
constexpr const char* UNKNOWN_NODE_NAMESPACE = "_NODE_NAMESPACE_UNKNOWN_";

class Graph;

template <>
struct Error<Graph>
{
    using Type = GraphError;
};

/// @brief A discovered node's name, namespace and enclave.
struct NodeName
{
    std::string node_name;
    std::string node_namespace;
    std::string enclave{"/"};

    auto operator<(const NodeName& other) const -> bool {
        return std::tie(node_namespace, node_name) < std::tie(other.node_namespace, other.node_name);
    }
};

/// @brief A discovered topic and its type.
struct TopicInfo
{
    std::string name;
    std::string type;

    auto operator<(const TopicInfo& other) const -> bool {
        return std::tie(name, type) < std::tie(other.name, other.type);
    }
};

/// @brief A discovered endpoint (publisher or subscriber) on a topic.
struct EndpointInfo
{
    std::string node_name;
    std::string node_namespace;
    std::string topic_type;
    rosidl_type_hash_t type_hash;
    Qos qos;
    // The endpoint's iceoryx2 unique port id, used as the rmw gid. Its length
    // matches rmw's `RMW_GID_STORAGE_SIZE` (both 16).
    std::array<uint8_t, ::iox2::UNIQUE_PORT_ID_LENGTH> gid;
};

/// @brief A discovered endpoint (server or client) of a service.
struct ServiceEndpointInfo
{
    std::string node_name;
    std::string node_namespace;
    std::string service_type;
    std::array<uint8_t, ::iox2::UNIQUE_PORT_ID_LENGTH> gid;
};

/// @brief Read-only view over the iceoryx2 communication graph.
/// @details Provides discovery of nodes, topics, endpoints and their types and
///          QoS by introspecting the iceoryx2 service registry.
///
/// It owns no iceoryx2 entity lifetime, so it is a lightweight reference wrapper
/// rather than a `CreationLock`/`create()`-constructed type.
class RMW_PUBLIC Graph
{
public:
    using ErrorType = Error<Graph>::Type;

public:
    /// @brief Construct a graph view bound to a node's iceoryx2 instance.
    /// @param[in] node The node whose iceoryx2 instance is used for lookups.
    explicit Graph(Node& node);

    /// @brief List all discoverable nodes in the graph.
    /// @return The name, namespace and enclave of each node, ordered, or an error if the registry cannot be read.
    auto node_names() -> ::iox2::bb::Expected<std::vector<NodeName>, ErrorType>;

    /// @brief Check whether a node is in the graph.
    /// @param[in] node_name The node's name.
    /// @param[in] node_namespace The node's namespace.
    /// @return True if the node exists, or an error if the registry cannot be read.
    auto has_node(const std::string& node_name, const std::string& node_namespace)
        -> ::iox2::bb::Expected<bool, ErrorType>;

    /// @brief List all discoverable topics and their types.
    /// @return The name and type of each topic, deduplicated and ordered, or an
    ///         error if the iceoryx2 registry cannot be read.
    auto topic_names_and_types() -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief Count the publishers currently connected to a topic.
    /// @param[in] topic The ROS topic name.
    /// @return The number of publishers, `0` if no service exists for the topic,
    ///         or an error if an existing service cannot be opened.
    auto count_publishers(const std::string& topic) -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// @brief Count the subscribers currently connected to a topic.
    /// @param[in] topic The ROS topic name.
    /// @return The number of subscribers, `0` if no service exists for the topic,
    ///         or an error if an existing service cannot be opened.
    auto count_subscribers(const std::string& topic) -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// @brief Describe the publishers currently connected to a topic.
    /// @param[in] topic The ROS topic name.
    /// @return One `EndpointInfo` per publisher (empty if no service exists for
    ///         the topic), or an error if an existing service cannot be opened.
    auto publishers_info(const std::string& topic) -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType>;

    /// @brief Describe the subscribers currently connected to a topic.
    /// @param[in] topic The ROS topic name.
    /// @return One `EndpointInfo` per subscriber (empty if no service exists for
    ///         the topic), or an error if an existing service cannot be opened.
    auto subscriptions_info(const std::string& topic) -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType>;

    /// @brief List the topics a given node publishes to, with their types.
    /// @param[in] node_name The node's name.
    /// @param[in] node_namespace The node's namespace.
    /// @return The name and type of each topic the node has a publisher on,
    ///         deduplicated and ordered, `NODE_NOT_FOUND` if the node is not in
    ///         the graph, or an error if the registry cannot be read.
    auto publishers_by_node(const std::string& node_name, const std::string& node_namespace)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief List the topics a given node subscribes to, with their types.
    /// @param[in] node_name The node's name.
    /// @param[in] node_namespace The node's namespace.
    /// @return The name and type of each topic the node has a subscriber on,
    ///         deduplicated and ordered, `NODE_NOT_FOUND` if the node is not in
    ///         the graph, or an error if the registry cannot be read.
    auto subscriptions_by_node(const std::string& node_name, const std::string& node_namespace)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief List every service in the graph with its type.
    /// @return The name and type of each service, deduplicated and ordered, or an
    ///         error if the registry cannot be read.
    auto service_names_and_types() -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief Count the servers of a service.
    /// @param[in] service The ROS service name.
    /// @return The number of servers (0 if no service exists for the name), or an
    ///         error if an existing service cannot be opened.
    auto count_servers(const std::string& service) -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// @brief Count the clients of a service.
    /// @param[in] service The ROS service name.
    /// @return The number of clients (0 if no service exists for the name), or an
    ///         error if an existing service cannot be opened.
    auto count_clients(const std::string& service) -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// @brief List the services a given node has a server for, with their types.
    /// @param[in] node_name The node's name.
    /// @param[in] node_namespace The node's namespace.
    /// @return The name and type of each service, `NODE_NOT_FOUND` if the node is
    ///         not in the graph, or an error if the registry cannot be read.
    auto servers_by_node(const std::string& node_name, const std::string& node_namespace)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief List the services a given node has a client for, with their types.
    /// @param[in] node_name The node's name.
    /// @param[in] node_namespace The node's namespace.
    /// @return The name and type of each service, `NODE_NOT_FOUND` if the node is
    ///         not in the graph, or an error if the registry cannot be read.
    auto clients_by_node(const std::string& node_name, const std::string& node_namespace)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// @brief Describe the servers of a service.
    /// @param[in] service The ROS service name.
    /// @return One `ServiceEndpointInfo` per server (empty if no service exists for
    ///         the name), or an error if an existing service cannot be opened.
    auto servers_info(const std::string& service) -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType>;

    /// @brief Describe the clients of a service.
    /// @param[in] service The ROS service name.
    /// @return One `ServiceEndpointInfo` per client (empty if no service exists for
    ///         the name), or an error if an existing service cannot be opened.
    auto clients_info(const std::string& service) -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType>;

private:
    enum class EndpointKind : uint8_t { PUBLISHER, SUBSCRIBER, SERVER, CLIENT };

    /// The iceoryx2 service names of every type on `topic`. Walks the registry only when
    /// the topic carries more than one type, otherwise returns the plain topic service.
    auto topic_services(const std::string& topic) -> ::iox2::bb::Expected<std::vector<std::string>, ErrorType>;

    /// Shared implementation of `count_publishers`/`count_subscribers`: opens the
    /// existing service of every type on the topic and adds up the requested endpoint
    /// counts from their dynamic configs. The payload type details are read from the
    /// registry so the services can be opened without the original typesupport.
    auto count_endpoints(const std::string& topic, EndpointKind kind) -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// Shared implementation of `publishers_info`/`subscriptions_info`: collects the
    /// endpoints of the requested kind of every type on the topic.
    auto endpoints_info(const std::string& topic, EndpointKind kind)
        -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType>;

    /// Opens the existing service of one type on a topic and describes each connected
    /// endpoint of the requested kind, resolving node ids to names via the node registry.
    auto topic_service_endpoints_info(const std::string& service_name, EndpointKind kind)
        -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType>;

    /// Shared implementation of `publishers_by_node`/`subscriptions_by_node`:
    /// walks every topic and keeps those carrying an endpoint of the requested
    /// kind that is owned by the named node.
    auto endpoints_by_node(const std::string& node_name, const std::string& node_namespace, EndpointKind kind)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// Shared implementation of `count_servers`/`count_clients`.
    auto count_service_endpoints(const std::string& service, EndpointKind kind)
        -> ::iox2::bb::Expected<size_t, ErrorType>;

    /// Shared implementation of `servers_by_node`/`clients_by_node`.
    auto service_endpoints_by_node(const std::string& node_name, const std::string& node_namespace, EndpointKind kind)
        -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType>;

    /// Shared implementation of `servers_info`/`clients_info`.
    auto service_endpoints_info(const std::string& service, EndpointKind kind)
        -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType>;

    // `reference_wrapper` so the class remains move-constructible. Cannot be
    // null by construction.
    std::reference_wrapper<Node> m_node;
};

} // namespace rmw::iox2

#endif // RMW_IOX2_RUNTIME_GRAPH_HPP_
