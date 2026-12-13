// Copyright (c) 2026 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/graph.hpp"

#include "iox2/bb/into.hpp"
#include "iox2/bb/optional.hpp"
#include "iox2/message_type_details.hpp"
#include "iox2/port_factory_publish_subscribe.hpp"
#include "iox2/port_factory_request_response.hpp"
#include "iox2/service.hpp"
#include "iox2/service_builder_publish_subscribe.hpp"
#include "iox2/service_builder_request_response.hpp"
#include "iox2/static_config.hpp"
#include "iox2/unique_node_id.hpp"
#include "rcutils/error_handling.h"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/log.hpp"
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/port_name.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/publisher.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/server.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/topic.hpp"
#include "rosidl_runtime_c/type_hash.h"

#include <algorithm>
#include <map>
#include <set>
#include <string_view>
#include <utility>

namespace
{

constexpr std::string_view TOPIC_PREFIX = "ros2://topics";
constexpr std::string_view SERVICE_PREFIX = "ros2://services";
constexpr std::string_view REQUEST_SUFFIX = "_Request";
constexpr const char* UNKNOWN_TYPE = "UNKNOWN";

/// Parse a node's namespace, name and enclave out of an iceoryx2 instance name of the
/// form `ros2://context/<id>/nodes/<namespace>/<name>`.
auto parse_node_name(std::string_view full_name) -> ::iox2::bb::Optional<::rmw::iox2::NodeName> {
    using ::rmw::iox2::NodeName;

    constexpr std::string_view ENCLAVE_MARKER = "?enclave=";
    std::string enclave{"/"};
    if (auto marker = full_name.find(ENCLAVE_MARKER); marker != std::string_view::npos) {
        enclave = std::string(full_name.substr(marker + ENCLAVE_MARKER.length()));
        full_name = full_name.substr(0, marker);
    }

    constexpr std::string_view ROS2_PREFIX = "ros2://context/";
    if (full_name.substr(0, ROS2_PREFIX.length()) != ROS2_PREFIX) {
        return ::iox2::bb::NULLOPT;
    }

    // Find the "/nodes/" part after the context ID.
    constexpr std::string_view NODES_MARKER = "/nodes/";
    auto nodes_pos = full_name.find(NODES_MARKER);
    if (nodes_pos == std::string_view::npos) {
        return ::iox2::bb::NULLOPT;
    }

    // Extract the part after "/nodes/".
    auto node_part = full_name.substr(nodes_pos + NODES_MARKER.length());
    if (node_part.empty()) {
        return ::iox2::bb::NULLOPT;
    }

    // Split into namespace and name.
    auto last_slash = node_part.find_last_of('/');
    if (last_slash == std::string_view::npos) {
        return NodeName{std::string(node_part), "", std::move(enclave)};
    }

    return NodeName{std::string(node_part.substr(last_slash + 1)),
                    std::string(node_part.substr(0, last_slash)),
                    std::move(enclave)};
}

/// Parse a ROS topic or service name out of an iceoryx2 service name of the form
/// `<prefix><name>`, e.g. `ros2://topics<topic>` or `ros2://services<service>`.
auto parse_ros_name(std::string_view prefix, const char* full_name) -> ::iox2::bb::Optional<std::string> {
    std::string_view full_view(full_name);
    if (full_view.substr(0, prefix.length()) != prefix) {
        return ::iox2::bb::NULLOPT;
    }

    auto name_part = full_view.substr(prefix.length());
    if (name_part.empty()) {
        return ::iox2::bb::NULLOPT;
    }

    return std::string(name_part);
}

/// A node's unique id as a comparable key: (high bits, low bits).
using NodeIdKey = std::pair<uint64_t, uint64_t>;

auto to_key(const ::iox2::UniqueNodeId& node_id) -> NodeIdKey {
    return {node_id.value_high(), node_id.value_low()};
}

/// Build a lookup, from node unique id to its parsed name, namespace and enclave, by
/// inspecting the alive nodes in iceoryx2.
auto build_node_id_lookup(::rmw::iox2::Node& node)
    -> ::iox2::bb::Expected<std::map<NodeIdKey, ::rmw::iox2::NodeName>, ::rmw::iox2::GraphError> {
    using ::iox2::CallbackProgression;
    using ::iox2::bb::err;
    using ::rmw::iox2::Iceoryx2;

    std::map<NodeIdKey, ::rmw::iox2::NodeName> nodes{};
    auto config = node.iox2().ipc().config();
    auto list_result = Iceoryx2::InterProcess::Handle::list(config, [&nodes](auto node_state) {
        node_state.alive([&nodes](const auto view) {
            const auto& details = view.details();
            if (details.has_value()) {
                auto name_str = details.value().name().to_string();
                if (auto node_name = parse_node_name(name_str.unchecked_access().c_str()); node_name.has_value()) {
                    nodes.emplace(to_key(view.id()), std::move(node_name.value()));
                }
            }
        });
        return CallbackProgression::Continue;
    });
    if (!list_result.has_value()) {
        return err(::rmw::iox2::GraphError::LISTING_FAILURE);
    }
    return nodes;
}

/// The name and namespace of an endpoint's node, or placeholders if the node is unknown.
auto node_of(const std::map<NodeIdKey, ::rmw::iox2::NodeName>& nodes, const ::iox2::UniqueNodeId& node_id)
    -> ::rmw::iox2::NodeName {
    if (auto entry = nodes.find(to_key(node_id)); entry != nodes.end()) {
        return entry->second;
    }
    return ::rmw::iox2::NodeName{::rmw::iox2::UNKNOWN_NODE_NAME, ::rmw::iox2::UNKNOWN_NODE_NAMESPACE};
}

/// The rmw gid of an endpoint, its iceoryx2 unique port id, or zero if it has none.
auto gid_of(const ::iox2::bb::Optional<::iox2::RawIdType>& gid_bytes)
    -> std::array<uint8_t, ::iox2::UNIQUE_PORT_ID_LENGTH> {
    std::array<uint8_t, ::iox2::UNIQUE_PORT_ID_LENGTH> gid{};
    if (gid_bytes.has_value()) {
        const auto& raw = gid_bytes.value();
        std::copy(raw.unchecked_access().begin(), raw.unchecked_access().end(), gid.begin());
    }
    return gid;
}

/// The ROS service type of a request payload type name, which ends with `_Request`.
auto service_type_of(std::string request_type) -> std::string {
    if (request_type.size() > REQUEST_SUFFIX.size()
        && request_type.compare(request_type.size() - REQUEST_SUFFIX.size(), REQUEST_SUFFIX.size(), REQUEST_SUFFIX)
               == 0) {
        request_type.erase(request_type.size() - REQUEST_SUFFIX.size());
    }
    return request_type.empty() ? UNKNOWN_TYPE : request_type;
}

auto contains_node(const std::map<NodeIdKey, ::rmw::iox2::NodeName>& nodes,
                   const std::string& node_name,
                   const std::string& node_namespace) -> bool {
    return std::any_of(nodes.begin(), nodes.end(), [&](const auto& entry) {
        return entry.second.node_name == node_name && entry.second.node_namespace == node_namespace;
    });
}

/// The opened publish-subscribe service backing a ROS topic, as used by this RMW.
using TopicService = ::iox2::PortFactoryPublishSubscribe<::rmw::iox2::Iceoryx2::ServiceType::Ipc,
                                                         ::rmw::iox2::Publisher::Payload,
                                                         ::rmw::iox2::Publisher::UserHeader>;

/// Open the existing publish-subscribe service `service_name` backing a type on a topic
/// so its dynamic config, attributes and static config can be inspected. The payload type
/// details are read from the registry, so the service opens without the original
/// typesupport. Returns `NULLOPT` when no service exists for the name (i.e. the type
/// has no endpoints on the topic).
auto open_topic_service(::rmw::iox2::Node& node, const std::string& service_name)
    -> ::iox2::bb::Expected<::iox2::bb::Optional<TopicService>, ::rmw::iox2::GraphError> {
    using ::iox2::bb::err;
    using ::rmw::iox2::GraphError;
    using ::rmw::iox2::Iceoryx2;
    using Payload = ::rmw::iox2::Publisher::Payload;
    using UserHeader = ::rmw::iox2::Publisher::UserHeader;

    auto details = node.iox2().lookup_service<Iceoryx2::ServiceType::Ipc>(service_name,
                                                                          Iceoryx2::MessagingPattern::PublishSubscribe);
    if (!details.has_value()) {
        return ::iox2::bb::Optional<TopicService>{::iox2::bb::NULLOPT};
    }
    auto payload_type_details = details.value().static_details.publish_subscribe().message_type_details().payload();

    auto iox2_service_name = Iceoryx2::ServiceName::create(service_name.c_str());
    if (!iox2_service_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_service_name.error()));
        return err(GraphError::SERVICE_NAME_CREATION_FAILURE);
    }

    auto service_builder = node.iox2()
                               .ipc()
                               .service_builder(iox2_service_name.value())
                               .publish_subscribe<Payload>()
                               .user_header<UserHeader>();
    ::iox2::set_payload_type_details(service_builder, payload_type_details);

    auto service = service_builder.resume_build().open();
    if (!service.has_value()) {
        if (service.error() == ::iox2::PublishSubscribeOpenError::DoesNotExist) {
            return ::iox2::bb::Optional<TopicService>{::iox2::bb::NULLOPT};
        }
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(service.error()));
        return err(GraphError::SERVICE_OPEN_FAILURE);
    }

    return ::iox2::bb::Optional<TopicService>{std::move(service.value())};
}

/// The opened request-response service backing a ROS service, as used by this RMW.
using RequestResponseService = ::iox2::PortFactoryRequestResponse<::rmw::iox2::Iceoryx2::ServiceType::Ipc,
                                                                  ::rmw::iox2::Server::Payload,
                                                                  ::rmw::iox2::Server::UserHeader,
                                                                  ::rmw::iox2::Server::Payload,
                                                                  ::rmw::iox2::Server::UserHeader>;

/// Open the existing request-response service backing `service` so its dynamic
/// config can be inspected. The payload type details are read from the registry,
/// so the service opens without the original typesupport. Returns `NULLOPT` when
/// no service exists for the name.
auto open_request_response_service(::rmw::iox2::Node& node, const std::string& service)
    -> ::iox2::bb::Expected<::iox2::bb::Optional<RequestResponseService>, ::rmw::iox2::GraphError> {
    using ::iox2::bb::err;
    using ::rmw::iox2::GraphError;
    using ::rmw::iox2::Iceoryx2;
    using Payload = ::rmw::iox2::Server::Payload;
    using UserHeader = ::rmw::iox2::Server::UserHeader;
    namespace names = ::rmw::iox2::names;

    auto service_name = names::service(service.c_str());

    auto details = node.iox2().lookup_service<Iceoryx2::ServiceType::Ipc>(service_name,
                                                                          Iceoryx2::MessagingPattern::RequestResponse);
    if (!details.has_value()) {
        return ::iox2::bb::Optional<RequestResponseService>{::iox2::bb::NULLOPT};
    }
    const auto static_config = details.value().static_details.request_response();

    auto iox2_service_name = Iceoryx2::ServiceName::create(service_name.c_str());
    if (!iox2_service_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_service_name.error()));
        return err(GraphError::SERVICE_NAME_CREATION_FAILURE);
    }

    auto service_builder = node.iox2()
                               .ipc()
                               .service_builder(iox2_service_name.value())
                               .request_response<Payload, Payload>()
                               .request_user_header<UserHeader>()
                               .response_user_header<UserHeader>();
    ::iox2::set_request_payload_type_details(service_builder, static_config.request_message_type_details().payload());
    ::iox2::set_response_payload_type_details(service_builder, static_config.response_message_type_details().payload());

    auto opened = service_builder.resume_build().open();
    if (!opened.has_value()) {
        if (opened.error() == ::iox2::RequestResponseOpenError::DoesNotExist) {
            return ::iox2::bb::Optional<RequestResponseService>{::iox2::bb::NULLOPT};
        }
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(opened.error()));
        return err(GraphError::SERVICE_OPEN_FAILURE);
    }

    return ::iox2::bb::Optional<RequestResponseService>{std::move(opened.value())};
}

} // namespace

namespace rmw::iox2
{

Graph::Graph(Node& node)
    : m_node{node} {
}

auto Graph::node_names() -> ::iox2::bb::Expected<std::vector<NodeName>, ErrorType> {
    using ::iox2::bb::err;

    auto nodes = build_node_id_lookup(m_node.get());
    if (!nodes.has_value()) {
        return err(nodes.error());
    }
    std::multiset<NodeName> names{};
    for (auto& entry : nodes.value()) {
        names.emplace(std::move(entry.second));
    }
    return std::vector<NodeName>{names.begin(), names.end()};
}

auto Graph::has_node(const std::string& node_name, const std::string& node_namespace)
    -> ::iox2::bb::Expected<bool, ErrorType> {
    using ::iox2::bb::err;

    auto nodes = build_node_id_lookup(m_node.get());
    if (!nodes.has_value()) {
        return err(nodes.error());
    }
    return contains_node(nodes.value(), node_name, node_namespace);
}

auto Graph::topic_names_and_types() -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::MessagingPattern;
    using ::iox2::bb::err;

    std::set<TopicInfo> topics{};
    auto config = m_node.get().iox2().ipc().config();
    auto list_result = Iceoryx2::InterProcess::Service::list(config, [&topics](auto service) {
        if (service.static_details.messaging_pattern() == MessagingPattern::PublishSubscribe) {
            if (auto topic = parse_ros_name(TOPIC_PREFIX, service.static_details.name()); topic.has_value()) {
                // The rmw stores the ROS type name (`<pkg>/msg/<Type>`) as the
                // iceoryx2 payload type name at publisher/subscriber creation.
                auto payload = service.static_details.publish_subscribe().message_type_details().payload();
                std::string type = payload.type_name();
                topics.emplace(TopicInfo{topic.value().substr(0, topic.value().find(names::TYPE_MARKER)),
                                         type.empty() ? UNKNOWN_TYPE : std::move(type)});
            }
        }
        return CallbackProgression::Continue;
    });
    if (!list_result.has_value()) {
        return err(ErrorType::LISTING_FAILURE);
    }

    return std::vector<TopicInfo>{topics.begin(), topics.end()};
}

auto Graph::topic_services(const std::string& topic) -> ::iox2::bb::Expected<std::vector<std::string>, ErrorType> {
    using ::iox2::bb::err;

    auto& iox2 = m_node.get().iox2();
    if (!iox2.lookup_service<Iceoryx2::ServiceType::Ipc>(names::topic_types(topic.c_str()),
                                                         Iceoryx2::MessagingPattern::Event)
             .has_value()) {
        return std::vector<std::string>{names::topic(topic.c_str())};
    }

    auto topics = topic_names_and_types();
    if (!topics.has_value()) {
        return err(topics.error());
    }
    std::vector<std::string> services{};
    for (const auto& entry : topics.value()) {
        if (entry.name == topic) {
            services.push_back(topic_service_name(iox2, topic.c_str(), entry.type));
        }
    }
    return services;
}

auto Graph::count_publishers(const std::string& topic) -> ::iox2::bb::Expected<size_t, ErrorType> {
    return count_endpoints(topic, EndpointKind::PUBLISHER);
}

auto Graph::count_subscribers(const std::string& topic) -> ::iox2::bb::Expected<size_t, ErrorType> {
    return count_endpoints(topic, EndpointKind::SUBSCRIBER);
}

auto Graph::count_endpoints(const std::string& topic, EndpointKind kind) -> ::iox2::bb::Expected<size_t, ErrorType> {
    using ::iox2::bb::err;

    auto services = topic_services(topic);
    if (!services.has_value()) {
        return err(services.error());
    }

    size_t count = 0;
    for (const auto& service_name : services.value()) {
        auto service = open_topic_service(m_node.get(), service_name);
        if (!service.has_value()) {
            return err(service.error());
        }
        if (service.value().has_value()) {
            const auto& dynamic_config = service.value().value().dynamic_config();
            count += kind == EndpointKind::PUBLISHER ? dynamic_config.number_of_publishers()
                                                     : dynamic_config.number_of_subscribers();
        }
    }
    return count;
}

auto Graph::publishers_info(const std::string& topic) -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType> {
    return endpoints_info(topic, EndpointKind::PUBLISHER);
}

auto Graph::subscriptions_info(const std::string& topic) -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType> {
    return endpoints_info(topic, EndpointKind::SUBSCRIBER);
}

auto Graph::publishers_by_node(const std::string& node_name, const std::string& node_namespace)
    -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    return endpoints_by_node(node_name, node_namespace, EndpointKind::PUBLISHER);
}

auto Graph::subscriptions_by_node(const std::string& node_name, const std::string& node_namespace)
    -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    return endpoints_by_node(node_name, node_namespace, EndpointKind::SUBSCRIBER);
}

auto Graph::endpoints_by_node(const std::string& node_name, const std::string& node_namespace, EndpointKind kind)
    -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::bb::err;

    auto& node = m_node.get();

    // One service-registry walk for the topics+types, and one node-registry walk
    // for the id→(name, namespace) lookup.
    auto topics = topic_names_and_types();
    if (!topics.has_value()) {
        return err(topics.error());
    }
    auto lookup = build_node_id_lookup(node);
    if (!lookup.has_value()) {
        return err(lookup.error());
    }
    const auto& nodes = lookup.value();
    if (!contains_node(nodes, node_name, node_namespace)) {
        return err(ErrorType::NODE_NOT_FOUND);
    }

    auto owned_by_target = [&](const ::iox2::UniqueNodeId& node_id) -> bool {
        auto entry = nodes.find(to_key(node_id));
        return entry != nodes.end() && entry->second.node_name == node_name
               && entry->second.node_namespace == node_namespace;
    };

    // Keep a topic the first time one of its endpoints (of the requested kind) is
    // owned by the target node; opening the service is unavoidable because the
    // endpoint→node attribution lives in the dynamic config, not the registry.
    std::vector<TopicInfo> result{};
    for (const auto& topic : topics.value()) {
        auto service = open_topic_service(node, topic_service_name(node.iox2(), topic.name.c_str(), topic.type));
        if (!service.has_value()) {
            rcutils_reset_error();
            RMW_IOX2_LOG_WARN("skipping topic '%s' in a per-node graph query, its service cannot be opened",
                              topic.name.c_str());
            continue;
        }
        if (!service.value().has_value()) {
            continue; // service vanished between listing and opening
        }
        const auto& dynamic_config = service.value().value().dynamic_config();

        bool found = false;
        auto scan = [&](auto view) {
            if (owned_by_target(view.node_id())) {
                found = true;
                return CallbackProgression::Stop;
            }
            return CallbackProgression::Continue;
        };
        if (kind == EndpointKind::PUBLISHER) {
            dynamic_config.list_publishers(scan);
        } else {
            dynamic_config.list_subscribers(scan);
        }

        if (found) {
            result.push_back(topic);
        }
    }

    return result;
}

auto Graph::endpoints_info(const std::string& topic, EndpointKind kind)
    -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType> {
    using ::iox2::bb::err;

    auto services = topic_services(topic);
    if (!services.has_value()) {
        return err(services.error());
    }

    std::vector<EndpointInfo> result{};
    for (const auto& service_name : services.value()) {
        auto infos = topic_service_endpoints_info(service_name, kind);
        if (!infos.has_value()) {
            return err(infos.error());
        }
        result.insert(result.end(), infos.value().begin(), infos.value().end());
    }
    return result;
}

auto Graph::topic_service_endpoints_info(const std::string& service_name, EndpointKind kind)
    -> ::iox2::bb::Expected<std::vector<EndpointInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::bb::err;

    auto& node = m_node.get();

    auto service = open_topic_service(node, service_name);
    if (!service.has_value()) {
        return err(service.error());
    }
    // A topic with no service has no endpoints.
    if (!service.value().has_value()) {
        return std::vector<EndpointInfo>{};
    }
    auto& port_factory = service.value().value();

    // The rmw stores the ROS type name as the iceoryx2 payload type name.
    std::string topic_type = port_factory.static_config().message_type_details().payload().type_name();
    if (topic_type.empty()) {
        topic_type = UNKNOWN_TYPE;
    }

    // All endpoints on a topic share the service-level attributes in iceoryx2.
    auto qos = TryConvert<Qos>::from(port_factory.attributes(), ProfileKind::PUBLISH_SUBSCRIBE);
    if (!qos.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to decode QoS from service attributes");
        return err(ErrorType::QOS_DECODING_FAILURE);
    }

    auto type_hash = rosidl_get_zero_initialized_type_hash();
    attributes::visit_attribute_value(port_factory.attributes(), attributes::TypeHash::KEY, [&](const char* value) {
        if (auto decoded = attributes::TypeHash::decode(value); decoded.has_value()) {
            type_hash = decoded.value();
        }
    });

    auto lookup = build_node_id_lookup(node);
    if (!lookup.has_value()) {
        return err(lookup.error());
    }
    const auto& nodes = lookup.value();

    // Assemble one endpoint's info: resolve its node id to a name/namespace, use
    // its iceoryx2 unique port id as the gid, attach the shared topic type and
    // type hash, and the QoS from its port name.
    auto endpoint_info = [&](const ::iox2::UniqueNodeId& node_id,
                             const ::iox2::bb::Optional<::iox2::RawIdType>& gid_bytes,
                             ::iox2::PortNameView name) -> EndpointInfo {
        auto owner = node_of(nodes, node_id);
        auto endpoint_qos = port_name::decode(name);
        return EndpointInfo{std::move(owner.node_name),
                            std::move(owner.node_namespace),
                            topic_type,
                            type_hash,
                            endpoint_qos.has_value() ? endpoint_qos.value() : qos.value(),
                            gid_of(gid_bytes)};
    };

    std::vector<EndpointInfo> result{};
    if (kind == EndpointKind::PUBLISHER) {
        port_factory.dynamic_config().list_publishers([&result, &endpoint_info](auto view) {
            result.push_back(endpoint_info(view.node_id(), view.publisher_id().bytes(), view.publisher_name()));
            return CallbackProgression::Continue;
        });
    } else {
        port_factory.dynamic_config().list_subscribers([&result, &endpoint_info](auto view) {
            result.push_back(endpoint_info(view.node_id(), view.subscriber_id().bytes(), view.subscriber_name()));
            return CallbackProgression::Continue;
        });
    }

    return result;
}

auto Graph::service_names_and_types() -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::MessagingPattern;
    using ::iox2::bb::err;

    std::set<TopicInfo> services{};
    auto config = m_node.get().iox2().ipc().config();
    auto list_result = Iceoryx2::InterProcess::Service::list(config, [&](auto service) {
        if (service.static_details.messaging_pattern() == MessagingPattern::RequestResponse) {
            if (auto name = parse_ros_name(SERVICE_PREFIX, service.static_details.name()); name.has_value()) {
                auto request = service.static_details.request_response().request_message_type_details().payload();
                services.emplace(TopicInfo{std::move(name.value()), service_type_of(request.type_name())});
            }
        }
        return CallbackProgression::Continue;
    });
    if (!list_result.has_value()) {
        return err(ErrorType::LISTING_FAILURE);
    }

    return std::vector<TopicInfo>{services.begin(), services.end()};
}

auto Graph::count_servers(const std::string& service) -> ::iox2::bb::Expected<size_t, ErrorType> {
    return count_service_endpoints(service, EndpointKind::SERVER);
}

auto Graph::count_clients(const std::string& service) -> ::iox2::bb::Expected<size_t, ErrorType> {
    return count_service_endpoints(service, EndpointKind::CLIENT);
}

auto Graph::servers_by_node(const std::string& node_name, const std::string& node_namespace)
    -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    return service_endpoints_by_node(node_name, node_namespace, EndpointKind::SERVER);
}

auto Graph::clients_by_node(const std::string& node_name, const std::string& node_namespace)
    -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    return service_endpoints_by_node(node_name, node_namespace, EndpointKind::CLIENT);
}

auto Graph::servers_info(const std::string& service)
    -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType> {
    return service_endpoints_info(service, EndpointKind::SERVER);
}

auto Graph::clients_info(const std::string& service)
    -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType> {
    return service_endpoints_info(service, EndpointKind::CLIENT);
}

auto Graph::count_service_endpoints(const std::string& service, EndpointKind kind)
    -> ::iox2::bb::Expected<size_t, ErrorType> {
    using ::iox2::bb::err;

    auto opened = open_request_response_service(m_node.get(), service);
    if (!opened.has_value()) {
        return err(opened.error());
    }
    if (!opened.value().has_value()) {
        return size_t{0};
    }

    const auto& dynamic_config = opened.value().value().dynamic_config();

    return kind == EndpointKind::SERVER ? dynamic_config.number_of_servers() : dynamic_config.number_of_clients();
}

auto Graph::service_endpoints_by_node(const std::string& node_name,
                                      const std::string& node_namespace,
                                      EndpointKind kind) -> ::iox2::bb::Expected<std::vector<TopicInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::bb::err;

    auto& node = m_node.get();

    auto services = service_names_and_types();
    if (!services.has_value()) {
        return err(services.error());
    }
    auto lookup = build_node_id_lookup(node);
    if (!lookup.has_value()) {
        return err(lookup.error());
    }
    const auto& nodes = lookup.value();
    if (!contains_node(nodes, node_name, node_namespace)) {
        return err(ErrorType::NODE_NOT_FOUND);
    }

    auto owned_by_target = [&](const ::iox2::UniqueNodeId& node_id) -> bool {
        auto entry = nodes.find(to_key(node_id));
        return entry != nodes.end() && entry->second.node_name == node_name
               && entry->second.node_namespace == node_namespace;
    };

    std::vector<TopicInfo> result{};
    for (const auto& service : services.value()) {
        auto opened = open_request_response_service(node, service.name);
        if (!opened.has_value()) {
            rcutils_reset_error();
            RMW_IOX2_LOG_WARN("skipping service '%s' in a per-node graph query, it cannot be opened",
                              service.name.c_str());
            continue;
        }
        if (!opened.value().has_value()) {
            continue;
        }
        const auto& dynamic_config = opened.value().value().dynamic_config();

        bool found = false;
        auto scan = [&](auto view) {
            if (owned_by_target(view.node_id())) {
                found = true;
                return CallbackProgression::Stop;
            }
            return CallbackProgression::Continue;
        };
        if (kind == EndpointKind::SERVER) {
            dynamic_config.list_servers(scan);
        } else {
            dynamic_config.list_clients(scan);
        }

        if (found) {
            result.push_back(service);
        }
    }

    return result;
}

auto Graph::service_endpoints_info(const std::string& service, EndpointKind kind)
    -> ::iox2::bb::Expected<std::vector<ServiceEndpointInfo>, ErrorType> {
    using ::iox2::CallbackProgression;
    using ::iox2::bb::err;

    auto& node = m_node.get();

    auto opened = open_request_response_service(node, service);
    if (!opened.has_value()) {
        return err(opened.error());
    }
    if (!opened.value().has_value()) {
        return std::vector<ServiceEndpointInfo>{};
    }
    auto& port_factory = opened.value().value();
    const auto service_type =
        service_type_of(port_factory.static_config().request_message_type_details().payload().type_name());

    auto lookup = build_node_id_lookup(node);
    if (!lookup.has_value()) {
        return err(lookup.error());
    }
    const auto& nodes = lookup.value();

    std::vector<ServiceEndpointInfo> result{};
    auto add = [&](const ::iox2::UniqueNodeId& node_id, const ::iox2::bb::Optional<::iox2::RawIdType>& gid_bytes) {
        auto owner = node_of(nodes, node_id);
        result.push_back(ServiceEndpointInfo{
            std::move(owner.node_name), std::move(owner.node_namespace), service_type, gid_of(gid_bytes)});
    };
    if (kind == EndpointKind::SERVER) {
        port_factory.dynamic_config().list_servers([&add](auto view) {
            add(view.node_id(), view.server_id().bytes());
            return CallbackProgression::Continue;
        });
    } else {
        port_factory.dynamic_config().list_clients([&add](auto view) {
            add(view.node_id(), view.client_id().bytes());
            return CallbackProgression::Continue;
        });
    }

    return result;
}

} // namespace rmw::iox2
