// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/topic.hpp"

#include "iox2/bb/into.hpp"
#include "iox2/message_type_details.hpp"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"
#include "rmw_iceoryx2_cxx/impl/message/introspection.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/payload_layout.hpp"

#include <cstdint>

namespace rmw::iox2
{

namespace
{

constexpr uint32_t OPEN_ATTEMPTS = 2U;
constexpr uint64_t TYPE_MARKER_MAX_PORTS = 1U;

auto existing_topic_qos(Iceoryx2& iox2, const std::string& service_name)
    -> ::iox2::bb::Expected<::iox2::bb::Optional<Qos>, QosError> {
    using ::iox2::bb::err;

    auto existing =
        iox2.lookup_service<Iceoryx2::ServiceType::Ipc>(service_name, Iceoryx2::MessagingPattern::PublishSubscribe);
    if (!existing.has_value()) {
        return ::iox2::bb::Optional<Qos>{::iox2::bb::NULLOPT};
    }

    auto existing_qos =
        TryConvert<Qos>::from(existing.value().static_details.attributes(), ProfileKind::PUBLISH_SUBSCRIBE);
    if (!existing_qos.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to decode attributes of existing service");
        return err(existing_qos.error());
    }
    return ::iox2::bb::Optional<Qos>{std::move(existing_qos.value())};
}

} // namespace

auto topic_service_name(Iceoryx2& iox2, const char* topic, const std::string& type) -> std::string {
    auto typed = names::topic(topic, type);
    if (iox2.lookup_service<Iceoryx2::ServiceType::Ipc>(typed, Iceoryx2::MessagingPattern::PublishSubscribe)
            .has_value()) {
        return typed;
    }
    auto plain = names::topic(topic);
    auto existing =
        iox2.lookup_service<Iceoryx2::ServiceType::Ipc>(plain, Iceoryx2::MessagingPattern::PublishSubscribe);
    if (existing.has_value()
        && existing.value().static_details.publish_subscribe().message_type_details().payload().type_name() != type) {
        return typed;
    }
    return plain;
}

auto open_type_marker(Node& node, const char* topic_name, const std::string& service_name)
    -> ::iox2::bb::Expected<::iox2::bb::Optional<TypeMarker>, TopicError> {
    using ::iox2::bb::err;

    if (service_name == names::topic(topic_name)) {
        return ::iox2::bb::Optional<TypeMarker>{::iox2::bb::NULLOPT};
    }

    auto iox2_service_name = Iceoryx2::ServiceName::create(names::topic_types(topic_name).c_str());
    if (!iox2_service_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_service_name.error()));
        return err(TopicError::SERVICE_CREATION_FAILURE);
    }

    const auto& options = node.context().options();
    auto marker = node.iox2().open_or_create_event_service(
        iox2_service_name.value(),
        EventLimits{}
            .max_notifiers(TYPE_MARKER_MAX_PORTS)
            .max_listeners(TYPE_MARKER_MAX_PORTS)
            .max_nodes(options.max_nodes_per_service.value_or(DEFAULT_MAX_NODES_PER_SERVICE)));
    if (!marker.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(marker.error()));
        return err(TopicError::SERVICE_CREATION_FAILURE);
    }
    return ::iox2::bb::Optional<TypeMarker>{std::move(marker.value())};
}

auto open_or_create_topic(Node& node,
                          const std::string& service_name,
                          const rosidl_message_type_support_t* type_support,
                          Qos& qos) -> ::iox2::bb::Expected<TopicService, TopicError> {
    using ::iox2::bb::err;

    auto iox2_service_name = Iceoryx2::ServiceName::create(service_name.c_str());
    if (!iox2_service_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_service_name.error()));
        return err(TopicError::SERVICE_CREATION_FAILURE);
    }

    const auto& options = node.context().options();
    const uint64_t max_depth = options.max_depth_per_topic.value_or(DEFAULT_MAX_DEPTH_PER_TOPIC);

    const auto payload_type_details = ::rmw::iox2::payload_type_details(type_support);

    for (uint32_t attempt = 1U;; ++attempt) {
        auto existing_qos = existing_topic_qos(node.iox2(), service_name);
        if (!existing_qos.has_value()) {
            return err(TopicError::SERVICE_CREATION_FAILURE);
        }

        // Adopt QoS settings from existing service in adoptive matching mode.
        // If the service does not exist, use QoS provided by caller.
        auto service_qos = qos;
        switch (options.qos_matching_mode) {
        case QosMatchingMode::STRICT:
            break;
        case QosMatchingMode::ROS:
            service_qos = existing_qos.value().value_or(qos);
            break;
        case QosMatchingMode::ADOPTIVE:
            qos = existing_qos.value().value_or(qos);
            service_qos = qos;
            break;
        }

        // The type hash is stored alongside QoS so graph introspection can report it.
        auto verifier =
            TryConvert<::iox2::AttributeVerifier>::from(service_qos, ::rmw::iox2::message_type_hash(type_support));
        if (!verifier.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to build service attribute verifier");
            return err(TopicError::SERVICE_CREATION_FAILURE);
        }

        auto service_builder = [&]() {
            auto builder = node.iox2()
                               .ipc()
                               .service_builder(iox2_service_name.value())
                               .publish_subscribe<TopicPayload>()
                               .user_header<TopicUserHeader>();
            ::iox2::set_payload_type_details(builder, payload_type_details);
            return builder;
        };

        auto open_builder = service_builder();
        auto opened = open_builder.resume_build()
                          .enable_safe_overflow(qos.enable_safe_overflow())
                          .open_with_attributes(verifier.value());
        if (opened.has_value()) {
            return std::move(opened.value());
        }

        auto create_builder = service_builder();
        auto iox2_pubsub_service =
            create_builder.resume_build()
                .max_publishers(options.max_publishers_per_topic.value_or(DEFAULT_MAX_PUBLISHERS_PER_TOPIC))
                .max_subscribers(options.max_subscribers_per_topic.value_or(DEFAULT_MAX_SUBSCRIBERS_PER_TOPIC))
                .max_nodes(options.max_nodes_per_service.value_or(DEFAULT_MAX_NODES_PER_SERVICE))
                .history_size(max_depth)
                .subscriber_max_buffer_size(max_depth)
                .enable_safe_overflow(qos.enable_safe_overflow())
                .open_or_create_with_attributes(verifier.value());

        if (iox2_pubsub_service.has_value()) {
            return std::move(iox2_pubsub_service.value());
        }
        switch (iox2_pubsub_service.error()) {
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenIncompatibleAttributes:
            if (options.qos_matching_mode == QosMatchingMode::STRICT || attempt == OPEN_ATTEMPTS) {
                return err(TopicError::QOS_INCOMPATIBLE);
            }
            continue;
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenDoesNotSupportRequestedMinBufferSize:
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenDoesNotSupportRequestedMinHistorySize:
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenDoesNotSupportRequestedAmountOfPublishers:
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenDoesNotSupportRequestedAmountOfSubscribers:
        case ::iox2::PublishSubscribeOpenOrCreateError::OpenDoesNotSupportRequestedAmountOfNodes:
            if (attempt < OPEN_ATTEMPTS) {
                continue;
            }
            break;
        default:
            break;
        }
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_pubsub_service.error()));
        return err(TopicError::SERVICE_CREATION_FAILURE);
    }
}

} // namespace rmw::iox2
