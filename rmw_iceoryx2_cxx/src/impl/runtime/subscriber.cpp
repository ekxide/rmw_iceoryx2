// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/subscriber.hpp"

#include "iox2/bb/into.hpp"
#include "iox2/callback_progression.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/log.hpp"
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"
#include "rmw_iceoryx2_cxx/impl/message/introspection.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/port_name.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/topic.hpp"

#include <algorithm>
#include <set>

namespace rmw::iox2
{

Subscriber::Subscriber(CreationLock,
                       ::iox2::bb::Optional<ErrorType>& error,
                       Node& node,
                       const char* topic,
                       const rosidl_message_type_support_t* type_support,
                       const Qos& qos,
                       bool ignore_local_publications)
    : m_callback_thread{node.context().callback_thread()}
    , m_topic{topic}
    , m_typesupport{type_support}
    , m_service_name{::rmw::iox2::names::topic(topic, ::rmw::iox2::message_type_name(type_support))}
    , m_qos{qos}
    , m_events{node.iox2(), node.context().graph_change_handler(), [this] {
                   std::set<Events::Gid> gids;
                   m_iox2_service->dynamic_config().list_publishers([&gids](auto view) {
                       gids.insert(Events::gid_of(view.publisher_id().bytes()));
                       return ::iox2::CallbackProgression::Continue;
                   });
                   return gids;
               }} {
    auto iox2_service_name = Iceoryx2::ServiceName::create(m_service_name.c_str());

    if (!iox2_service_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_service_name.error()));
        error.emplace(ErrorType::SERVICE_NAME_CREATION_FAILURE);
        return;
    }

    const auto& options = node.context().options();
    auto iox2_pubsub_service = open_or_create_topic(node, m_service_name, m_typesupport, m_qos);
    if (!iox2_pubsub_service.has_value()) {
        switch (iox2_pubsub_service.error()) {
        case TopicError::SERVICE_NAME_CREATION_FAILURE:
            error.emplace(ErrorType::SERVICE_NAME_CREATION_FAILURE);
            break;
        case TopicError::SERVICE_CREATION_FAILURE:
            error.emplace(ErrorType::SERVICE_CREATION_FAILURE);
            break;
        case TopicError::MISSING_TYPE_HASH:
            error.emplace(ErrorType::MISSING_TYPE_HASH);
            break;
        case TopicError::ATTRIBUTE_DEFINITION_FAILURE:
            error.emplace(ErrorType::ATTRIBUTE_DEFINITION_FAILURE);
            break;
        case TopicError::QOS_DECODING_FAILURE:
            error.emplace(ErrorType::QOS_DECODING_FAILURE);
            break;
        case TopicError::QOS_INCOMPATIBLE:
            // Caller (the rmw C API layer) formats the per-key diff.
            error.emplace(ErrorType::QOS_INCOMPATIBLE);
            break;
        }
        return;
    }
    const uint64_t max_depth = iox2_pubsub_service->static_config().subscriber_max_buffer_size();

    uint64_t depth = max_depth;
    switch (m_qos.history()) {
    case Qos::History::KEEP_LAST:
        if (m_qos.depth() > max_depth) {
            RMW_IOX2_LOG_WARN("QoS depth %llu on topic '%s' exceeds the maximum depth of the topic, using %llu",
                              static_cast<unsigned long long>(m_qos.depth()),
                              m_topic.c_str(),
                              static_cast<unsigned long long>(max_depth));
        }
        depth = std::min(m_qos.depth(), max_depth);
        break;
    case Qos::History::KEEP_ALL:
        break;
    }
    auto iox2_port_name = port_name::encode(m_qos);
    if (!iox2_port_name.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_port_name.error()));
        error.emplace(ErrorType::PORT_NAME_CREATION_FAILURE);
        return;
    }
    auto iox2_subscriber = iox2_pubsub_service.value()
                               .subscriber_builder()
                               .name(iox2_port_name.value())
                               .buffer_size(depth)
                               .history_request(m_qos.durability() == Qos::Durability::TRANSIENT_LOCAL ? depth : 0)
                               .create();

    if (!iox2_subscriber.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_subscriber.error()));
        error.emplace(ErrorType::SUBSCRIBER_CREATION_FAILURE);
        return;
    }

    m_iox2_unique_id.emplace(iox2_subscriber->id());
    m_iox2_subscriber.emplace(std::move(iox2_subscriber.value()));
    m_iox2_service.emplace(std::move(iox2_pubsub_service.value()));

    auto iox2_event_service = node.iox2().open_or_create_event_service(
        iox2_service_name.value(),
        EventLimits{}
            .max_notifiers(options.max_publishers_per_topic.value_or(DEFAULT_MAX_PUBLISHERS_PER_TOPIC))
            .max_listeners(options.max_subscribers_per_topic.value_or(DEFAULT_MAX_SUBSCRIBERS_PER_TOPIC))
            .max_nodes(options.max_nodes_per_service.value_or(DEFAULT_MAX_NODES_PER_SERVICE)));
    if (!iox2_event_service.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_event_service.error()));
        error.emplace(ErrorType::SERVICE_CREATION_FAILURE);
        return;
    }

    auto iox2_listener = iox2_event_service.value().listener_builder().create();
    if (!iox2_listener.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(iox2_listener.error()));
        error.emplace(ErrorType::LISTENER_CREATION_FAILURE);
        return;
    }

    m_iox2_listener.emplace(std::move(iox2_listener.value()));

    if (ignore_local_publications) {
        const auto context_id = node.context().iox2().ipc().id();
        m_context_id = ::rmw_iceoryx2_interoperability::ContextId{context_id.value_high(), context_id.value_low()};
    }
}

auto Subscriber::receive_next() -> IceoryxReceiveResult {
    auto result = m_iox2_subscriber->receive();
    while (true) {
        if (!result.has_value()) {
            break;
        }

        const auto& sample = result.value();
        if (!sample.has_value()) {
            break;
        }

        if (is_local_publication(sample.value())) {
            result = m_iox2_subscriber->receive();
            continue;
        }

        ++m_reception_sequence_number;
        break;
    }

    return result;
}

auto Subscriber::is_local_publication(const IceoryxSample& sample) const -> bool {
    return m_context_id.has_value() && sample.user_header().context_id == *m_context_id;
}

auto Subscriber::events(rmw_event_type_t event_type) -> ::iox2::bb::Expected<Events*, Events::ErrorType> {
    if (auto listening = m_events.listen(event_type); !listening.has_value()) {
        return ::iox2::bb::err(listening.error());
    }
    return &m_events;
}

auto Subscriber::unique_id() -> const ::iox2::bb::Optional<RawIdType>& {
    auto& bytes = m_iox2_unique_id->bytes();
    return bytes;
}

auto Subscriber::topic() const -> const std::string& {
    return m_topic;
}

auto Subscriber::typesupport() const -> const rosidl_message_type_support_t* {
    return m_typesupport;
}

auto Subscriber::service_name() const -> const std::string& {
    return m_service_name;
}

auto Subscriber::has_samples() const -> bool {
    auto result = m_iox2_subscriber->has_samples();
    return result.has_value() && result.value();
}

auto Subscriber::listener() -> IceoryxListener& {
    return m_iox2_listener.value();
}

auto Subscriber::set_callback(rmw_event_callback_t callback, const void* user_data)
    -> ::iox2::bb::Expected<void, CallbackThread::ErrorType> {
    using ::iox2::bb::err;

    std::lock_guard<std::mutex> lock{m_callback_mutex};
    m_callback.reset();
    if (callback == nullptr) {
        return {};
    }
    auto added = m_callback_thread->add(m_iox2_listener.value(), callback, user_data);
    if (!added.has_value()) {
        return err(added.error());
    }
    m_callback.emplace(std::move(added.value()));
    return {};
}

auto Subscriber::qos() const -> const Qos& {
    return m_qos;
}

auto Subscriber::number_of_publishers() const -> uint64_t {
    return m_iox2_service->dynamic_config().number_of_publishers();
}

auto Subscriber::take_copy(void* dest) -> ::iox2::bb::Expected<::iox2::bb::Optional<SampleInfo>, ErrorType> {
    using ::iox2::bb::err;
    using ::iox2::bb::Optional;

    std::lock_guard<std::mutex> lock{m_port_mutex};

    auto result = receive_next();
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(result.error()));
        return err(ErrorType::RECV_FAILURE);
    }
    auto sample = std::move(result.value());

    if (!sample.has_value()) {
        return Optional<SampleInfo>{::iox2::bb::NULLOPT};
    }

    auto origin = sample.value().origin();
    const auto& origin_bytes = origin.bytes();
    if (!origin_bytes.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("unable to retrieve UniquePortId of the publisher");
        return err(ErrorType::RECV_FAILURE);
    }

    auto payload = sample.value().payload();
    std::memcpy(dest, payload.data(), payload.number_of_bytes());
    return Optional<SampleInfo>(
        SampleInfo{sample.value().user_header(), origin_bytes.value(), m_reception_sequence_number});
}

auto Subscriber::take_loan() -> ::iox2::bb::Expected<::iox2::bb::Optional<SubscriberLoan>, ErrorType> {
    using ::iox2::bb::err;
    using ::iox2::bb::Optional;

    std::lock_guard<std::mutex> lock{m_port_mutex};

    auto result = receive_next();
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(result.error()));
        return err(ErrorType::RECV_FAILURE);
    }
    auto sample = std::move(result.value());

    if (sample.has_value()) {
        auto origin = sample->origin();
        const auto& origin_bytes = origin.bytes();
        if (!origin_bytes.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("unable to retrieve UniquePortId of the publisher");
            return err(ErrorType::RECV_FAILURE);
        }

        // reinterpret_cast to obtain a byte pointer from the CustomPayloadMarker element type;
        // const_cast required because of the RMW API.
        auto* data = const_cast<uint8_t*>(reinterpret_cast<const uint8_t*>(sample->payload().data()));
        auto number_of_bytes = sample->payload().number_of_bytes();
        auto message_info = SampleInfo{sample->user_header(), origin_bytes.value(), m_reception_sequence_number};
        m_registry.store(std::move(sample.value()));

        return Optional<SubscriberLoan>(SubscriberLoan{data, number_of_bytes, message_info});
    } else {
        return Optional<SubscriberLoan>{::iox2::bb::NULLOPT};
    }
}

auto Subscriber::return_loan(void* loaned_memory) -> ::iox2::bb::Expected<void, ErrorType> {
    using ::iox2::bb::err;

    std::lock_guard<std::mutex> lock{m_port_mutex};

    if (auto result = m_registry.release(static_cast<uint8_t*>(loaned_memory)); !result.has_value()) {
        switch (result.error()) {
        case SampleRegistryError::INVALID_PAYLOAD:
            return err(ErrorType::INVALID_PAYLOAD);
        }
    }

    return {};
}

} // namespace rmw::iox2
