// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_RUNTIME_PUBLISHER_HPP_
#define RMW_IOX2_RUNTIME_PUBLISHER_HPP_

#include "iox2/bb/expected.hpp"
#include "iox2/bb/optional.hpp"
#include "iox2/bb/slice.hpp"
#include "iox2/bb/static_function.hpp"
#include "iox2/marker.hpp"
#include "rmw/visibility_control.h"
#include "rmw_iceoryx2_cxx/impl/common/creation_lock.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error.hpp"
#include "rmw_iceoryx2_cxx/impl/message/message_info_header.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/qos.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/events.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/graph_change_handler.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/node.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/sample_registry.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/topic.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"

#include <mutex>

namespace rmw::iox2
{

class Publisher;

/// The number of loans a publisher holds at once, borrowed or taken by a publish.
constexpr uint64_t MAX_LOANED_MESSAGES_PER_PUBLISHER = 2U;

template <>
struct Error<Publisher>
{
    using Type = PublisherError;
};

/// @brief Implementation of the RMW publisher for iceoryx2
///
/// @details The implementation supports both copy and loan-based publishing mechanisms,
///          allowing for efficient zero-copy communication when possible.
///
/// It manages the lifecycle of loaned memory and handles the interaction with the
/// iceoryx2 middleware layer.
class RMW_PUBLIC Publisher
{
public:
    using Payload = ::iox2::bb::Slice<::iox2::CustomPayloadMarker>;
    using UserHeader = ::rmw_iceoryx2_interoperability::MessageInfoHeader;
    using ErrorType = Error<Publisher>::Type;
    using WriteFn = ::iox2::bb::StaticFunction<::iox2::bb::Expected<uint64_t, ErrorType>(
        ::iox2::bb::MutableSlice<uint8_t> payload)>;

private:
    using RawIdType = ::iox2::RawIdType;
    using IdType = ::iox2::UniquePublisherId;

    using IceoryxNotifier = Iceoryx2::InterProcess::Notifier;
    using IceoryxService = Iceoryx2::InterProcess::PublishSubscribe<Payload, UserHeader>;
    using IceoryxPublisher = Iceoryx2::InterProcess::Publisher<Payload, UserHeader>;
    using IceoryxSample = Iceoryx2::InterProcess::SampleMutUninit<Payload, UserHeader>;
    using IceoryxSampleRegistry = SampleRegistry<IceoryxSample>;

public:
    /// @brief Constructor for PublisherImpl
    /// @param[in] lock Creation lock to restrict construction to creation functions
    /// @param[out] error Optional error that is set if construction fails
    /// @param[in] node The node that owns this publisher
    /// @param[in] topic The topic name to publish to
    /// @param[in] type_support The message typesupport
    /// @param[in] qos The resolved QoS for this publisher
    Publisher(CreationLock,
              ::iox2::bb::Optional<ErrorType>& error,
              Node& node,
              const char* topic,
              const rosidl_message_type_support_t* type_support,
              const Qos& qos);

    /// @brief Get the events of this publisher, which listen to the graph from the first call
    /// @return The events or the error of creating them
    auto events() -> ::iox2::bb::Expected<Events*, Events::ErrorType>;

    /// @brief Get the unique identifier of this publisher
    /// @return The unique id or empty optional if failing to retrieve it from iceoryx2
    auto unique_id() -> const ::iox2::bb::Optional<RawIdType>&;

    /// @brief Get the topic name
    /// @return The topic name as string
    auto topic() const -> const std::string&;

    /// @brief Get the typesupport used by the publisher
    /// @return Pointer to the typesupport stored in the loaded typesupport library
    auto typesupport() const -> const rosidl_message_type_support_t*;

    /// @brief Get the (unserialized) size of the message struct.
    /// @return Size of the message
    auto unserialized_size() const -> uint64_t;

    /// @brief Get the service name used internally, required for matching via iceoryx2
    /// @return The service name as string
    auto service_name() const -> const std::string&;

    /// @brief Get the resolved QoS used to create this publisher
    /// @return Reference to the resolved QoS
    auto qos() const -> const Qos&;

    /// @brief Get the number of subscribers connected to this publisher's topic
    /// @return The number of subscribers
    auto number_of_subscribers() const -> uint64_t;

    /// @brief Loan memory for publishing
    /// @param[in] number_of_bytes Required buffer size in bytes. Honored for serialized payloads;
    ///            ignored for self-contained payloads, which always loan the size of the
    ///            fixed message struct.
    /// @return Expected containing pointer to loaned memory or error
    auto loan(uint64_t number_of_bytes) -> ::iox2::bb::Expected<void*, ErrorType>;

    /// @brief Return previously loaned memory without publishing
    /// @param[in] loaned_memory Pointer to the loaned memory to return
    /// @return Expected containing void or error if return failed
    auto return_loan(void* loaned_memory) -> ::iox2::bb::Expected<void, ErrorType>;

    /// @brief Publish previously loaned memory
    /// @param[in] loaned_memory Pointer to the loaned memory to publish
    /// @note The memory must be initialized before publishing
    /// @return Expected containing void or error if publish failed
    auto publish_loan(void* loaned_memory) -> ::iox2::bb::Expected<void, ErrorType>;

    /// @brief Publish data by copying
    /// @param[in] msg Pointer to the message data to copy
    /// @param[in] size Size of the message data in bytes
    /// @return Expected containing void or error if publish failed
    auto publish_copy(const void* data, uint64_t number_of_bytes) -> ::iox2::bb::Expected<void, ErrorType>;

    /// @brief Loan memory, write the payload into it and publish it without other calls in between
    /// @param[in] write Writes the payload into the loan and returns the number of bytes to publish
    /// @param[in] max_payload_size Size in bytes of the payload slice handed to write
    /// @return Expected containing void or error if loaning, writing or publishing failed
    auto publish(const WriteFn& write, uint64_t max_payload_size) -> ::iox2::bb::Expected<void, ErrorType>;

    /// @brief Sends the history to the subscriptions that joined since the publisher last connected and wakes them
    void update_connections();

private:
    /// @brief Loan a sample from iceoryx2 unless all loans of the publisher are in use
    /// @param[in] number_of_elements Number of payload elements to loan
    /// @return Expected containing the sample or error
    auto loan_sample(uint64_t number_of_elements) -> ::iox2::bb::Expected<IceoryxSample, ErrorType>;

    /// @brief Send a loaned sample with its message info and wake the subscriptions
    /// @param[in] sample The sample to send
    /// @return Expected containing void or error if sending failed
    auto send_sample(IceoryxSample&& sample) -> ::iox2::bb::Expected<void, ErrorType>;

    /// @brief Populate the user-header message info (source timestamp, sequence number) before sending.
    auto populate_message_info(UserHeader& header) -> void;

    // m_topic, m_unserialized_size, m_is_self_contained, m_service_name, and m_qos are logically
    // const after construction. The `const` qualifier is omitted only because
    // storing this class in `iox2::bb::Optional` requires it to be
    // move-assignable. Do not mutate them.
    std::string m_topic;
    const rosidl_message_type_support_t* m_typesupport;
    uint64_t m_unserialized_size;
    bool m_is_self_contained;
    std::string m_service_name;
    Qos m_qos;

    ::iox2::bb::Optional<IdType> m_iox2_unique_id;
    ::iox2::bb::Optional<IceoryxNotifier> m_iox2_notifier;
    ::iox2::bb::Optional<IceoryxService> m_iox2_service;
    ::iox2::bb::Optional<TypeMarker> m_type_marker;
    ::iox2::bb::Optional<IceoryxPublisher> m_iox2_publisher;
    std::mutex m_mutex;
    IceoryxSampleRegistry m_registry;
    uint64_t m_publication_sequence_number{0};
    ::rmw_iceoryx2_interoperability::ContextId m_context_id{};
    Events m_events;
    ::iox2::bb::Optional<GraphChangeHandler::Registration> m_graph_change_registration;
};

} // namespace rmw::iox2

#endif
