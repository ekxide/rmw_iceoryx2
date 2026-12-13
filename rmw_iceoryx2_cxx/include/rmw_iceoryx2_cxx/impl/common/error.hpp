// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_COMMON_ERROR_HPP_
#define RMW_IOX2_COMMON_ERROR_HPP_

#include <cstdint>

namespace rmw::iox2
{

enum class MemoryError : uint8_t { ALLOCATION, CONSTRUCTION, CAST };
enum class HandleError : uint8_t { INVALID_INSTANCE_NAME, ICEORYX_HANDLE_CREATION_FAILURE };
enum class ContextError : uint8_t {
    INVARIANT_VIOLATION,
    HANDLE_CREATION_FAILURE,
    GRAPH_GUARD_CONDITION_CREATION_FAILURE,
    CALLBACK_THREAD_CREATION_FAILURE,
    GRAPH_CHANGE_HANDLER_CREATION_FAILURE,
};
enum class NodeError : uint8_t { INVARIANT_VIOLATION, HANDLE_CREATION_FAILURE, GRAPH_GUARD_CONDITION_CREATION_FAILURE };
enum class GuardConditionError : uint8_t {
    INVARIANT_VIOLATION,
    PIPE_CREATION_FAILURE,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    NOTIFIER_CREATION_FAILURE,
    LISTENER_CREATION_FAILURE,
    NOTIFICATION_FAILURE
};
enum class SampleRegistryError : uint8_t { INVALID_PAYLOAD };
enum class PublisherError : uint8_t {
    INVARIANT_VIOLATION,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    ATTRIBUTE_DEFINITION_FAILURE,
    QOS_DECODING_FAILURE,
    QOS_INCOMPATIBLE,
    PUBLISHER_CREATION_FAILURE,
    NOTIFIER_CREATION_FAILURE,
    LOAN_FAILURE,
    WRITE_FAILURE,
    SEND_FAILURE,
    INVALID_PAYLOAD,
};
enum class SubscriberError : uint8_t {
    INVARIANT_VIOLATION,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    ATTRIBUTE_DEFINITION_FAILURE,
    QOS_DECODING_FAILURE,
    QOS_INCOMPATIBLE,
    SUBSCRIBER_CREATION_FAILURE,
    LISTENER_CREATION_FAILURE,
    RECV_FAILURE,
    INVALID_PAYLOAD,
};
enum class ServerError : uint8_t {
    INVARIANT_VIOLATION,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    ATTRIBUTE_DEFINITION_FAILURE,
    SERVER_CREATION_FAILURE,
    NOTIFIER_CREATION_FAILURE,
    LISTENER_CREATION_FAILURE,
    RECV_FAILURE,
    LOAN_FAILURE,
    SEND_FAILURE,
    INVALID_PAYLOAD,
};
enum class ClientError : uint8_t {
    INVARIANT_VIOLATION,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    ATTRIBUTE_DEFINITION_FAILURE,
    CLIENT_CREATION_FAILURE,
    NOTIFIER_CREATION_FAILURE,
    LISTENER_CREATION_FAILURE,
    LOAN_FAILURE,
    SEND_FAILURE,
    RECV_FAILURE,
    INVALID_PAYLOAD,
};
enum class WaitSetError : uint8_t {
    INVARIANT_VIOLATION,
    WAITSET_CREATION_FAILURE,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    LISTENER_CREATION_FAILURE,
    INVALID_WAITABLE_TYPE,
    INVALID_STORAGE_INDEX,
    ATTACHMENT_FAILURE,
    LISTENER_FAILURE,
    WAIT_FAILURE
};
enum class QosError : uint8_t {
    UNKNOWN_POLICY,
    ATTRIBUTE_DEFINITION_FAILURE,
    ATTRIBUTE_DECODING_FAILURE,
};
enum class TopicError : uint8_t {
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_CREATION_FAILURE,
    ATTRIBUTE_DEFINITION_FAILURE,
    QOS_DECODING_FAILURE,
    QOS_INCOMPATIBLE,
};
enum class ServiceError : uint8_t { SERVICE_CREATION_FAILURE, ATTRIBUTE_DEFINITION_FAILURE };
enum class GraphError : uint8_t {
    LISTING_FAILURE,
    SERVICE_NAME_CREATION_FAILURE,
    SERVICE_OPEN_FAILURE,
    QOS_DECODING_FAILURE,
    NODE_NOT_FOUND,
};
enum class CallbackThreadError : uint8_t { WAKE_UP_FAILURE, WAITSET_CREATION_FAILURE, ATTACHMENT_FAILURE, STOPPED };
enum class EventsError : uint8_t { GUARD_CONDITION_CREATION_FAILURE };

/**
 * @brief Trait to determine the error type of a given type T
 * @detail All fallable constructors must provide an overload of this trait:
 * @code{.cpp}
 * template<>
 * struct Error<MyType>{
 *  using Type = MyErrorType;
 * }
 * @endcode
 *
 * @tparam T The type to determine the error type of
 */
template <typename T>
struct Error;

} // namespace rmw::iox2

#endif
