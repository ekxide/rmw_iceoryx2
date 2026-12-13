// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rcutils/time.h"
#include "rmw/allocators.h"
#include "rmw/dynamic_message_type_support.h"
#include "rmw/get_network_flow_endpoints.h"
#include "rmw/ret_types.h"
#include "rmw/rmw.h"
#include "rmw/validate_full_topic_name.h"
#include "rmw_iceoryx2_cxx/impl/common/allocator.hpp"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/create.hpp"
#include "rmw_iceoryx2_cxx/impl/common/ensure.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/log.hpp"
#include "rmw_iceoryx2_cxx/impl/message/introspection.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/diagnostics.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/subscriber.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/topic.hpp"
#include "rmw_iceoryx2_cxx/rmw/node.hpp"

namespace
{

void populate_message_info(rmw_message_info_t* message_info, const ::rmw::iox2::SampleInfo& sample_info) {
    rcutils_time_point_value_t received = 0;
    if (rcutils_system_time_now(&received) != RCUTILS_RET_OK) {
        received = 0;
    }
    message_info->source_timestamp = sample_info.header.source_timestamp;
    message_info->received_timestamp = received;
    message_info->publication_sequence_number = sample_info.header.publication_sequence_number;
    message_info->reception_sequence_number = RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED;
    message_info->from_intra_process = false;
    message_info->publisher_gid = rmw_gid_t{};
    message_info->publisher_gid.implementation_identifier = rmw_get_implementation_identifier();
    std::copy(sample_info.publisher_id.unchecked_access().data(),
              sample_info.publisher_id.unchecked_access().data() + RMW_GID_STORAGE_SIZE,
              message_info->publisher_gid.data);
}

// Shared implementation for rmw_take and rmw_take_with_info. Invoked only after the rmw entry
// points have validated their arguments via RMW_IOX2_ENSURE_*, so preconditions are assumed met.
// `message_info` is populated when not null.
rmw_ret_t take_impl(const rmw_subscription_t* rmw_subscription,
                    void* ros_message,
                    bool* taken,
                    rmw_message_info_t* message_info) {
    using SubscriberImpl = ::rmw::iox2::Subscriber;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Taking from '%s'", rmw_subscription->topic_name);

    auto result = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }
    auto subscriber_impl = result.value();

    if (rmw_subscription->can_loan_messages) {
        // Self-contained. Copy payload into message.
        auto take_result = subscriber_impl->take_copy(ros_message);
        if (!take_result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to take copy from subscriber");
            return RMW_RET_ERROR;
        }
        auto& header = take_result.value();
        *taken = header.has_value();
        if (header.has_value() && message_info != nullptr) {
            populate_message_info(message_info, header.value());
        }
    } else {
        // Non-self-contained. Deserialize payload into message.
        auto loan_result = subscriber_impl->take_loan();
        if (!loan_result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to take loan from subscriber");
            return RMW_RET_ERROR;
        }
        auto sample = std::move(loan_result.value());
        *taken = sample.has_value();

        if (sample.has_value()) {
            auto typesupport = subscriber_impl->typesupport();
            auto loan = std::move(sample.value());

            auto serialized_message = rmw_serialized_message_t{
                loan.bytes, loan.number_of_bytes, loan.number_of_bytes, rcutils_get_default_allocator()};

            if (auto deser = rmw_deserialize(&serialized_message, typesupport, ros_message); deser != RMW_RET_OK) {
                RMW_IOX2_CHAIN_ERROR_MSG("failed to deserialize received message");
                (void)subscriber_impl->return_loan(loan.bytes);
                return RMW_RET_ERROR;
            }

            if (message_info != nullptr) {
                populate_message_info(message_info, loan.message_info);
            }

            if (auto ret = subscriber_impl->return_loan(loan.bytes); !ret.has_value()) {
                RMW_IOX2_CHAIN_ERROR_MSG("failed to return loaned serialized payload");
                return RMW_RET_ERROR;
            }
        }
    }

    return RMW_RET_OK;
}

rmw_ret_t take_serialized_impl(const rmw_subscription_t* rmw_subscription,
                               rmw_serialized_message_t* serialized_message,
                               bool* taken,
                               rmw_message_info_t* message_info) {
    using SubscriberImpl = ::rmw::iox2::Subscriber;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Taking serialized message from '%s'", rmw_subscription->topic_name);

    auto result = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }
    auto subscriber_impl = result.value();

    auto loan_result = subscriber_impl->take_loan();
    if (!loan_result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to take loan from subscriber");
        return RMW_RET_ERROR;
    }
    auto sample = std::move(loan_result.value());
    *taken = sample.has_value();
    if (!sample.has_value()) {
        return RMW_RET_OK;
    }
    auto loan = std::move(sample.value());

    if (rmw_subscription->can_loan_messages) {
        if (auto serialized = rmw_serialize(loan.bytes, subscriber_impl->typesupport(), serialized_message);
            serialized != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to serialize received message");
            (void)subscriber_impl->return_loan(loan.bytes);
            return RMW_RET_ERROR;
        }
    } else {
        if (auto resized = rmw_serialized_message_resize(serialized_message, loan.number_of_bytes);
            resized != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to resize serialized message to store received payload");
            (void)subscriber_impl->return_loan(loan.bytes);
            return RMW_RET_ERROR;
        }
        memcpy(serialized_message->buffer, loan.bytes, loan.number_of_bytes);
        serialized_message->buffer_length = loan.number_of_bytes;
    }

    if (message_info != nullptr) {
        populate_message_info(message_info, loan.message_info);
    }

    if (auto returned = subscriber_impl->return_loan(loan.bytes); !returned.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to return loaned serialized payload");
        return RMW_RET_ERROR;
    }

    return RMW_RET_OK;
}

// Shared implementation for rmw_take_loaned_message and rmw_take_loaned_message_with_info. Invoked
// only after the rmw entry points have validated their arguments via RMW_IOX2_ENSURE_*, including
// RMW_IOX2_ENSURE_CAN_LOAN, so the subscription is assumed to support loaning.
// `message_info` is populated when not null.
rmw_ret_t take_loaned_impl(const rmw_subscription_t* rmw_subscription,
                           void** loaned_message,
                           bool* taken,
                           rmw_message_info_t* message_info) {
    using SubscriberImpl = ::rmw::iox2::Subscriber;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Taking loan from '%s'", rmw_subscription->topic_name);

    auto subscriber_impl = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!subscriber_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }

    auto loan = subscriber_impl.value()->take_loan();
    if (!loan.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to take sample from subscriber");
        return RMW_RET_ERROR;
    }

    auto payload = std::move(loan.value());
    if (payload.has_value()) {
        *loaned_message = static_cast<void*>(
            const_cast<uint8_t*>(static_cast<const uint8_t*>(payload->bytes))); // const cast forced by RMW API
        *taken = true;
        if (message_info != nullptr) {
            populate_message_info(message_info, payload->message_info);
        }
    } else {
        *taken = false;
    }

    return RMW_RET_OK;
}

} // namespace

extern "C" {

rmw_subscription_t* rmw_create_subscription(const rmw_node_t* rmw_node,
                                            const rosidl_message_type_support_t* type_support,
                                            const char* topic_name,
                                            const rmw_qos_profile_t* qos_profile,
                                            const rmw_subscription_options_t* subscription_options) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node->context, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node->context->impl, nullptr);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(type_support, nullptr);
    RMW_IOX2_ENSURE_VALID_TYPESUPPORT(type_support, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(qos_profile, nullptr);
    RMW_IOX2_ENSURE_VALID_QOS(qos_profile, nullptr);
    if (!qos_profile->avoid_ros_namespace_conventions) {
        RMW_IOX2_ENSURE_VALID_TOPIC_NAME(topic_name, nullptr);
    }
    RMW_IOX2_ENSURE_NOT_NULL(subscription_options, nullptr);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::allocate;
    using ::rmw::iox2::allocate_copy;
    using ::rmw::iox2::create_in_place;
    using ::rmw::iox2::deallocate;
    using ::rmw::iox2::destruct;
    using ::rmw::iox2::is_self_contained;
    using ::rmw::iox2::ProfileKind;
    using ::rmw::iox2::Qos;
    using ::rmw::iox2::TryConvert;
    using Iceoryx2 = ::rmw::iox2::Iceoryx2;
    using ::rmw::iox2::NodeData;
    using SubscriberImpl = ::rmw::iox2::Subscriber;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Creating subscription to '%s'", topic_name);

    auto resolved_qos = TryConvert<Qos>::from(*qos_profile, ProfileKind::PUBLISH_SUBSCRIBE);
    if (!resolved_qos.has_value()) {
        // Error already chained by TryConvert.
        return nullptr;
    }
    ::rmw::iox2::log_unsupported_policies(resolved_qos.value(), topic_name);

    auto* rmw_subscription = rmw_subscription_allocate();
    if (rmw_subscription == nullptr) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocator memoery for rmw_subscription_t");
        return nullptr;
    }
    rmw_subscription->implementation_identifier = rmw_get_implementation_identifier();

    if (is_self_contained(type_support)) {
        rmw_subscription->can_loan_messages = true;
    } else {
        rmw_subscription->can_loan_messages = false;
        RMW_IOX2_LOG_DEBUG("Message type '%s' is not self-contained. Loaning disabled.",
                           type_support->get_type_description_func(type_support)->type_description.type_name.data);
    }

    if (auto ptr = allocate_copy(topic_name); !ptr.has_value()) {
        rmw_subscription_free(rmw_subscription);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for topic name");
        return nullptr;
    } else {
        rmw_subscription->topic_name = ptr.value();
    }

    auto node_data = unsafe_cast<NodeData*>(rmw_node->data);
    if (!node_data.has_value()) {
        deallocate(rmw_subscription->topic_name);
        rmw_subscription_free(rmw_subscription);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Node");
        return nullptr;
    }

    if (auto subscriber_impl = allocate<SubscriberImpl>(); !subscriber_impl.has_value()) {
        deallocate(rmw_subscription->topic_name);
        rmw_subscription_free(rmw_subscription);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for Subscriber");
        return nullptr;
    } else {
        auto construct_result = create_in_place<SubscriberImpl>(subscriber_impl.value(),
                                                                node_data.value()->node.value(),
                                                                topic_name,
                                                                type_support,
                                                                resolved_qos.value(),
                                                                subscription_options->ignore_local_publications);

        if (!construct_result.has_value()) {
            if (construct_result.error() == SubscriberImpl::ErrorType::QOS_INCOMPATIBLE) {
                auto& iox2 = node_data.value()->node.value().iox2();
                auto service_details = iox2.lookup_service<Iceoryx2::ServiceType::Ipc>(
                    ::rmw::iox2::topic_service_name(iox2, topic_name, ::rmw::iox2::message_type_name(type_support)),
                    Iceoryx2::MessagingPattern::PublishSubscribe);
                if (!service_details.has_value()) {
                    RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
                        "QoS mismatch on '%s' (failed to look up service details)", topic_name);
                } else {
                    ::rmw::iox2::log_attribute_mismatch(resolved_qos.value(),
                                                        ::rmw::iox2::message_type_hash(type_support),
                                                        service_details.value().static_details.attributes(),
                                                        topic_name);
                }
            } else {
                RMW_IOX2_CHAIN_ERROR_MSG("failed to construct Subscriber");
            }
            destruct<SubscriberImpl>(subscriber_impl.value());
            deallocate<SubscriberImpl>(subscriber_impl.value());
            deallocate(rmw_subscription->topic_name);
            rmw_subscription_free(rmw_subscription);
            return nullptr;
        }
        rmw_subscription->data = subscriber_impl.value();
    }
    rmw_node->context->impl->notify_graph_change();

    return rmw_subscription;
}

rmw_ret_t rmw_destroy_subscription(rmw_node_t* rmw_node, rmw_subscription_t* rmw_subscription) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::deallocate;
    using ::rmw::iox2::destruct;
    using SubscriberImpl = ::rmw::iox2::Subscriber;

    RMW_IOX2_LOG_DEBUG("Destroying subscription to '%s'", rmw_subscription->topic_name);

    if (rmw_subscription->data) {
        destruct<SubscriberImpl>(rmw_subscription->data);
        deallocate(rmw_subscription->data);
    }
    deallocate(rmw_subscription->topic_name);
    rmw_subscription_free(rmw_subscription);
    if (rmw_node->context->impl != nullptr) {
        rmw_node->context->impl->notify_graph_change();
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_take(const rmw_subscription_t* rmw_subscription,
                   void* ros_message,
                   bool* taken,
                   rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_impl(rmw_subscription, ros_message, taken, nullptr);
}

rmw_ret_t rmw_take_with_info(const rmw_subscription_t* rmw_subscription,
                             void* ros_message,
                             bool* taken,
                             rmw_message_info_t* message_info,
                             rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(message_info, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_impl(rmw_subscription, ros_message, taken, message_info);
}

rmw_ret_t rmw_take_loaned_message(const rmw_subscription_t* rmw_subscription,
                                  void** loaned_message,
                                  bool* taken,
                                  rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_CAN_LOAN(rmw_subscription, RMW_RET_UNSUPPORTED);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NULL(*loaned_message, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_loaned_impl(rmw_subscription, loaned_message, taken, nullptr);
}

rmw_ret_t rmw_take_loaned_message_with_info(const rmw_subscription_t* rmw_subscription,
                                            void** loaned_message,
                                            bool* taken,
                                            rmw_message_info_t* message_info,
                                            rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_CAN_LOAN(rmw_subscription, RMW_RET_UNSUPPORTED);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NULL(*loaned_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(message_info, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_loaned_impl(rmw_subscription, loaned_message, taken, message_info);
}

rmw_ret_t rmw_return_loaned_message_from_subscription(const rmw_subscription_t* rmw_subscription,
                                                      void* loaned_message) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_CAN_LOAN(rmw_subscription, RMW_RET_UNSUPPORTED);
    RMW_IOX2_ENSURE_NOT_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using SubscriberImpl = ::rmw::iox2::Subscriber;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Releasing loan to '%s'", rmw_subscription->topic_name);

    auto subscriber_impl = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!subscriber_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }

    if (auto result = subscriber_impl.value()->return_loan(loaned_message); !result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to return loaned message to publisher");
        return RMW_RET_ERROR;
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_take_serialized_message(const rmw_subscription_t* rmw_subscription,
                                      rmw_serialized_message_t* serialized_message,
                                      bool* taken,
                                      rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_serialized_impl(rmw_subscription, serialized_message, taken, nullptr);
}

rmw_ret_t rmw_take_sequence(const rmw_subscription_t* rmw_subscription,
                            size_t count,
                            rmw_message_sequence_t* message_sequence,
                            rmw_message_info_sequence_t* message_info_sequence,
                            size_t* taken,
                            rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(message_sequence, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(message_info_sequence, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);
    if (count == 0 || message_sequence->capacity < count || message_info_sequence->capacity < count) {
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    *taken = 0;
    for (; *taken < count; ++(*taken)) {
        bool message_taken{false};
        auto result = take_impl(
            rmw_subscription, message_sequence->data[*taken], &message_taken, &message_info_sequence->data[*taken]);
        if (result != RMW_RET_OK) {
            return result;
        }
        if (!message_taken) {
            break;
        }
    }
    message_sequence->size = *taken;
    message_info_sequence->size = *taken;

    return RMW_RET_OK;
}

rmw_ret_t rmw_take_serialized_message_with_info(const rmw_subscription_t* rmw_subscription,
                                                rmw_serialized_message_t* serialized_message,
                                                bool* taken,
                                                rmw_message_info_t* message_info,
                                                rmw_subscription_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(taken, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(message_info, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    (void)allocation;
    return take_serialized_impl(rmw_subscription, serialized_message, taken, message_info);
}

rmw_ret_t rmw_subscription_count_matched_publishers(const rmw_subscription_t* rmw_subscription,
                                                    size_t* publisher_count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(publisher_count, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::unsafe_cast;
    using SubscriberImpl = ::rmw::iox2::Subscriber;

    auto subscriber_impl = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!subscriber_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }

    *publisher_count = subscriber_impl.value()->number_of_publishers();

    return RMW_RET_OK;
}

rmw_ret_t rmw_subscription_get_actual_qos(const rmw_subscription_t* rmw_subscription, rmw_qos_profile_t* qos) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(qos, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::Convert;
    using ::rmw::iox2::unsafe_cast;
    using SubscriberImpl = ::rmw::iox2::Subscriber;

    auto subscriber_impl = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!subscriber_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }

    *qos = Convert<rmw_qos_profile_t>::from(subscriber_impl.value()->qos());

    return RMW_RET_OK;
}

rmw_ret_t rmw_take_dynamic_message(const rmw_subscription_t* rmw_subscription,
                                   rosidl_dynamic_typesupport_dynamic_data_t* dynamic_message,
                                   bool* taken,
                                   rmw_subscription_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_take_dynamic_message_with_info(const rmw_subscription_t* rmw_subscription,
                                             rosidl_dynamic_typesupport_dynamic_data_t* dynamic_message,
                                             bool* taken,
                                             rmw_message_info_t* message_info,
                                             rmw_subscription_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_init_subscription_allocation(const rosidl_message_type_support_t* type_support,
                                           const rosidl_runtime_c__Sequence__bound* message_bounds,
                                           rmw_subscription_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_fini_subscription_allocation(rmw_subscription_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_subscription_set_content_filter(rmw_subscription_t* rmw_subscription,
                                              const rmw_subscription_content_filter_options_t* options) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_subscription_get_content_filter(const rmw_subscription_t* rmw_subscription,
                                              rcutils_allocator_t* allocator,
                                              rmw_subscription_content_filter_options_t* options) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_subscription_set_on_new_message_callback(rmw_subscription_t* rmw_subscription,
                                                       rmw_event_callback_t callback,
                                                       const void* user_data) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_subscription, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_subscription->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::unsafe_cast;
    using SubscriberImpl = ::rmw::iox2::Subscriber;

    auto impl = unsafe_cast<SubscriberImpl*>(rmw_subscription->data);
    if (!impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Subscriber");
        return RMW_RET_ERROR;
    }
    if (!impl.value()->set_callback(callback, user_data).has_value()) {
        return RMW_RET_ERROR;
    }
    return RMW_RET_OK;
}

rmw_ret_t rmw_subscription_get_network_flow_endpoints(const rmw_subscription_t* rmw_subscription,
                                                      rcutils_allocator_t* allocator,
                                                      rmw_network_flow_endpoint_array_t* network_flow_endpoint_array) {
    return RMW_RET_UNSUPPORTED;
}
}
