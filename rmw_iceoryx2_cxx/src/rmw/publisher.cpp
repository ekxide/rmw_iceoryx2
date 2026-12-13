// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/publisher.hpp"
#include "rmw/allocators.h"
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
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"
#include "rmw_iceoryx2_cxx/impl/message/introspection.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/diagnostics.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/rmw/node.hpp"

namespace
{

auto serializing_writer(const void* ros_message, const rosidl_message_type_support_t* type_support)
    -> ::rmw::iox2::Publisher::WriteFn {
    return [ros_message, type_support](::iox2::bb::MutableSlice<uint8_t> payload)
               -> ::iox2::bb::Expected<uint64_t, ::rmw::iox2::Publisher::ErrorType> {
        auto serialized_message = rmw_serialized_message_t{payload.data(),
                                                           payload.number_of_elements(),
                                                           payload.number_of_elements(),
                                                           rcutils_get_default_allocator()};

        if (auto result = rmw_serialize(ros_message, type_support, &serialized_message); result != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to serialize into loaned payload");
            return ::iox2::bb::err(::rmw::iox2::Publisher::ErrorType::WRITE_FAILURE);
        }
        return static_cast<uint64_t>(serialized_message.buffer_length);
    };
}

auto deserializing_writer(const rmw_serialized_message_t* serialized_message,
                          const rosidl_message_type_support_t* type_support) -> ::rmw::iox2::Publisher::WriteFn {
    return [serialized_message, type_support](::iox2::bb::MutableSlice<uint8_t> payload)
               -> ::iox2::bb::Expected<uint64_t, ::rmw::iox2::Publisher::ErrorType> {
        if (auto result = rmw_deserialize(serialized_message, type_support, payload.data()); result != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to deserialize into loaned payload");
            return ::iox2::bb::err(::rmw::iox2::Publisher::ErrorType::WRITE_FAILURE);
        }
        return payload.number_of_elements();
    };
}

} // namespace

extern "C" {

rmw_publisher_t* rmw_create_publisher(const rmw_node_t* rmw_node,
                                      const rosidl_message_type_support_t* type_support,
                                      const char* topic_name,
                                      const rmw_qos_profile_t* qos,
                                      const rmw_publisher_options_t* publisher_options) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node->context, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node->context->impl, nullptr);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(type_support, nullptr);
    RMW_IOX2_ENSURE_VALID_TYPESUPPORT(type_support, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, nullptr);
    RMW_IOX2_ENSURE_NOT_NULL(qos, nullptr);
    RMW_IOX2_ENSURE_VALID_QOS(qos, nullptr);
    if (!qos->avoid_ros_namespace_conventions) {
        RMW_IOX2_ENSURE_VALID_TOPIC_NAME(topic_name, nullptr);
    }
    RMW_IOX2_ENSURE_NOT_NULL(publisher_options, nullptr);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::allocate;
    using ::rmw::iox2::allocate_copy;
    using ::rmw::iox2::create_in_place;
    using ::rmw::iox2::deallocate;
    using ::rmw::iox2::destruct;
    using ::rmw::iox2::is_self_contained;
    using ::rmw::iox2::message_size;
    using ::rmw::iox2::ProfileKind;
    using ::rmw::iox2::Qos;
    using ::rmw::iox2::TryConvert;
    using Iceoryx2 = ::rmw::iox2::Iceoryx2;
    using ::rmw::iox2::NodeData;
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Creating publisher to '%s'", topic_name);

    auto resolved_qos = TryConvert<Qos>::from(*qos, ProfileKind::PUBLISH_SUBSCRIBE);
    if (!resolved_qos.has_value()) {
        // Error already chained by TryConvert.
        return nullptr;
    }
    ::rmw::iox2::log_unsupported_policies(resolved_qos.value(), topic_name);

    auto* rmw_publisher = rmw_publisher_allocate();
    if (rmw_publisher == nullptr) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for rmw_publisher_t");
        return nullptr;
    }
    rmw_publisher->implementation_identifier = rmw_get_implementation_identifier();

    if (is_self_contained(type_support)) {
        rmw_publisher->can_loan_messages = true;
    } else {
        rmw_publisher->can_loan_messages = false;
        RMW_IOX2_LOG_DEBUG("Message type '%s' is not self-contained. Loaning disabled.",
                           type_support->get_type_description_func(type_support)->type_description.type_name.data);
    }

    if (auto ptr = allocate_copy(topic_name); !ptr.has_value()) {
        rmw_publisher_free(rmw_publisher);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for topic name");
        return nullptr;
    } else {
        rmw_publisher->topic_name = ptr.value();
    }

    auto node_data = unsafe_cast<NodeData*>(rmw_node->data);
    if (!node_data.has_value()) {
        deallocate(rmw_publisher->topic_name);
        rmw_publisher_free(rmw_publisher);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Node");
        return nullptr;
    }

    if (auto publisher_impl = allocate<PublisherImpl>(); !publisher_impl.has_value()) {
        deallocate(rmw_publisher->topic_name);
        rmw_publisher_free(rmw_publisher);
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for Publisher");
        return nullptr;
    } else {
        auto construct_result = create_in_place<PublisherImpl>(
            publisher_impl.value(), node_data.value()->node.value(), topic_name, type_support, resolved_qos.value());

        if (!construct_result.has_value()) {
            if (construct_result.error() == PublisherImpl::ErrorType::QOS_INCOMPATIBLE) {
                auto service_details =
                    node_data.value()->node.value().iox2().lookup_service<Iceoryx2::ServiceType::Ipc>(
                        ::rmw::iox2::names::topic(topic_name), Iceoryx2::MessagingPattern::PublishSubscribe);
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
                RMW_IOX2_CHAIN_ERROR_MSG("failed to construct Publisher");
            }
            destruct<PublisherImpl>(publisher_impl.value());
            deallocate<PublisherImpl>(publisher_impl.value());
            deallocate(rmw_publisher->topic_name);
            rmw_publisher_free(rmw_publisher);
            return nullptr;
        }
        rmw_publisher->data = publisher_impl.value();
    }
    rmw_node->context->impl->notify_graph_change();

    return rmw_publisher;
}

rmw_ret_t rmw_destroy_publisher(rmw_node_t* rmw_node, rmw_publisher_t* rmw_publisher) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::deallocate;
    using ::rmw::iox2::destruct;
    using PublisherImpl = ::rmw::iox2::Publisher;

    RMW_IOX2_LOG_DEBUG("Destroying publisher to '%s'", rmw_publisher->topic_name);

    if (rmw_publisher->data) {
        destruct<PublisherImpl>(rmw_publisher->data);
        deallocate(rmw_publisher->data);
    }
    deallocate(rmw_publisher->topic_name);
    rmw_publisher_free(rmw_publisher);
    if (rmw_node->context->impl != nullptr) {
        rmw_node->context->impl->notify_graph_change();
    }

    return RMW_RET_OK;
}

rmw_ret_t
rmw_publish(const rmw_publisher_t* rmw_publisher, const void* ros_message, rmw_publisher_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::serialized_message_size;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Publishing to '%s'", rmw_publisher->topic_name);

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    if (rmw_publisher->can_loan_messages) {
        // Self-contained. Copy message into payload.
        if (auto result =
                publisher_impl.value()->publish_copy(ros_message, publisher_impl.value()->unserialized_size());
            !result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to publish copy");
            return RMW_RET_ERROR;
        }
    } else {
        // Non-self-contained. Serialize message into payload.
        auto type_support = publisher_impl.value()->typesupport();

        // The serialized size of THIS specific message
        auto serialized_size = serialized_message_size(ros_message, type_support);

        if (auto result =
                publisher_impl.value()->publish(serializing_writer(ros_message, type_support), serialized_size);
            !result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to publish serialized payload");
            return RMW_RET_ERROR;
        }
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_borrow_loaned_message(const rmw_publisher_t* rmw_publisher,
                                    const rosidl_message_type_support_t* type_support,
                                    void** ros_message) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher->data, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(type_support, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NULL(*ros_message, RMW_RET_INVALID_ARGUMENT);

    if (!rmw_publisher->can_loan_messages) {
        RMW_IOX2_CHAIN_ERROR_MSG("non-self-contained messages do not support loaning");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::message_size;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Borrowing loan from '%s'", rmw_publisher->topic_name);

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    auto loan = publisher_impl.value()->loan(message_size(publisher_impl.value()->typesupport()));
    if (!loan.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to loan memory for publisher payload");
        return RMW_RET_ERROR;
    }
    *ros_message = loan.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_return_loaned_message_from_publisher(const rmw_publisher_t* rmw_publisher, void* loaned_message) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(loaned_message, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    if (!rmw_publisher->can_loan_messages) {
        RMW_IOX2_CHAIN_ERROR_MSG("non-self-contained messages do not support loaning");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Returning loan to '%s'", rmw_publisher->topic_name);

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    if (auto result = publisher_impl.value()->return_loan(loaned_message); !result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to return loaned message to publisher");
        return RMW_RET_ERROR;
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_publish_loaned_message(const rmw_publisher_t* rmw_publisher,
                                     void* ros_message,
                                     rmw_publisher_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(ros_message, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Publishing loan to '%s'", rmw_publisher->topic_name);

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    if (auto result = publisher_impl.value()->publish_loan(ros_message); !result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to publish loaned message");
        return RMW_RET_ERROR;
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_publish_serialized_message(const rmw_publisher_t* rmw_publisher,
                                         const rmw_serialized_message_t* serialized_message,
                                         rmw_publisher_allocation_t* allocation) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(serialized_message, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using PublisherImpl = ::rmw::iox2::Publisher;
    using ::rmw::iox2::unsafe_cast;

    RMW_IOX2_LOG_DEBUG("Publishing pre-serialized message to '%s'", rmw_publisher->topic_name);

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    if (rmw_publisher->can_loan_messages) {
        if (auto result = publisher_impl.value()->publish(
                deserializing_writer(serialized_message, publisher_impl.value()->typesupport()),
                publisher_impl.value()->unserialized_size());
            !result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to publish deserialized payload");
            return RMW_RET_ERROR;
        }
    } else {
        if (auto result =
                publisher_impl.value()->publish_copy(serialized_message->buffer, serialized_message->buffer_length);
            !result.has_value()) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to publish copy");
            return RMW_RET_ERROR;
        }
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_publisher_get_actual_qos(const rmw_publisher_t* rmw_publisher, rmw_qos_profile_t* qos) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(qos, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::Convert;
    using ::rmw::iox2::unsafe_cast;
    using PublisherImpl = ::rmw::iox2::Publisher;

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    *qos = Convert<rmw_qos_profile_t>::from(publisher_impl.value()->qos());

    return RMW_RET_OK;
}

rmw_ret_t rmw_publisher_count_matched_subscriptions(const rmw_publisher_t* rmw_publisher, size_t* subscription_count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(subscription_count, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using ::rmw::iox2::unsafe_cast;
    using PublisherImpl = ::rmw::iox2::Publisher;

    auto publisher_impl = unsafe_cast<PublisherImpl*>(rmw_publisher->data);
    if (!publisher_impl.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to retrieve Publisher");
        return RMW_RET_ERROR;
    }

    *subscription_count = publisher_impl.value()->number_of_subscribers();

    return RMW_RET_OK;
}

rmw_ret_t rmw_get_serialized_message_size(const rosidl_message_type_support_t* type_support,
                                          const rosidl_runtime_c__Sequence__bound* message_bounds,
                                          size_t* size) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_init_publisher_allocation(const rosidl_message_type_support_t* type_support,
                                        const rosidl_runtime_c__Sequence__bound* message_bounds,
                                        rmw_publisher_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_fini_publisher_allocation(rmw_publisher_allocation_t* allocation) {
    return RMW_RET_UNSUPPORTED;
}

rmw_ret_t rmw_publisher_assert_liveliness(const rmw_publisher_t* rmw_publisher) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    return RMW_RET_OK;
}

rmw_ret_t rmw_publisher_wait_for_all_acked(const rmw_publisher_t* rmw_publisher, rmw_time_t wait_timeout) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_publisher, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_publisher->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    return RMW_RET_OK;
}

rmw_ret_t rmw_publisher_get_network_flow_endpoints(const rmw_publisher_t* rmw_publisher,
                                                   rcutils_allocator_t* allocator,
                                                   rmw_network_flow_endpoint_array_t* network_flow_endpoint_array) {
    return RMW_RET_UNSUPPORTED;
}
}
