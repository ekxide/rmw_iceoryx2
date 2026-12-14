// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_RUNTIME_TOPIC_HPP_
#define RMW_IOX2_RUNTIME_TOPIC_HPP_

#include "iox2/bb/expected.hpp"
#include "iox2/bb/optional.hpp"
#include "iox2/bb/slice.hpp"
#include "iox2/marker.hpp"
#include "rmw/visibility_control.h"
#include "rmw_iceoryx2_cxx/impl/common/error.hpp"
#include "rmw_iceoryx2_cxx/impl/message/message_info_header.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/qos.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/node.hpp"
#include "rosidl_runtime_c/message_type_support_struct.h"

#include <string>

namespace rmw::iox2
{

using TopicPayload = ::iox2::bb::Slice<::iox2::CustomPayloadMarker>;
using TopicUserHeader = ::rmw_iceoryx2_interoperability::MessageInfoHeader;
using TopicService = Iceoryx2::InterProcess::PublishSubscribe<TopicPayload, TopicUserHeader>;
using TypeMarker = ::iox2::PortFactoryEvent<::iox2::ServiceType::Ipc>;

/// @brief Open the service of a topic, or create it with the QoS of an endpoint
/// @param[in] node The node of the endpoint
/// @param[in] service_name Name of the topic service
/// @param[in] type_support Type support of the messages
/// @param[in,out] qos QoS of the endpoint, replaced by the QoS of the service in adoptive matching mode
/// @return The service of the topic
RMW_PUBLIC auto open_or_create_topic(Node& node,
                                     const std::string& service_name,
                                     const rosidl_message_type_support_t* type_support,
                                     Qos& qos) -> ::iox2::bb::Expected<TopicService, TopicError>;

/// @brief The name of the service that carries a type on a topic
/// @param[in] iox2 The iceoryx2 instance used for the lookup
/// @param[in] topic The ROS topic name
/// @param[in] type The ROS type name of the messages
/// @return The plain topic service name, or the typed one when the topic already has another type
RMW_PUBLIC auto topic_service_name(Iceoryx2& iox2, const char* topic, const std::string& type) -> std::string;

/// @brief Open or create the marker of a topic that carries more than one type
/// @param[in] node The node of the endpoint
/// @param[in] topic_name The ROS topic name
/// @param[in] service_name Name of the topic service of the endpoint
/// @return The marker, held by every endpoint on a typed service, or NULLOPT for the plain topic service
RMW_PUBLIC auto open_type_marker(Node& node, const char* topic_name, const std::string& service_name)
    -> ::iox2::bb::Expected<::iox2::bb::Optional<TypeMarker>, TopicError>;

} // namespace rmw::iox2

#endif // RMW_IOX2_RUNTIME_TOPIC_HPP_
