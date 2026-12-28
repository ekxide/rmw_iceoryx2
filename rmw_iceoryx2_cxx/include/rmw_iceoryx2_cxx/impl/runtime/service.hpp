// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_RUNTIME_SERVICE_HPP_
#define RMW_IOX2_RUNTIME_SERVICE_HPP_

#include "iox2/bb/expected.hpp"
#include "iox2/bb/slice.hpp"
#include "iox2/marker.hpp"
#include "rmw/visibility_control.h"
#include "rmw_iceoryx2_cxx/impl/common/error.hpp"
#include "rmw_iceoryx2_cxx/impl/message/message_info_header.hpp"
#include "rmw_iceoryx2_cxx/impl/middleware/iceoryx2.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/node.hpp"
#include "rosidl_runtime_c/service_type_support_struct.h"

namespace rmw::iox2
{

using ServicePayload = ::iox2::bb::Slice<::iox2::CustomPayloadMarker>;
using ServiceUserHeader = ::rmw_iceoryx2_interoperability::MessageInfoHeader;
using RequestResponseService = Iceoryx2::InterProcess::RequestResponseService<ServicePayload, ServiceUserHeader>;

/// @brief Open the request-response service of a ROS service, or create it for an endpoint
/// @param[in] node The node of the endpoint
/// @param[in] service_name Name of the request-response service
/// @param[in] type_support Type support of the ROS service
/// @return The request-response service
RMW_PUBLIC auto open_or_create_service(Node& node,
                                       const Iceoryx2::ServiceName& service_name,
                                       const rosidl_service_type_support_t* type_support)
    -> ::iox2::bb::Expected<RequestResponseService, ServiceError>;

} // namespace rmw::iox2

#endif // RMW_IOX2_RUNTIME_SERVICE_HPP_
