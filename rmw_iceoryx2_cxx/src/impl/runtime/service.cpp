// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/service.hpp"

#include "iox2/bb/into.hpp"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/message/introspection.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/payload_layout.hpp"

#include <utility>

namespace rmw::iox2
{

auto open_or_create_service(Node& node,
                            const Iceoryx2::ServiceName& service_name,
                            const rosidl_service_type_support_t* type_support)
    -> ::iox2::bb::Expected<RequestResponseService, ServiceError> {
    using ::iox2::bb::err;

    const auto type_hash = ::rmw::iox2::service_type_hash(type_support);
    if (!type_hash.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("the type support provides no type hash");
        return err(ServiceError::ATTRIBUTE_DEFINITION_FAILURE);
    }
    auto attributes = TryConvert<::iox2::AttributeVerifier>::from(type_hash.value());
    if (!attributes.has_value()) {
        return err(ServiceError::ATTRIBUTE_DEFINITION_FAILURE);
    }

    const auto& options = node.context().options();
    auto service = node.iox2().open_or_create_request_response_service<ServicePayload, ServiceUserHeader>(
        service_name,
        ::rmw::iox2::payload_type_details(type_support->request_typesupport),
        ::rmw::iox2::payload_type_details(type_support->response_typesupport),
        RequestResponseLimits{}.max_nodes(options.max_nodes_per_service.value_or(DEFAULT_MAX_NODES_PER_SERVICE)),
        attributes.value());
    if (!service.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(service.error()));
        return err(ServiceError::SERVICE_CREATION_FAILURE);
    }
    return std::move(service.value());
}

} // namespace rmw::iox2
