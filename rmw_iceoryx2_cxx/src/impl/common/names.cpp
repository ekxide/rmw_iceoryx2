// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/common/names.hpp"


#include <cstring>

#include <unistd.h>

namespace rmw::iox2::names
{

std::string context(const uint32_t context_id) {
    return "ros2://context/" + std::to_string(context_id);
}

std::string node(const uint32_t context_id, const char* name, const char* node_namespace, const char* enclave) {
    auto full_name = "ros2://context/" + std::to_string(context_id) + "/nodes/";
    if (node_namespace && node_namespace[0] != '\0') {
        full_name += std::string(node_namespace) + "/";
    }
    full_name += std::string(name);
    if (enclave && enclave[0] != '\0' && std::strcmp(enclave, "/") != 0) {
        full_name += std::string("?enclave=") + enclave;
    }
    return full_name;
}

std::string node_identity(const ::iox2::UniqueNodeId& node_id) {
    return "ros2://nodes/" + std::to_string(node_id.value_high()) + "/" + std::to_string(node_id.value_low());
}

std::string topic(const char* topic, const std::string& type) {
    return "ros2://topics" + std::string(topic) + TYPE_MARKER + type;
}

std::string graph() {
    return "ros2://graph";
}

std::string service(const char* service) {
    return "ros2://services" + std::string(service);
}

std::string service_responses(const char* service) {
    return names::service(service) + ":responses";
}

} // namespace rmw::iox2::names
