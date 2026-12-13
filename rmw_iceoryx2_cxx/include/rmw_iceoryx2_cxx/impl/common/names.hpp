// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#ifndef RMW_IOX2_SERVICE_NAMES_HPP_
#define RMW_IOX2_SERVICE_NAMES_HPP_

#include "iox2/unique_node_id.hpp"
#include "rmw/visibility_control.h"

#include <cstdint>
#include <string>

namespace rmw::iox2::names
{

constexpr const char* TYPE_MARKER = "?type=";

RMW_PUBLIC
std::string context(const uint32_t context_id);

RMW_PUBLIC
std::string node(const uint32_t context_id, const char* name, const char* node_namespace, const char* enclave = "/");

RMW_PUBLIC
std::string node_identity(const ::iox2::UniqueNodeId& node_id);

RMW_PUBLIC
std::string topic(const char* topic, const std::string& type);

RMW_PUBLIC
std::string graph();

RMW_PUBLIC
std::string service(const char* service);

RMW_PUBLIC
std::string service_responses(const char* service);

} // namespace rmw::iox2::names

#endif // RMW_IOX2_SERVICE_NAMES_HPP_
