// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/graph.hpp"
#include "rcpputils/scope_exit.hpp"
#include "rcutils/strdup.h"
#include "rcutils/types/string_array.h"
#include "rmw/convert_rcutils_ret_to_rmw_ret.h"
#include "rmw/get_node_info_and_types.h"
#include "rmw/get_service_endpoint_info.h"
#include "rmw/get_service_names_and_types.h"
#include "rmw/get_topic_endpoint_info.h"
#include "rmw/get_topic_names_and_types.h"
#include "rmw/qos_profiles.h"
#include "rmw/ret_types.h"
#include "rmw/rmw.h"
#include "rmw/validate_full_topic_name.h"
#include "rmw/validate_namespace.h"
#include "rmw/validate_node_name.h"
#include "rmw_iceoryx2_cxx/impl/common/allocator.hpp"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/defaults.hpp"
#include "rmw_iceoryx2_cxx/impl/common/ensure.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/rmw/node.hpp"

#include <map>
#include <vector>

namespace
{

// The rmw gid is filled from an iceoryx2 unique port id (see `EndpointInfo::gid`).
// Guard the cross-library contract here.
static_assert(::iox2::UNIQUE_PORT_ID_LENGTH == RMW_GID_STORAGE_SIZE,
              "iceoryx2 unique port id length must match RMW_GID_STORAGE_SIZE");

/// @brief Initialize a string array with the given size using the provided allocator
/// @param[in,out] array The string array to initialize
/// @param[in] size The size to initialize the array with
/// @param[in] allocator The allocator to use for memory allocation
/// @return RMW_RET_OK if successful, otherwise an appropriate error code
auto init_string_array(rcutils_string_array_t* array, size_t size, rcutils_allocator_t* allocator) -> rmw_ret_t {
    auto ret = rcutils_string_array_init(array, size, allocator);
    if (ret != RCUTILS_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG(rcutils_get_error_string().str);
        return rmw_convert_rcutils_ret_to_rmw_ret(ret);
    }
    return RMW_RET_OK;
}

/// @brief Marshal discovered nodes into the rmw name/namespace (and optional
///        enclave) string arrays.
/// @param[in] nodes The discovered nodes.
/// @param[out] node_names Zero-initialized array for node names.
/// @param[out] node_namespaces Zero-initialized array for node namespaces.
/// @param[out] enclaves Zero-initialized array for enclaves, or nullptr to skip.
/// @param[in] allocator Allocator used for the arrays and their strings.
/// @return RMW_RET_OK on success, otherwise an appropriate error code.
auto fill_node_names(const std::vector<::rmw::iox2::NodeName>& nodes,
                     rcutils_string_array_t* node_names,
                     rcutils_string_array_t* node_namespaces,
                     rcutils_string_array_t* enclaves,
                     rcutils_allocator_t* allocator) -> rmw_ret_t {
    auto fail = [&](rmw_ret_t result) {
        (void)rcutils_string_array_fini(node_names);
        (void)rcutils_string_array_fini(node_namespaces);
        if (enclaves != nullptr) {
            (void)rcutils_string_array_fini(enclaves);
        }
        return result;
    };

    if (auto result = init_string_array(node_names, nodes.size(), allocator); result != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for node names");
        return result;
    }
    if (auto result = init_string_array(node_namespaces, nodes.size(), allocator); result != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for node namespaces");
        return fail(result);
    }
    if (enclaves != nullptr) {
        if (auto result = init_string_array(enclaves, nodes.size(), allocator); result != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for enclaves");
            return fail(result);
        }
    }

    size_t index = 0;
    for (const auto& node : nodes) {
        node_names->data[index] = rcutils_strdup(node.node_name.c_str(), *allocator);
        if (!node_names->data[index]) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to populate node name array");
            return fail(RMW_RET_BAD_ALLOC);
        }

        node_namespaces->data[index] = rcutils_strdup(node.node_namespace.c_str(), *allocator);
        if (!node_namespaces->data[index]) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to populate node namespace array");
            return fail(RMW_RET_BAD_ALLOC);
        }

        if (enclaves != nullptr) {
            enclaves->data[index] = rcutils_strdup(node.enclave.c_str(), *allocator);
            if (!enclaves->data[index]) {
                RMW_IOX2_CHAIN_ERROR_MSG("failed to populate enclaves array");
                return fail(RMW_RET_BAD_ALLOC);
            }
        }

        ++index;
    }

    return RMW_RET_OK;
}

/// @brief Marshal discovered endpoints into an rmw endpoint-info array.
/// @param[out] array Zero-initialized array to populate.
/// @param[in] endpoints The endpoints to copy in.
/// @param[in] endpoint_type Whether these are publishers or subscriptions.
/// @param[in] allocator Allocator used for the array and its strings.
/// @return RMW_RET_OK on success, otherwise an appropriate error code.
auto fill_endpoint_info(rmw_topic_endpoint_info_array_t* array,
                        const std::vector<::rmw::iox2::EndpointInfo>& endpoints,
                        rmw_endpoint_type_t endpoint_type,
                        rcutils_allocator_t* allocator) -> rmw_ret_t {
    using ::rmw::iox2::Convert;

    if (auto ret = rmw_topic_endpoint_info_array_init_with_size(array, endpoints.size(), allocator);
        ret != RMW_RET_OK) {
        return ret;
    }
    auto fini_on_error = rcpputils::make_scope_exit(
        [array, allocator]() { (void)rmw_topic_endpoint_info_array_fini(array, allocator); });

    for (size_t index = 0; index < endpoints.size(); ++index) {
        const auto& endpoint = endpoints[index];
        auto* info = &array->info_array[index];

        auto qos_profile = Convert<rmw_qos_profile_t>::from(endpoint.qos);
        auto ret = rmw_topic_endpoint_info_set_node_name(info, endpoint.node_name.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_node_namespace(info, endpoint.node_namespace.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_topic_type(info, endpoint.topic_type.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_topic_type_hash(info, &endpoint.type_hash);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_endpoint_type(info, endpoint_type);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_gid(info, endpoint.gid.data(), endpoint.gid.size());
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_topic_endpoint_info_set_qos_profile(info, &qos_profile);
        if (ret != RMW_RET_OK) {
            return ret;
        }
    }

    fini_on_error.cancel();
    return RMW_RET_OK;
}

/// @brief Marshal discovered servers or clients into an rmw service endpoint-info array.
/// @param[out] array Zero-initialized array to populate.
/// @param[in] endpoints The servers or clients to copy in.
/// @param[in] endpoint_type Whether these are servers or clients.
/// @param[in] allocator Allocator used for the array and its strings.
/// @return RMW_RET_OK on success, otherwise an appropriate error code.
auto fill_service_endpoint_info(rmw_service_endpoint_info_array_t* array,
                                const std::vector<::rmw::iox2::ServiceEndpointInfo>& endpoints,
                                rmw_endpoint_type_t endpoint_type,
                                rcutils_allocator_t* allocator) -> rmw_ret_t {
    using ::rmw::iox2::Convert;

    if (auto ret = rmw_service_endpoint_info_array_init_with_size(array, endpoints.size(), allocator);
        ret != RMW_RET_OK) {
        return ret;
    }
    auto fini_on_error = rcpputils::make_scope_exit(
        [array, allocator]() { (void)rmw_service_endpoint_info_array_fini(array, allocator); });

    for (size_t index = 0; index < endpoints.size(); ++index) {
        const auto& endpoint = endpoints[index];
        auto* info = &array->info_array[index];

        auto qos_profile =
            endpoint.qos.has_value() ? Convert<rmw_qos_profile_t>::from(endpoint.qos.value()) : rmw_qos_profile_unknown;
        auto ret = rmw_service_endpoint_info_set_node_name(info, endpoint.node_name.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_node_namespace(info, endpoint.node_namespace.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_service_type(info, endpoint.service_type.c_str(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_service_type_hash(info, &endpoint.type_hash);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_endpoint_type(info, endpoint_type);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_endpoint_count(info, 1);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_gids(info, endpoint.gid.data(), 1, endpoint.gid.size(), allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
        ret = rmw_service_endpoint_info_set_qos_profiles(info, &qos_profile, 1, allocator);
        if (ret != RMW_RET_OK) {
            return ret;
        }
    }

    fini_on_error.cancel();
    return RMW_RET_OK;
}

/// @brief Marshal discovered topics into an rmw names-and-types collection.
/// @param[out] names_and_types Zero-initialized collection to populate.
/// @param[in] topics The topics to copy in, one entry per name and type.
/// @param[in] allocator Allocator used for the collection and its strings.
/// @return RMW_RET_OK on success, otherwise an appropriate error code.
auto fill_names_and_types(rmw_names_and_types_t* names_and_types,
                          const std::vector<::rmw::iox2::TopicInfo>& topics,
                          rcutils_allocator_t* allocator) -> rmw_ret_t {
    std::map<std::string, std::vector<std::string>> types_by_name{};
    for (const auto& topic : topics) {
        types_by_name[topic.name].push_back(topic.type);
    }

    auto init_result = rmw_names_and_types_init(names_and_types, types_by_name.size(), allocator);
    if (init_result != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG(rcutils_get_error_string().str);
        return init_result;
    }

    auto fail = [&](rmw_ret_t result) {
        (void)rmw_names_and_types_fini(names_and_types);
        return result;
    };

    size_t index = 0;
    for (const auto& [name, types] : types_by_name) {
        names_and_types->names.data[index] = rcutils_strdup(name.c_str(), *allocator);
        if (!names_and_types->names.data[index]) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for topic name");
            return fail(RMW_RET_BAD_ALLOC);
        }

        if (auto result = init_string_array(&names_and_types->types[index], types.size(), allocator);
            result != RMW_RET_OK) {
            RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for topic types");
            return fail(result);
        }
        for (size_t type_index = 0; type_index < types.size(); ++type_index) {
            names_and_types->types[index].data[type_index] = rcutils_strdup(types[type_index].c_str(), *allocator);
            if (!names_and_types->types[index].data[type_index]) {
                RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for topic type");
                return fail(RMW_RET_BAD_ALLOC);
            }
        }

        ++index;
    }

    return RMW_RET_OK;
}

/// @brief The graph as seen by a node.
auto graph_of(const rmw_node_t* rmw_node) -> ::iox2::bb::Optional<::rmw::iox2::Graph> {
    auto node_data = ::rmw::iox2::unsafe_cast<::rmw::iox2::NodeData*>(rmw_node->data);
    if (!node_data.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get NodeImpl");
        return ::iox2::bb::NULLOPT;
    }
    return ::rmw::iox2::Graph{node_data.value()->node.value()};
}

} // namespace

extern "C" {

// Nodes ==========================================================================================================

rmw_ret_t rmw_get_node_names(const rmw_node_t* rmw_node,
                             rcutils_string_array_t* node_names,
                             rcutils_string_array_t* node_namespaces) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(node_names, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_STRING_ARRAY(*node_names, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespaces, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_STRING_ARRAY(*node_namespaces, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto names_result = graph.value().node_names();
    if (!names_result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to list node names");
        return RMW_RET_ERROR;
    }

    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    return fill_node_names(names_result.value(), node_names, node_namespaces, nullptr, &allocator);
}

rmw_ret_t rmw_get_node_names_with_enclaves(const rmw_node_t* rmw_node,
                                           rcutils_string_array_t* node_names,
                                           rcutils_string_array_t* node_namespaces,
                                           rcutils_string_array_t* enclaves) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(node_names, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_STRING_ARRAY(*node_names, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespaces, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_STRING_ARRAY(*node_namespaces, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(enclaves, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_STRING_ARRAY(*enclaves, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto names_result = graph.value().node_names();
    if (!names_result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to list node names");
        return RMW_RET_ERROR;
    }

    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    return fill_node_names(names_result.value(), node_names, node_namespaces, enclaves, &allocator);
}

// Publishers ======================================================================================================

rmw_ret_t rmw_count_publishers(const rmw_node_t* rmw_node, const char* topic_name, size_t* count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_TOPIC_NAME(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(count, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().count_publishers(topic_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to count publishers");
        return RMW_RET_ERROR;
    }
    *count = result.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_get_publisher_names_and_types_by_node(const rmw_node_t* rmw_node,
                                                    rcutils_allocator_t* allocator,
                                                    const char* node_name,
                                                    const char* node_namespace,
                                                    bool no_demangle,
                                                    rmw_names_and_types_t* topic_names_and_types) {
    (void)no_demangle; // not used

    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NODE_NAME(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NAMESPACE(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(topic_names_and_types, RMW_RET_INVALID_ARGUMENT);
    // A zero-initialized `rmw_names_and_types_t` has `types == NULL`, which is how
    // callers pass it; validate that form rather than dereferencing `types`.
    if (rmw_names_and_types_check_zero(topic_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("topic_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().publishers_by_node(node_name, node_namespace);
    if (!result.has_value()) {
        if (result.error() == ::rmw::iox2::GraphError::NODE_NOT_FOUND) {
            RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
                "node %s in namespace %s does not exist", node_name, node_namespace);
            return RMW_RET_NODE_NAME_NON_EXISTENT;
        }
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get publisher names and types by node");
        return RMW_RET_ERROR;
    }

    return fill_names_and_types(topic_names_and_types, result.value(), allocator);
}

rmw_ret_t rmw_get_publishers_info_by_topic(const rmw_node_t* rmw_node,
                                           rcutils_allocator_t* allocator,
                                           const char* topic_name,
                                           bool no_mangle,
                                           rmw_topic_endpoint_info_array_t* publishers_info) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(publishers_info, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    if (rmw_topic_endpoint_info_array_check_zero(publishers_info) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("publishers_info is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().publishers_info(topic_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get publishers info");
        return RMW_RET_ERROR;
    }

    return fill_endpoint_info(publishers_info, result.value(), RMW_ENDPOINT_PUBLISHER, allocator);
}

// Subscribers ======================================================================================================

rmw_ret_t rmw_count_subscribers(const rmw_node_t* rmw_node, const char* topic_name, size_t* count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_TOPIC_NAME(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(count, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().count_subscribers(topic_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to count subscribers");
        return RMW_RET_ERROR;
    }
    *count = result.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_get_subscriber_names_and_types_by_node(const rmw_node_t* rmw_node,
                                                     rcutils_allocator_t* allocator,
                                                     const char* node_name,
                                                     const char* node_namespace,
                                                     bool no_demangle,
                                                     rmw_names_and_types_t* topic_names_and_types) {
    (void)no_demangle; // not used

    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NODE_NAME(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NAMESPACE(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(topic_names_and_types, RMW_RET_INVALID_ARGUMENT);
    // A zero-initialized `rmw_names_and_types_t` has `types == NULL`, which is how
    // callers pass it; validate that form rather than dereferencing `types`.
    if (rmw_names_and_types_check_zero(topic_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("topic_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().subscriptions_by_node(node_name, node_namespace);
    if (!result.has_value()) {
        if (result.error() == ::rmw::iox2::GraphError::NODE_NOT_FOUND) {
            RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
                "node %s in namespace %s does not exist", node_name, node_namespace);
            return RMW_RET_NODE_NAME_NON_EXISTENT;
        }
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get subscriber names and types by node");
        return RMW_RET_ERROR;
    }

    return fill_names_and_types(topic_names_and_types, result.value(), allocator);
}

rmw_ret_t rmw_get_subscriptions_info_by_topic(const rmw_node_t* rmw_node,
                                              rcutils_allocator_t* allocator,
                                              const char* topic_name,
                                              bool no_mangle,
                                              rmw_topic_endpoint_info_array_t* subscriptions_info) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(topic_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(subscriptions_info, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    if (rmw_topic_endpoint_info_array_check_zero(subscriptions_info) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("subscriptions_info is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().subscriptions_info(topic_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get subscriptions info");
        return RMW_RET_ERROR;
    }

    return fill_endpoint_info(subscriptions_info, result.value(), RMW_ENDPOINT_SUBSCRIPTION, allocator);
}

// Topics ===========================================================================================================

rmw_ret_t rmw_get_topic_names_and_types(const rmw_node_t* rmw_node,
                                        rcutils_allocator_t* allocator,
                                        bool no_demangle,
                                        rmw_names_and_types_t* topic_names_and_types) {
    // Invariants -----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(topic_names_and_types, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    // A zero-initialized `rmw_names_and_types_t` has `types == NULL`, which is how
    // callers (e.g. `ros2 topic list`) pass it; validate that form rather than
    // dereferencing `types`.
    if (rmw_names_and_types_check_zero(topic_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("topic_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto topics_result = graph.value().topic_names_and_types();
    if (!topics_result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to list topic names and types");
        return RMW_RET_ERROR;
    }
    return fill_names_and_types(topic_names_and_types, topics_result.value(), allocator);
}

// Services ==========================================================================================================

rmw_ret_t rmw_count_services(const rmw_node_t* rmw_node, const char* service_name, size_t* count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_SERVICE_NAME(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(count, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().count_servers(service_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to count servers");
        return RMW_RET_ERROR;
    }
    *count = result.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_get_service_names_and_types(const rmw_node_t* rmw_node,
                                          rcutils_allocator_t* allocator,
                                          rmw_names_and_types_t* service_names_and_types) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(service_names_and_types, RMW_RET_INVALID_ARGUMENT);
    if (rmw_names_and_types_check_zero(service_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("service_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().service_names_and_types();
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to list service names and types");
        return RMW_RET_ERROR;
    }
    return fill_names_and_types(service_names_and_types, result.value(), allocator);
}

rmw_ret_t rmw_get_service_names_and_types_by_node(const rmw_node_t* rmw_node,
                                                  rcutils_allocator_t* allocator,
                                                  const char* node_name,
                                                  const char* node_namespace,
                                                  rmw_names_and_types_t* service_names_and_types) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NODE_NAME(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NAMESPACE(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(service_names_and_types, RMW_RET_INVALID_ARGUMENT);
    if (rmw_names_and_types_check_zero(service_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("service_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().servers_by_node(node_name, node_namespace);
    if (!result.has_value()) {
        if (result.error() == ::rmw::iox2::GraphError::NODE_NOT_FOUND) {
            RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
                "node %s in namespace %s does not exist", node_name, node_namespace);
            return RMW_RET_NODE_NAME_NON_EXISTENT;
        }
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get service names and types by node");
        return RMW_RET_ERROR;
    }

    return fill_names_and_types(service_names_and_types, result.value(), allocator);
}

rmw_ret_t rmw_get_servers_info_by_service(const rmw_node_t* rmw_node,
                                          rcutils_allocator_t* allocator,
                                          const char* service_name,
                                          bool no_mangle,
                                          rmw_service_endpoint_info_array_t* servers_info) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(servers_info, RMW_RET_INVALID_ARGUMENT);
    if (rmw_service_endpoint_info_array_check_zero(servers_info) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("servers_info is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().servers_info(service_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get servers info");
        return RMW_RET_ERROR;
    }

    return fill_service_endpoint_info(servers_info, result.value(), RMW_ENDPOINT_SERVER, allocator);
}

// Clients ==========================================================================================================

rmw_ret_t rmw_count_clients(const rmw_node_t* rmw_node, const char* service_name, size_t* count) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_SERVICE_NAME(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(count, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().count_clients(service_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to count clients");
        return RMW_RET_ERROR;
    }
    *count = result.value();

    return RMW_RET_OK;
}


rmw_ret_t rmw_get_client_names_and_types_by_node(const rmw_node_t* rmw_node,
                                                 rcutils_allocator_t* allocator,
                                                 const char* node_name,
                                                 const char* node_namespace,
                                                 rmw_names_and_types_t* service_names_and_types) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NODE_NAME(node_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_NAMESPACE(node_namespace, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(service_names_and_types, RMW_RET_INVALID_ARGUMENT);
    if (rmw_names_and_types_check_zero(service_names_and_types) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("service_names_and_types is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().clients_by_node(node_name, node_namespace);
    if (!result.has_value()) {
        if (result.error() == ::rmw::iox2::GraphError::NODE_NOT_FOUND) {
            RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
                "node %s in namespace %s does not exist", node_name, node_namespace);
            return RMW_RET_NODE_NAME_NON_EXISTENT;
        }
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get client names and types by node");
        return RMW_RET_ERROR;
    }

    return fill_names_and_types(service_names_and_types, result.value(), allocator);
}

rmw_ret_t rmw_get_clients_info_by_service(const rmw_node_t* rmw_node,
                                          rcutils_allocator_t* allocator,
                                          const char* service_name,
                                          bool no_mangle,
                                          rmw_service_endpoint_info_array_t* clients_info) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_node, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_node->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(service_name, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(clients_info, RMW_RET_INVALID_ARGUMENT);
    if (rmw_service_endpoint_info_array_check_zero(clients_info) != RMW_RET_OK) {
        RMW_IOX2_CHAIN_ERROR_MSG("clients_info is not zero initialized");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    auto graph = graph_of(rmw_node);
    if (!graph.has_value()) {
        return RMW_RET_ERROR;
    }

    auto result = graph.value().clients_info(service_name);
    if (!result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to get clients info");
        return RMW_RET_ERROR;
    }

    return fill_service_endpoint_info(clients_info, result.value(), RMW_ENDPOINT_CLIENT, allocator);
}
}
