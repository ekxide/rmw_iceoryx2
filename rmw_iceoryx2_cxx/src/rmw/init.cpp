// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw/init.h"
#include "rcpputils/scope_exit.hpp"
#include "rmw/enclave.h"
#include "rmw/init_options.h"
#include "rmw/ret_types.h"
#include "rmw_iceoryx2_cxx/impl/common/allocator.hpp"
#include "rmw_iceoryx2_cxx/impl/common/create.hpp"
#include "rmw_iceoryx2_cxx/impl/common/ensure.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/log.hpp"
#include "rmw_iceoryx2_cxx/impl/qos/matching.hpp"
#include "rmw_iceoryx2_cxx/impl/runtime/context.hpp"
#include "rmw_iceoryx2_cxx/rmw/identifier.hpp"

#include <charconv>
#include <cstdlib>
#include <cstring>
#include <system_error>

namespace
{

/// Reads `name` from the environment. Empty or unset leaves `out` unchanged.
/// Any non-numeric / out-of-range value is reported via the error chain.
auto parse_size_env(const char* name, ::iox2::bb::Optional<size_t>& out) -> rmw_ret_t {
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0') {
        return RMW_RET_OK;
    }

    const char* end = raw + std::strlen(raw);
    size_t value = 0;
    auto result = std::from_chars(raw, end, value);
    if (result.ec != std::errc{} || result.ptr != end) {
        RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
            "%s has invalid value '%s'; expected a non-negative integer", name, raw);
        return RMW_RET_INVALID_ARGUMENT;
    }
    out = value;

    return RMW_RET_OK;
}

} // namespace

extern "C" {

rmw_ret_t rmw_init_options_init(rmw_init_options_t* init_options, rcutils_allocator_t allocator) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(&allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_INITIALIZED(init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_INITIALIZED(init_options, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using rmw::iox2::allocate;
    using rmw::iox2::construct;
    using rmw::iox2::deallocate;

    auto qos_matching_mode = ::rmw::iox2::QosMatchingMode::ROS;
    if (auto result = ::rmw::iox2::parse_qos_matching_env(qos_matching_mode); result != RMW_RET_OK) {
        return result;
    }
    ::iox2::bb::Optional<size_t> max_publishers_per_topic;
    if (auto result = parse_size_env("RMW_IOX2_MAX_PUBLISHERS_PER_TOPIC", max_publishers_per_topic);
        result != RMW_RET_OK) {
        return result;
    }
    ::iox2::bb::Optional<size_t> max_subscribers_per_topic;
    if (auto result = parse_size_env("RMW_IOX2_MAX_SUBSCRIBERS_PER_TOPIC", max_subscribers_per_topic);
        result != RMW_RET_OK) {
        return result;
    }
    ::iox2::bb::Optional<size_t> max_nodes_per_service;
    if (auto result = parse_size_env("RMW_IOX2_MAX_NODES_PER_SERVICE", max_nodes_per_service); result != RMW_RET_OK) {
        return result;
    }
    ::iox2::bb::Optional<size_t> max_depth_per_topic;
    if (auto result = parse_size_env("RMW_IOX2_MAX_DEPTH_PER_TOPIC", max_depth_per_topic); result != RMW_RET_OK) {
        return result;
    }

    auto impl_ptr = allocate<rmw_init_options_impl_s>();
    if (!impl_ptr.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for rmw_init_options_impl_s");
        return RMW_RET_BAD_ALLOC;
    }
    if (!construct<rmw_init_options_impl_s>(impl_ptr.value()).has_value()) {
        deallocate(impl_ptr.value());
        RMW_IOX2_CHAIN_ERROR_MSG("failed to construct rmw_init_options_impl_s");
        return RMW_RET_ERROR;
    }

    impl_ptr.value()->qos_matching_mode = qos_matching_mode;
    impl_ptr.value()->max_publishers_per_topic = max_publishers_per_topic;
    impl_ptr.value()->max_subscribers_per_topic = max_subscribers_per_topic;
    impl_ptr.value()->max_nodes_per_service = max_nodes_per_service;
    impl_ptr.value()->max_depth_per_topic = max_depth_per_topic;

    init_options->implementation_identifier = rmw_get_implementation_identifier();
    init_options->allocator = allocator;
    init_options->instance_id = 0;
    init_options->domain_id = RMW_DEFAULT_DOMAIN_ID;
    init_options->enclave = nullptr;
    init_options->impl = impl_ptr.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_init_options_copy(const rmw_init_options_t* src, rmw_init_options_t* dst) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(src, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(dst, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_INITIALIZED(src, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_INITIALIZED(dst, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(src->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using rmw::iox2::allocate;
    using rmw::iox2::construct;
    using rmw::iox2::deallocate;
    using rmw::iox2::destruct;

    auto impl_ptr = allocate<rmw_init_options_impl_s>();
    if (!impl_ptr.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for rmw_init_options_impl_s");
        return RMW_RET_BAD_ALLOC;
    }
    if (!construct<rmw_init_options_impl_s>(impl_ptr.value(), *src->impl).has_value()) {
        deallocate(impl_ptr.value());
        RMW_IOX2_CHAIN_ERROR_MSG("failed to copy-construct rmw_init_options_impl_s");
        return RMW_RET_ERROR;
    }
    auto free_impl = rcpputils::make_scope_exit([&impl_ptr]() {
        destruct<rmw_init_options_impl_s>(impl_ptr.value());
        deallocate(impl_ptr.value());
    });

    auto allocator = src->allocator;
    char* enclave = nullptr;
    if (src->enclave != nullptr) {
        if (auto result = rmw_enclave_options_copy(src->enclave, &allocator, &enclave); result != RMW_RET_OK) {
            return result;
        }
    }
    auto free_enclave = rcpputils::make_scope_exit([&enclave, &allocator]() {
        if (enclave != nullptr) {
            (void)rmw_enclave_options_fini(enclave, &allocator);
        }
    });

    auto security_options = rmw_get_zero_initialized_security_options();
    if (auto result = rmw_security_options_copy(&src->security_options, &allocator, &security_options);
        result != RMW_RET_OK) {
        return result;
    }
    auto free_security_options = rcpputils::make_scope_exit(
        [&security_options, &allocator]() { (void)rmw_security_options_fini(&security_options, &allocator); });

    auto discovery_options = rmw_get_zero_initialized_discovery_options();
    if (auto result = rmw_discovery_options_copy(&src->discovery_options, &allocator, &discovery_options);
        result != RMW_RET_OK) {
        return result;
    }

    free_security_options.cancel();
    free_enclave.cancel();
    free_impl.cancel();

    *dst = *src;
    dst->impl = impl_ptr.value();
    dst->enclave = enclave;
    dst->security_options = security_options;
    dst->discovery_options = discovery_options;

    return RMW_RET_OK;
}

rmw_ret_t rmw_init_options_fini(rmw_init_options_t* rmw_init_options) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_VALID_ALLOCATOR(&rmw_init_options->allocator, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_ZERO_INITIALIZED(rmw_init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_init_options->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    using rmw::iox2::deallocate;
    using rmw::iox2::destruct;

    if (rmw_init_options->enclave != nullptr) {
        (void)rmw_enclave_options_fini(rmw_init_options->enclave, &rmw_init_options->allocator);
    }
    auto result = rmw_security_options_fini(&rmw_init_options->security_options, &rmw_init_options->allocator);
    if (auto discovery_result = rmw_discovery_options_fini(&rmw_init_options->discovery_options);
        discovery_result != RMW_RET_OK) {
        result = discovery_result;
    }
    if (rmw_init_options->impl != nullptr) {
        destruct<rmw_init_options_impl_s>(rmw_init_options->impl);
        deallocate(rmw_init_options->impl);
    }

    *rmw_init_options = rmw_get_zero_initialized_init_options();

    return result;
}

rmw_ret_t rmw_init(const rmw_init_options_t* rmw_init_options, rmw_context_t* context) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_NULL(context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_ZERO_INITIALIZED(rmw_init_options, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_init_options->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_NOT_NULL(rmw_init_options->enclave, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_ZERO_INITIALIZED(context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_INITIALIZED(context, RMW_RET_INVALID_ARGUMENT);

    // Implementation -------------------------------------------------------------------------------
    using rmw::iox2::allocate;
    using rmw::iox2::construct;
    using rmw::iox2::create_in_place;
    using rmw::iox2::deallocate;
    using rmw::iox2::destruct;

    if (rmw_init_options->security_options.enforce_security == RMW_SECURITY_ENFORCEMENT_ENFORCE) {
        RMW_IOX2_CHAIN_ERROR_MSG_WITH_FORMAT_STRING(
            "cannot enforce security for the enclave '%s': rmw_iceoryx2_cxx does not support it",
            rmw_init_options->enclave);
        return RMW_RET_ERROR;
    }
    if (rmw_init_options->security_options.security_root_path != nullptr) {
        RMW_IOX2_LOG_WARN("cannot apply security for the enclave '%s': rmw_iceoryx2_cxx does not support it",
                          rmw_init_options->enclave);
    }

    auto options = rmw_get_zero_initialized_init_options();
    if (auto result = rmw_init_options_copy(rmw_init_options, &options); result != RMW_RET_OK) {
        return result;
    }
    auto free_options = rcpputils::make_scope_exit([&options]() { (void)rmw_init_options_fini(&options); });

    auto ptr = allocate<rmw_context_impl_s>();
    if (!ptr.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to allocate memory for rmw_context_impl_s");
        return RMW_RET_ERROR;
    }

    const size_t domain_id =
        options.domain_id == RMW_DEFAULT_DOMAIN_ID ? ::rmw::iox2::DEFAULT_DOMAIN_ID : options.domain_id;
    if (!create_in_place<rmw_context_impl_s>(ptr.value(), options.instance_id, domain_id, *options.impl).has_value()) {
        destruct<rmw_context_impl_s>(ptr.value());
        deallocate(ptr.value());
        RMW_IOX2_CHAIN_ERROR_MSG("failed to construct rmw_context_impl_s");
        return RMW_RET_ERROR;
    }

    free_options.cancel();
    context->instance_id = options.instance_id;
    context->actual_domain_id = domain_id;
    context->implementation_identifier = rmw_get_implementation_identifier();
    context->options = options;
    context->impl = ptr.value();

    return RMW_RET_OK;
}

rmw_ret_t rmw_shutdown(rmw_context_t* rmw_context) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_ZERO_INITIALIZED(rmw_context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_context->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);

    // Implementation -------------------------------------------------------------------------------
    if (rmw_context->impl != nullptr) {
        rmw_context->impl->shutdown();
    }

    return RMW_RET_OK;
}

rmw_ret_t rmw_context_fini(rmw_context_t* rmw_context) {
    // Invariants ----------------------------------------------------------------------------------
    RMW_IOX2_ENSURE_NOT_NULL(rmw_context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_NOT_ZERO_INITIALIZED(rmw_context, RMW_RET_INVALID_ARGUMENT);
    RMW_IOX2_ENSURE_IMPLEMENTATION(rmw_context->implementation_identifier, RMW_RET_INCORRECT_RMW_IMPLEMENTATION);
    RMW_IOX2_ENSURE_INITIALIZED(rmw_context, RMW_RET_INVALID_ARGUMENT);
    if (rmw_context->impl->is_valid()) {
        RMW_IOX2_CHAIN_ERROR_MSG("cannot finalize context: rmw_shutdown must be called first");
        return RMW_RET_INVALID_ARGUMENT;
    }

    // Implementation -------------------------------------------------------------------------------
    using rmw::iox2::deallocate;
    using rmw::iox2::destruct;

    destruct<rmw_context_impl_s>(rmw_context->impl);
    deallocate(rmw_context->impl);
    const auto result = rmw_init_options_fini(&rmw_context->options);
    *rmw_context = rmw_get_zero_initialized_context();

    return result;
}
}
