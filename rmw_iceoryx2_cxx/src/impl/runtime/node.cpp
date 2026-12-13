// Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/node.hpp"

#include "iox2/bb/into.hpp"
#include "rmw_iceoryx2_cxx/impl/common/attributes.hpp"
#include "rmw_iceoryx2_cxx/impl/common/create.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"
#include "rmw_iceoryx2_cxx/impl/common/names.hpp"

namespace rmw::iox2
{

Node::Node(CreationLock,
           ::iox2::bb::Optional<ErrorType>& error,
           Context& context,
           const char* name,
           const char* node_namespace,
           const char* enclave)
    : m_context{context}
    , m_name{name} {
    using ::rmw::iox2::create_in_place;
    namespace attributes = rmw::iox2::attributes;
    namespace names = rmw::iox2::names;

    if (auto result = create_in_place<Iceoryx2>(
            m_iox2, names::node(context.id(), name, node_namespace, enclave), context.iox2().ipc().config().to_owned());
        !result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to create Handle");
        error.emplace(ErrorType::HANDLE_CREATION_FAILURE);
        return;
    }

    if (auto result = create_in_place<GraphGuardCondition>(m_graph_guard_condition, m_iox2.value());
        !result.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to create GuardCondition");
        error.emplace(ErrorType::GRAPH_GUARD_CONDITION_CREATION_FAILURE);
        return;
    }

    auto identity = attributes::NodeIdentity::encode(name, node_namespace, enclave);
    if (!identity.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to define the node identity attributes on AttributeSpecifier");
        error.emplace(ErrorType::IDENTITY_CREATION_FAILURE);
        return;
    }
    auto identity_service =
        m_iox2.value()
            .service_builder<Iceoryx2::ServiceType::Ipc>(names::node_identity(m_iox2.value().ipc().id()))
            .event()
            .max_notifiers(1)
            .max_listeners(1)
            .max_nodes(1)
            .create_with_attributes(identity.value());
    if (!identity_service.has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG(::iox2::bb::into<const char*>(identity_service.error()));
        error.emplace(ErrorType::IDENTITY_CREATION_FAILURE);
        return;
    }
    m_identity.emplace(std::move(identity_service.value()));
}

auto Node::name() const -> const std::string& {
    return m_name;
}

auto Node::iox2() -> Iceoryx2& {
    return m_iox2.value();
}

auto Node::context() -> Context& {
    return m_context.get();
}

auto Node::graph_guard_condition() -> GuardCondition& {
    return m_graph_guard_condition.value();
}

} // namespace rmw::iox2
