// Copyright (c) 2026 by Mykhaylo Marfeychuk All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

#include "rmw_iceoryx2_cxx/impl/runtime/events.hpp"

#include "rmw_iceoryx2_cxx/impl/common/create.hpp"
#include "rmw_iceoryx2_cxx/impl/common/error_message.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

namespace rmw::iox2
{

auto Events::gid_of(const ::iox2::bb::Optional<::iox2::RawIdType>& raw_id) -> Gid {
    Gid gid{};
    if (raw_id.has_value()) {
        std::copy_n(raw_id.value().unchecked_access().data(), gid.size(), gid.begin());
    }
    return gid;
}

Events::Events(Iceoryx2& iox2, std::shared_ptr<GraphChangeHandler> graph_change_handler, ListMatched list_matched)
    : m_iox2{iox2}
    , m_graph_change_handler{std::move(graph_change_handler)}
    , m_list_matched{std::move(list_matched)} {
}

auto Events::listens_to_graph(rmw_event_type_t event_type) -> bool {
    return event_type == RMW_EVENT_PUBLICATION_MATCHED || event_type == RMW_EVENT_SUBSCRIPTION_MATCHED;
}

auto Events::listen(rmw_event_type_t event_type) -> ::iox2::bb::Expected<void, ErrorType> {
    using ::iox2::bb::err;

    if (event_type == RMW_EVENT_MESSAGE_LOST) {
        m_counts_lost.store(true, std::memory_order_relaxed);
    }
    if (!listens_to_graph(event_type)) {
        return {};
    }
    std::lock_guard<std::mutex> lock{m_mutex};
    if (m_graph_guard_condition.has_value()) {
        return {};
    }
    if (!create_in_place(m_graph_guard_condition, m_iox2.get()).has_value()) {
        RMW_IOX2_CHAIN_ERROR_MSG("failed to create the graph listener of the events");
        return err(ErrorType::GUARD_CONDITION_CREATION_FAILURE);
    }
    m_matched = m_list_matched();
    return {};
}

void Events::update_matched() {
    if (m_graph_guard_condition->drain()) {
        m_matched = m_list_matched();
    }
}

auto Events::take(rmw_event_type_t event_type, void* event_info) -> bool {
    std::lock_guard<std::mutex> lock{m_mutex};
    switch (event_type) {
    case RMW_EVENT_PUBLICATION_MATCHED:
    case RMW_EVENT_SUBSCRIPTION_MATCHED: {
        update_matched();
        auto& status = *static_cast<rmw_matched_status_t*>(event_info);
        const auto added = static_cast<size_t>(std::count_if(
            m_matched.begin(), m_matched.end(), [this](const Gid& gid) { return m_taken.count(gid) == 0; }));
        m_total_count += added;
        status.total_count = m_total_count;
        status.total_count_change = added;
        status.current_count = m_matched.size();
        status.current_count_change = static_cast<int32_t>(m_matched.size()) - static_cast<int32_t>(m_taken.size());
        m_taken = m_matched;
        return true;
    }
    case RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE:
    case RMW_EVENT_OFFERED_QOS_INCOMPATIBLE:
        *static_cast<rmw_qos_incompatible_event_status_t*>(event_info) = {};
        return true;
    case RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE:
    case RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE:
        *static_cast<rmw_incompatible_type_status_t*>(event_info) = {};
        return true;
    case RMW_EVENT_MESSAGE_LOST: {
        auto& status = *static_cast<rmw_message_lost_status_t*>(event_info);
        status.total_count = m_lost;
        status.total_count_change = m_lost - m_lost_taken;
        m_lost_taken = m_lost;
        return true;
    }
    default:
        return false;
    }
}

auto Events::is_ready(rmw_event_type_t event_type) -> bool {
    std::lock_guard<std::mutex> lock{m_mutex};
    switch (event_type) {
    case RMW_EVENT_PUBLICATION_MATCHED:
    case RMW_EVENT_SUBSCRIPTION_MATCHED:
        update_matched();
        return m_matched != m_taken;
    case RMW_EVENT_MESSAGE_LOST:
        return m_lost != m_lost_taken;
    default:
        return false;
    }
}

auto Events::guard_condition() -> GuardCondition& {
    return m_graph_guard_condition.value();
}

auto Events::set_callback(rmw_event_type_t event_type, rmw_event_callback_t callback, const void* user_data)
    -> ::iox2::bb::Expected<void, ErrorType> {
    switch (event_type) {
    case RMW_EVENT_PUBLICATION_MATCHED:
    case RMW_EVENT_SUBSCRIPTION_MATCHED: {
        std::lock_guard<std::mutex> callback_lock{m_callback_mutex};
        m_callback.reset();
        if (callback == nullptr) {
            return {};
        }
        {
            std::lock_guard<std::mutex> lock{m_mutex};
            if (!m_notifies) {
                m_notifies = true;
                m_notified = m_taken;
            }
        }
        auto count_changes = [this]() -> uint64_t {
            std::lock_guard<std::mutex> lock{m_mutex};
            auto matched = m_list_matched();
            std::set<Gid> changes;
            std::set_symmetric_difference(m_notified.begin(),
                                          m_notified.end(),
                                          matched.begin(),
                                          matched.end(),
                                          std::inserter(changes, changes.end()));
            m_notified = std::move(matched);
            return changes.size();
        };
        auto notify = [count_changes, callback, user_data] {
            if (auto count = count_changes(); count > 0) {
                callback(user_data, count);
            }
        };
        m_callback.emplace(m_graph_change_handler->register_callback(notify));
        notify();
        return {};
    }
    case RMW_EVENT_MESSAGE_LOST: {
        std::lock_guard<std::mutex> callback_lock{m_callback_mutex};
        m_lost_callback = callback;
        m_lost_user_data = user_data;
        notify_lost();
        return {};
    }
    default:
        return {};
    }
}

void Events::count_lost(const Gid& publisher, uint64_t sequence_number) {
    {
        std::lock_guard<std::mutex> lock{m_mutex};
        auto [entry, inserted] = m_sequence_numbers.try_emplace(publisher, sequence_number);
        if (inserted) {
            const auto matched = m_list_matched();
            for (auto it = m_sequence_numbers.begin(); it != m_sequence_numbers.end();) {
                it = matched.count(it->first) == 0 ? m_sequence_numbers.erase(it) : std::next(it);
            }
            return;
        }
        const auto previous = std::exchange(entry->second, sequence_number);
        if (sequence_number <= previous + 1) {
            return;
        }
        m_lost += sequence_number - previous - 1;
    }
    std::lock_guard<std::mutex> callback_lock{m_callback_mutex};
    notify_lost();
}

auto Events::counts_lost() const -> bool {
    return m_counts_lost.load(std::memory_order_relaxed);
}

void Events::notify_lost() {
    if (m_lost_callback == nullptr) {
        return;
    }
    uint64_t lost{0};
    {
        std::lock_guard<std::mutex> lock{m_mutex};
        lost = m_lost - std::max(m_lost_notified, m_lost_taken);
        m_lost_notified = m_lost;
    }
    if (lost > 0) {
        m_lost_callback(m_lost_user_data, lost);
    }
}

} // namespace rmw::iox2
