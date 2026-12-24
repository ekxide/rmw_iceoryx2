// Copyright (c) 2026 by Ekxide IO GmbH All rights reserved.
//
// This program and the accompanying materials are made available under the
// terms of the Apache Software License 2.0 which is available at
// https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
// which is available at https://opensource.org/licenses/MIT.
//
// SPDX-License-Identifier: Apache-2.0 OR MIT

use std::ffi::c_void;
use std::time::{SystemTime, UNIX_EPOCH};

use iceoryx2::prelude::*;
use rmw_iceoryx2_benchmark_msgs::msg::rmw::Sample;
use rosidl_runtime_rs::RmwMessage;

pub use rmw_iceoryx2_interoperability::MessageInfoHeader;

pub mod options;
pub mod stats;

pub const SERVICE_NAME: &str =
    "ros2://topics/benchmark?type=rmw_iceoryx2_benchmark_msgs/msg/Sample";

/// System-time nanoseconds since the Unix epoch, matching the clock `rmw_iceoryx2` stamps into
/// `MessageInfoHeader::source_timestamp` (`rcutils_system_time_now`).
pub fn system_time_nanos() -> i64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_nanos() as i64)
        .unwrap_or(0)
}

// Same memory layout as the rosidl-generated struct, carrying the rosidl type name so it
// matches the identity rmw_iceoryx2 stamps on the iceoryx2 service.
#[repr(transparent)]
#[derive(Debug)]
pub struct Payload(pub Sample);

unsafe impl ZeroCopySend for Payload {
    unsafe fn type_name() -> &'static str {
        <Sample as RmwMessage>::TYPE_NAME
    }
}

/// Type hash of `Sample`, as stored in the `ros.type_hash` service attribute.
pub fn type_hash() -> String {
    unsafe { rmw_iceoryx2_interoperability::type_hash(Sample::get_type_support() as *const c_void) }
}
