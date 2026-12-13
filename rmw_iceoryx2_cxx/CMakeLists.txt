# Copyright (c) 2024 by Ekxide IO GmbH All rights reserved.
#
# This program and the accompanying materials are made available under the
# terms of the Apache Software License 2.0 which is available at
# https://www.apache.org/licenses/LICENSE-2.0, or the MIT license
# which is available at https://opensource.org/licenses/MIT.
#
# SPDX-License-Identifier: Apache-2.0 OR MIT

cmake_minimum_required(VERSION 3.22)
project(rmw_iceoryx2_cxx)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  # NOTE: Remove -Wno-unused-parameter after implementation
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

if(CODE_COVERAGE AND
  CMAKE_SYSTEM_NAME MATCHES "Linux" AND
  CMAKE_C_COMPILER_ID STREQUAL "GNU")
  message("GCov code coverage enabled")
  set(CMAKE_CXX_FLAGS "--coverage")
  set(CMAKE_EXE_LINKER_FLAGS "--coverage")
endif()

# ----------------------------------------------------------------------------
# Dependencies
# ----------------------------------------------------------------------------

find_package(ament_cmake REQUIRED)
find_package(iceoryx2-cxx REQUIRED)

set(AMENT_PACKAGES
    rcutils
    rcpputils
    rmw
    rmw_iceoryx2_interoperability
    rosidl_runtime_c
    rosidl_runtime_cpp
    rosidl_typesupport_cpp
    rosidl_typesupport_introspection_c
    rosidl_typesupport_introspection_cpp
    rosidl_typesupport_fastrtps_c
    rosidl_typesupport_fastrtps_cpp
    fastcdr
)
foreach(package ${AMENT_PACKAGES})
    find_package(${package} REQUIRED)
endforeach()

# ----------------------------------------------------------------------------
# Library
# ----------------------------------------------------------------------------

add_library(${PROJECT_NAME} SHARED
  src/impl/common/names.cpp
  src/impl/common/attributes.cpp
  src/impl/qos/diagnostics.cpp
  src/impl/qos/matching.cpp
  src/impl/qos/port_name.cpp
  src/impl/message/introspection.cpp
  src/impl/message/typesupport.cpp
  src/impl/middleware/iceoryx2.cpp
  src/impl/runtime/callback_thread.cpp
  src/impl/runtime/client.cpp
  src/impl/runtime/context.cpp
  src/impl/runtime/events.cpp
  src/impl/runtime/graph.cpp
  src/impl/runtime/graph_change_handler.cpp
  src/impl/runtime/guard_condition.cpp
  src/impl/runtime/node.cpp
  src/impl/runtime/payload_layout.cpp
  src/impl/runtime/publisher.cpp
  src/impl/runtime/server.cpp
  src/impl/runtime/service.cpp
  src/impl/runtime/subscriber.cpp
  src/impl/runtime/topic.cpp
  src/impl/runtime/waitset.cpp

  src/rmw/client.cpp
  src/rmw/event.cpp
  src/rmw/feature.cpp
  src/rmw/gid.cpp
  src/rmw/graph.cpp
  src/rmw/guard_condition.cpp
  src/rmw/identifier.cpp
  src/rmw/init.cpp
  src/rmw/logging.cpp
  src/rmw/node.cpp
  src/rmw/publisher.cpp
  src/rmw/qos.cpp
  src/rmw/serialize.cpp
  src/rmw/service.cpp
  src/rmw/subscription.cpp
  src/rmw/waitset.cpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${rmw_iceoryx2_interoperability_INCLUDE_DIRS}
)

# Manual linking required as iceoryx2 is not an ament package
target_link_libraries(${PROJECT_NAME} PUBLIC
  iceoryx2-cxx::static-lib-cxx
)

# ----------------------------------------------------------------------------
# Install
# ----------------------------------------------------------------------------

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  EXPORT ${PROJECT_NAME}Targets
  DESTINATION share/${PROJECT_NAME}/cmake
  NAMESPACE ${PROJECT_NAME}::
)

# ----------------------------------------------------------------------------
# RMW Registration
# ----------------------------------------------------------------------------

configure_rmw_library(${PROJECT_NAME})
register_rmw_implementation(
  "c:rosidl_typesupport_fastrtps_c:rosidl_typesupport_introspection_c;"
  "cpp:rosidl_typesupport_fastrtps_cpp:rosidl_typesupport_introspection_cpp"
)

# ----------------------------------------------------------------------------
# Package
# ----------------------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)

  # disabled because alternative copyright check utilized
  set(ament_cmake_copyright_FOUND TRUE)
  # disabled because clang-format and clang-tidy preferred
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  # disabled because <package format="3"> not supported
  set(ament_cmake_xmllint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

  ament_add_gtest(test_rmw_iceoryx2_cxx
    test/testing/base.cpp
    test/test_impl_callback_thread.cpp
    test/test_impl_context.cpp
    test/test_impl_guard_condition.cpp
    test/test_impl_message_introspection.cpp
    test/test_impl_node.cpp
    test/test_impl_publisher.cpp
    test/test_impl_qos.cpp
    test/test_impl_sample_registry.cpp
    test/test_impl_subscriber.cpp
    test/test_impl_waitset.cpp
    test/test_rmw_allocator.cpp
    test/test_rmw_callbacks.cpp
    test/test_rmw_client.cpp
    test/test_rmw_event.cpp
    test/test_rmw_feature.cpp
    test/test_rmw_gid.cpp
    test/test_rmw_graph.cpp
    test/test_rmw_guard_condition.cpp
    test/test_rmw_init.cpp
    test/test_rmw_logging.cpp
    test/test_rmw_node.cpp
    test/test_rmw_publisher.cpp
    test/test_rmw_qos.cpp
    test/test_rmw_request_response.cpp
    test/test_rmw_serialize.cpp
    test/test_rmw_service.cpp
    test/test_rmw_subscription.cpp
    test/test_rmw_publish_subscribe.cpp
    test/test_rmw_waitset.cpp
  )
  find_package(rmw_iceoryx2_cxx_test_msgs REQUIRED)
  target_link_libraries(test_rmw_iceoryx2_cxx
    ${PROJECT_NAME}
    rmw_iceoryx2_cxx_test_msgs::rmw_iceoryx2_cxx_test_msgs__rosidl_typesupport_cpp
    rmw_iceoryx2_cxx_test_msgs::rmw_iceoryx2_cxx_test_msgs__rosidl_generator_c
    rmw_iceoryx2_cxx_test_msgs::rmw_iceoryx2_cxx_test_msgs__rosidl_typesupport_c
  )

endif()

target_link_libraries(${PROJECT_NAME} PUBLIC
  rcutils::rcutils
  rcpputils::rcpputils
  rmw::rmw
  rosidl_runtime_c::rosidl_runtime_c
  rosidl_runtime_cpp::rosidl_runtime_cpp
  rosidl_typesupport_cpp::rosidl_typesupport_cpp
  rosidl_typesupport_introspection_c::rosidl_typesupport_introspection_c
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
  rosidl_typesupport_fastrtps_c::rosidl_typesupport_fastrtps_c
  rosidl_typesupport_fastrtps_cpp::rosidl_typesupport_fastrtps_cpp
  fastcdr
)
# iceoryx2-cxx is linked publicly, so consumers have to find it as well
ament_export_dependencies(${AMENT_PACKAGES} iceoryx2-cxx)
ament_export_targets(${PROJECT_NAME}Targets)

ament_package()
