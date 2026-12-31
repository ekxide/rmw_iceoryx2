# rmw_iceoryx2 v?.?.?

## [vx.x.x](https://github.com/ekxide/rmw_iceoryx2/tree/vx.x.x)

[Full Changelog](https://github.com/ekxide/rmw_iceoryx2/compare/vx.x.x...vx.x.x)

### Features

<!--
    NOTE: Add new entries sorted by issue number to minimize the possibility of
    conflicts when merging.
-->

* Serialize/deserialized non-self-contained messages into `iceoryx2` payloads [#2](https://github.com/ekxide/rmw_iceoryx2/issues/2)
* Add support for services and clients [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Report the servers and clients of a service with their node, type and gid [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Report the type hash of each server and client of a service [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Fail to create a server or client whose type hash differs from the one of its service [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Report the QoS of each server and client of a service [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Resolve the system default QoS of a server or client [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Implement the matched events of publishers and subscriptions [#4](https://github.com/ekxide/rmw_iceoryx2/issues/4)
* Call the callbacks of the matched events [#4](https://github.com/ekxide/rmw_iceoryx2/issues/4)
* Accept the QoS incompatible events, which are never raised [#4](https://github.com/ekxide/rmw_iceoryx2/issues/4)
* Add support for QoS [#5](https://github.com/ekxide/rmw_iceoryx2/issues/2)
* Implement graph API for publish-subscribe topics [#6](https://github.com/ekxide/rmw_iceoryx2/issues/6)
* Trigger graph guard conditions when the graph changes [#6](https://github.com/ekxide/rmw_iceoryx2/issues/6)
* Add ROS 2 <-> iceoryx2 communication example [#44](https://github.com/ekxide/rmw_iceoryx2/issues/44)
* Add middleware overhead benchmarking application [#44](https://github.com/ekxide/rmw_iceoryx2/issues/44)
* Implement the missing publish-subscribe functions [#69](https://github.com/ekxide/rmw_iceoryx2/issues/69)
* Add benchmarks for the cost of rmw operations [#86](https://github.com/ekxide/rmw_iceoryx2/issues/86)
* Store self-contained requests and responses in shared memory without serializing them [#95](https://github.com/ekxide/rmw_iceoryx2/issues/95)
* Implement the new message, request and response callbacks used by events executors [#106](https://github.com/ekxide/rmw_iceoryx2/issues/106)
* Keep the ROS domains apart [#136](https://github.com/ekxide/rmw_iceoryx2/issues/136)
* Fill the reception sequence number of the message info [#169](https://github.com/ekxide/rmw_iceoryx2/issues/169)
* Report the publication and reception sequence number features as supported [#169](https://github.com/ekxide/rmw_iceoryx2/issues/169)
* Warn that security is not supported if security artifacts are provided [#190](https://github.com/ekxide/rmw_iceoryx2/issues/190)

### Bugfixes

<!--
    NOTE: Add new entries sorted by issue number to minimize the possibility of
    conflicts when merging.
-->

* Fix a crash when a client goes away while its server takes requests from several threads [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Keep a response that arrives while the client is taking [#3](https://github.com/ekxide/rmw_iceoryx2/issues/3)
* Fix memory leaks and loans kept after a failed take [#7](https://github.com/ekxide/rmw_iceoryx2/issues/7)
* Fix failing `gcc` build [#15](https://github.com/ekxide/rmw_iceoryx2/issues/15)
* Fix failing `gcc` and `clang` build on Ubuntu 22.04 [#29](https://github.com/ekxide/rmw_iceoryx2/issues/29)
* Fix non-triggered attachments not being set to `nullptr` on timeout [#36](https://github.com/ekxide/rmw_iceoryx2/issues/36)
* Delegate signal handling to `rcl` [#40](https://github.com/ekxide/rmw_iceoryx2/issues/40)
* Fix `rmw_wait` missing subscriptions and guard conditions that were ready before or during the wait [#51](https://github.com/ekxide/rmw_iceoryx2/issues/51)
* Export missing rmw functions [#55](https://github.com/ekxide/rmw_iceoryx2/issues/55)
* Publish and serialize messages with C typesupport [#57](https://github.com/ekxide/rmw_iceoryx2/issues/57)
* Skip topics that cannot be opened in the per-node graph queries [#62](https://github.com/ekxide/rmw_iceoryx2/issues/62)
* Report endpoints of unknown nodes with placeholder names [#63](https://github.com/ekxide/rmw_iceoryx2/issues/63)
* Propagate the errors of the endpoint info setters [#64](https://github.com/ekxide/rmw_iceoryx2/issues/64)
* Fix guard conditions failing after 255 per context [#82](https://github.com/ekxide/rmw_iceoryx2/issues/82)
* Ensure the configured number of publishers and subscriptions per topic can be created [#94](https://github.com/ekxide/rmw_iceoryx2/issues/94)
* Guard the loans and the sequence number of publishers and subscriptions against concurrent rmw calls [#99](https://github.com/ekxide/rmw_iceoryx2/issues/99)
* Take serialized messages with message info [#107](https://github.com/ekxide/rmw_iceoryx2/issues/107)
* Convert self-contained messages to and from CDR when they are taken or published serialized [#107](https://github.com/ekxide/rmw_iceoryx2/issues/107)
* Skip the samples of publishers in the same context when `ignore_local_publications` is set [#108](https://github.com/ekxide/rmw_iceoryx2/issues/108)
* Wake only the servers on a request and only the clients on a response [#109](https://github.com/ekxide/rmw_iceoryx2/issues/109)
* Log a failed wake-up instead of failing a send that was delivered [#110](https://github.com/ekxide/rmw_iceoryx2/issues/110)
* Publish serialized messages with only the bytes that were written [#115](https://github.com/ekxide/rmw_iceoryx2/issues/115)
* Send the history of transient local publishers to subscriptions that join later [#117](https://github.com/ekxide/rmw_iceoryx2/issues/117)
* Size every topic for the same maximum depth, set with `RMW_IOX2_MAX_DEPTH_PER_TOPIC` [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Request the history only for transient local subscriptions [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Let publishers and subscriptions with different QoS share a topic [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Serve KEEP_ALL history as KEEP_LAST with the maximum depth [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Open an existing topic with the limits it was created with [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Report QoS profiles as compatible when iceoryx2 connects them [#118](https://github.com/ekxide/rmw_iceoryx2/issues/118)
* Serialize messages as standard CDR with the encapsulation header and report the `cdr` serialization format [#119](https://github.com/ekxide/rmw_iceoryx2/issues/119)
* Open a topic or event service that another process created at the same time with the limits of that process [#133](https://github.com/ekxide/rmw_iceoryx2/issues/133)
* Open a request-response service that another process created with smaller limits [#143](https://github.com/ekxide/rmw_iceoryx2/issues/143)
* Leave no error behind after creating a publisher or subscription with C type support [#151](https://github.com/ekxide/rmw_iceoryx2/issues/151)
* Report the QoS of each publisher and subscription in the endpoint info [#152](https://github.com/ekxide/rmw_iceoryx2/issues/152)
* Create publishers and subscriptions on a topic that already has another type [#154](https://github.com/ekxide/rmw_iceoryx2/issues/154)
* List every type of a topic in the graph and count the endpoints of all its types [#154](https://github.com/ekxide/rmw_iceoryx2/issues/154)
* Publish messages that are not self-contained and serialized messages from several threads on one publisher [#156](https://github.com/ekxide/rmw_iceoryx2/issues/156)
* Return an error instead of crashing when a message is borrowed or published while all loans of the publisher are in use [#156](https://github.com/ekxide/rmw_iceoryx2/issues/156)
* Copy init options that have no enclave, and give each copy its own security and discovery options [#157](https://github.com/ekxide/rmw_iceoryx2/issues/157)
* Free the security and discovery options when init options are finalized [#157](https://github.com/ekxide/rmw_iceoryx2/issues/157)
* Fail `rmw_init` when security is enforced, since security is not supported [#157](https://github.com/ekxide/rmw_iceoryx2/issues/157)
* Create nodes with long names, namespaces or enclaves and list them with their names [#158](https://github.com/ekxide/rmw_iceoryx2/issues/158)
* Fix a node that hangs in `rmw_shutdown` or stops calling callbacks after a signal [#161](https://github.com/ekxide/rmw_iceoryx2/issues/161)
* Stop `rcl_init` from leaking one allocation by leaving the enclave of new init options unset [#162](https://github.com/ekxide/rmw_iceoryx2/issues/162)
* Keep a context usable until `rmw_context_fini`, so a node no longer aborts or hangs on Ctrl-C [#166](https://github.com/ekxide/rmw_iceoryx2/issues/166)
* Take responses on one client and get the GID of a client or publisher from several threads without a data race [#179](https://github.com/ekxide/rmw_iceoryx2/issues/179)

### Refactoring

<!--
    NOTE: Add new entries sorted by issue number to minimize the possibility of
    conflicts when merging.
-->

* Organize code base to separate rmw api and implementation details [#16](https://github.com/ekxide/rmw_iceoryx2/issues/16)
* Bump `iceoryx2` dependency to v0.11.0 [#23](https://github.com/ekxide/rmw_iceoryx2/issues/23)
* Use https based url for git repos [#27](https://github.com/ekxide/rmw_iceoryx2/issues/27)
* Remove dependency on `iceoryx_hoofs` [#33](https://github.com/ekxide/rmw_iceoryx2/issues/27)
* Attach the listeners of the wait set in one function [#60](https://github.com/ekxide/rmw_iceoryx2/issues/60)
* Implement guard conditions with a pipe instead of an iceoryx2 event service [#83](https://github.com/ekxide/rmw_iceoryx2/issues/83)
* Fail to take a sample without a publisher id like a request without a client id [#100](https://github.com/ekxide/rmw_iceoryx2/issues/100)
* Run the matched event callbacks through the graph change handler of the context [#126](https://github.com/ekxide/rmw_iceoryx2/issues/126)
* Use the helpers of rmw for the enclave, the init options of the context, durations and the message info [#190](https://github.com/ekxide/rmw_iceoryx2/issues/190)

### Workflow

<!--
    NOTE: Add new entries sorted by issue number to minimize the possibility of
    conflicts when merging.
-->

* Add measurement for serialized messages to benchmark [#2](https://github.com/ekxide/rmw_iceoryx2/issues/15)
* Add CI for building and testing with `clang` [#12](https://github.com/ekxide/rmw_iceoryx2/issues/12)
* Use `vcs` to manage dependencies [#13](https://github.com/ekxide/rmw_iceoryx2/issues/13)
* Add CI for building and testing with `gcc` [#15](https://github.com/ekxide/rmw_iceoryx2/issues/15)
* Fix the clang-tidy findings and check clang-tidy in CI [#19](https://github.com/ekxide/rmw_iceoryx2/issues/19)
* Rename `main` branch to `rolling` [#38](https://github.com/ekxide/rmw_iceoryx2/issues/38)
* Add `just` scripts for building / running packages, demos and benchmark
* Build `performance_test` on Rolling [#88](https://github.com/ekxide/rmw_iceoryx2/issues/88)
  [#44](https://github.com/ekxide/rmw_iceoryx2/issues/44)
* Update Python dependencies for benchmark to apply security fixes [#47](https://github.com/ekxide/rmw_iceoryx2/issues/47)
* Make CI compatible with Ubuntu 26.04 [#49](https://github.com/ekxide/rmw_iceoryx2/issues/49)
* Properly specify direct package dependencies [#73](https://github.com/ekxide/rmw_iceoryx2/issues/73)

### New API features

<!--
    NOTE: Add new entries sorted by issue number to minimize the possibility of
    conflicts when merging.
-->

### API Breaking Changes

1. Example

   ```cpp
   // old
   auto fuu = Hello::is_it_me_you_re_looking_for();

   // new
   auto fuu = Hypnotoad::all_glory_to();
   ```

2. The iceoryx2 service name of a topic contains its type, `ros2://topics<topic>?type=<type name>`
   [#154](https://github.com/ekxide/rmw_iceoryx2/issues/154)
