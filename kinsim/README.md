# kinsim

A simulated vehicle that steers with its front wheels, driven by the message `AckermannCmd`. It lets planner and controller code
that speaks this message run in a closed loop without a simulator.

**It is not the chair.** The chair steers with its two driven wheels and can turn on the spot; use [chairsim](../chairsim/README.md).
kinsim has no numbers of its own: the caller gives every parameter, and an incomplete set is refused. The numbers in the test are
a car's.

`bazel test //kinsim/...`. No node publishes its state yet; the prototype's was part of the CARLA stack and was not migrated.
