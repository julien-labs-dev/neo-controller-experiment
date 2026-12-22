# NEO Controller C++ API

A C++17 adaptation of the [NEO controller by Jesse Haviland and Peter Corke](https://jhavl.github.io/neo/)
for reactive pose tracking in simulation. The library uses
Eigen, and the optional ROS 2 node calls the same control step as the
standalone demo.

**AI disclosure** — This project was developed with the assistance of OpenAI
Codex. See [Credits and sources](../CREDITS.md) for the original research,
the simulator, model data and the scope of AI assistance.

## Choose a model

Use neo::make_model with `panda`, `ur5e`, `iiwa14` or `axis09`.
For an original chain, construct neo::Model from 6–9 neo::Joint values.
The model uses standard DH frames and revolute joints.

## Compute a command

```cpp
#include <neo/controller.hpp>

neo::Result reach(const neo::Controller &controller,
                  const neo::Joints &measured, const neo::Pose &goal,
                  const neo::Scene &obstacles) {
  return controller.step(measured, goal, 0.01, obstacles);
}
```

1. Supply joint positions in model order and a flange pose in the fixed base.
2. Populate the scene with up to eight neo::Sphere observations at the current
   sample time. Use metres, radians and seconds.
3. Call neo::Controller::step with a prediction horizon. Inspect neo::Result
   before consuming a command.
4. Use neo::Report to check the predicted twist, tracking slack, minimum
   sampled distance, active constraints and optimizer residual.

The caller supplies fresh feedback at each tick. The controller does not
integrate state, manage message freshness or certify a physical stop.

## Further reading

The source archive includes the control derivation in `docs/control.md`,
the ROS launch guide in `docs/ros2.md` and the numerical tests in
`docs/validation.md`. The [NEO paper](https://doi.org/10.1109/LRA.2021.3056060)
describes the underlying method.
