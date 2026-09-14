# Architecture

```mermaid
flowchart LR
    P[Baseline planner] --> S[Semantic skills]
    L[External proposal] --> V[Schema and freshness]
    V --> S
    S --> G[World preconditions]
    G --> A[Robot adapter]
    A --> I[IK and collision preflight]
    I --> M[MuJoCo actuation]
    M --> O[Physical outcome verification]
    O --> S
    M --> U[Viewer and evidence]
```

`Workshop` depends on the `RobotAdapter` protocol. Skills and planning import no MuJoCo.
The adapter owns live model/data and separate scratch data. Scratch IK/path checks may
write candidate poses; execution sets actuator controls and steps the live world. Reset
initializes a new scene. No object attachment substitutes for physical contact.

The viewer steps physics on its main thread and processes controls in a step callback.
Headless runs omit the display callback; both use `Run.execute()`. Recording exports the
same observed frames. No network service, database, model call, or hardware connection.
