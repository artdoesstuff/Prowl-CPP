# Prowl-CPP

Zero-dependency, header-only **C++20** game AI library for smart pathfinding, sensory perception, escalating aggression, corridor sweeping, and pack flanking.

Built to drop into any grid/tile-based 2D, 2.5D, or 3D game (survival horror, stealth, roguelikes, top-down action, dungeon crawlers) without tying you to a specific engine.

## Features

- **Map Adapter (`prowl::NavMap` / `prowl::LambdaNavMap`)**: Plug in your own walkability and tile-cost logic (water, doors, hazards, light zones) in a few lines.
- **A\* Pathfinder with LOS String-Pulling (`prowl::Pathfinder`)**: 8-directional octile A\* with strict diagonal corner-cutting prevention, weighted tiles, reusable buffers, and greedy line-of-sight smoothing.
- **Bounded Dijkstra Flow Fields (`prowl::FlowField`)**: Fast chase gradients, corner-aware escape/flee routing, and velocity-lead flanking/cut-off target selection.
- **Local Steering & Stuck Recovery (`moveWithSlide`, `computeSeparation`, `StuckTracker`)**: Smooth wall-sliding, agent-to-agent separation, and automatic stuck detection + re-pathing.
- **Stimulus Bus & Sensory Memory (`prowl::StimulusBus`, `prowl::SensoryMemory`)**: Emit typed world stimuli (`Sound`, `Sight`, `Light`, `Heat`, `Scent`, `Damage`) with decay; agents track Last Known Position, velocity prediction, and auto-generate corridor sweep waypoints when LOS breaks.
- **Escalating Aggression Brain (`prowl::AgentBrain`)**: Per-archetype `AggressionProfile` driving a hysteresis state machine (`Patrol -> Suspicious -> Investigate -> Stalk -> Hunt / Flank -> Flee`).
- **Optional Pack Director (`prowl::Director`)**: Limits direct conga-line pursuers and assigns nearby hunters to flank/cut-off routes while tracking global tension pacing.

## Quickstart

```cpp
#include <prowl/prowl.hpp>

// 1. Wrap your game map
prowl::LambdaNavMap nav(mapW, mapH,
    [&](int x, int y) { return isWalkableTile(x, y); },
    [&](int x, int y) { return isWaterTile(x, y) ? 1.6f : 1.0f; }
);

prowl::Pathfinder  pathfinder;
prowl::FlowField   playerFlow;
prowl::StimulusBus stimuli;
prowl::Director    director;

// 2. Configure an enemy archetype
prowl::AggressionProfile stalkerProf;
stalkerProf.hearingSensitivity = 1.3f;
stalkerProf.persistenceSeconds = 10.0f;
stalkerProf.flankPreference    = 0.55f;
prowl::AgentBrain brain(1, stalkerProf);

// 3. Per frame
stimuli.update(dt);
if (playerSprinting) {
    stimuli.emitSound(playerPos, 16.0f, 1.0f, 0.7f, playerVel);
}
playerFlow.build(nav, playerPos, 36.0f);

prowl::StepInput in;
in.dt             = dt;
in.pos            = enemyPos;
in.homePos        = enemyHome;
in.targetPos      = playerPos;
in.targetVel      = playerVel;
in.hasDirectSight = prowl::hasLineOfSight(enemyPos, playerPos, nav);
in.targetFlow     = &playerFlow;

prowl::StepOutput out = brain.step(nav, stimuli, pathfinder, in);
enemyPos = out.nextPos;
```

## Building Tests

```bash
cmake -B build -S .
cmake --build build
ctest --test-dir build --output-on-failure
```

## License

MIT License — See [LICENSE](LICENSE).
