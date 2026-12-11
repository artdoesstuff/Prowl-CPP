#include <prowl/prowl.hpp>
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

namespace {

// Simple ASCII grid helper ('#' = wall, '.' = floor, '~' = slow water)
struct TestGrid {
    std::vector<std::string> rows;
    int width()  const { return rows.empty() ? 0 : static_cast<int>(rows[0].size()); }
    int height() const { return static_cast<int>(rows.size()); }

    prowl::LambdaNavMap asNav() const {
        return prowl::LambdaNavMap(
            width(), height(),
            [this](int x, int y) { return rows[y][x] != '#'; },
            [this](int x, int y) { return rows[y][x] == '~' ? 3.5f : 1.0f; }
        );
    }
};

void testAStarAroundWallAndNoCornerCutting() {
    TestGrid g{{
        "############",
        "#..........#",
        "#..######..#",
        "#.......#..#",
        "#..###..#..#",
        "#..#....#..#",
        "#..######..#",
        "#..........#",
        "############",
    }};
    auto nav = g.asNav();
    prowl::Pathfinder pf;
    std::vector<prowl::Vec2> path;

    prowl::Vec2 start{4.5f, 5.5f};
    prowl::Vec2 goal{10.5f, 3.5f};
    bool ok = pf.findPath(nav, start, goal, path);
    assert(ok && !path.empty());
    assert(prowl::Vec2::dist(path.back(), goal) < 0.75f);

    // Verify every segment of the smoothed path has clear line of sight
    prowl::Vec2 prev = start;
    for (const auto& wp : path) {
        assert(prowl::hasLineOfSight(prev, wp, nav, 0.15f));
        prev = wp;
    }
    std::cout << "[PASS] A* U-wall navigation & LOS smoothing (" << path.size() << " waypoints)\n";
}

void testStimulusInvestigationAndCorridorSweep() {
    TestGrid g{{
        "################",
        "#..............#",
        "######..########",
        "#..............#",
        "################",
    }};
    auto nav = g.asNav();
    prowl::Pathfinder pf;
    prowl::StimulusBus bus;
    prowl::FlowField flow;

    prowl::AggressionProfile prof;
    prof.hearingRange       = 18.0f;
    prof.hearingSensitivity = 1.4f;
    prof.suspicionGain      = 2.0f;
    prof.persistenceSeconds = 8.0f;
    prof.investigateSpeed   = 3.0f;

    prowl::AgentBrain brain(1, prof);
    prowl::Vec2 pos{2.5f, 1.5f};
    prowl::Vec2 home{2.5f, 1.5f};
    prowl::Vec2 playerPos{12.5f, 3.5f};
    prowl::Vec2 playerVel{1.5f, 0.0f};

    // Emit loud sprint sound from bottom corridor (around the corner, no LOS)
    bus.emitSound(playerPos, 18.0f, 1.0f, 1.0f, playerVel);
    flow.build(nav, playerPos, 30.0f);

    bool enteredInvestigate = false;
    for (int step = 0; step < 300; ++step) {
        float dt = 0.05f;
        bus.update(dt);

        prowl::StepInput in;
        in.dt             = dt;
        in.pos            = pos;
        in.homePos        = home;
        in.targetPos      = playerPos;
        in.targetVel      = playerVel;
        in.hasDirectSight = prowl::hasLineOfSight(pos, playerPos, nav);
        in.targetFlow     = &flow;

        auto out = brain.step(nav, bus, pf, in);
        pos = out.nextPos;
        if (out.state == prowl::AiState::Investigate || out.state == prowl::AiState::Hunt) {
            enteredInvestigate = true;
        }
        if (prowl::Vec2::dist(pos, playerPos) < 1.2f) break;
    }

    assert(enteredInvestigate);
    assert(prowl::Vec2::dist(pos, playerPos) < 2.0f);
    std::cout << "[PASS] Sound perception & around-corner corridor investigation (final dist="
              << prowl::Vec2::dist(pos, playerPos) << ")\n";
}

void testAggressionEscalationAndFlee() {
    TestGrid g{{
        "############",
        "#..........#",
        "#..........#",
        "#..........#",
        "#..........#",
        "############",
    }};
    auto nav = g.asNav();
    prowl::Pathfinder pf;
    prowl::StimulusBus bus;
    prowl::FlowField flow;

    prowl::AggressionProfile prof;
    prof.baseAggression = 0.1f;
    prof.escalationRate = 0.5f;
    prof.heatAffinity   = -1.5f; // repelled by heat (e.g., flare)
    prof.heatRange      = 10.0f;

    prowl::AgentBrain brain(2, prof);
    prowl::Vec2 pos{2.5f, 2.5f};
    prowl::Vec2 playerPos{7.5f, 2.5f};

    // Sustain sight to escalate aggression
    for (int i = 0; i < 30; ++i) {
        prowl::StepInput in;
        in.dt             = 0.05f;
        in.pos            = pos;
        in.homePos        = pos;
        in.targetPos      = playerPos;
        in.hasDirectSight = true;
        auto out = brain.step(nav, bus, pf, in);
        pos = out.nextPos;
    }
    assert(brain.memory.aggression > 0.6f);

    // Drop a bright heat flare right next to the agent -> should flee away
    float startDistToFlare = 0.0f;
    prowl::Vec2 flarePos = pos + prowl::Vec2{0.8f, 0.0f};
    startDistToFlare = prowl::Vec2::dist(pos, flarePos);
    flow.build(nav, flarePos, 20.0f);

    for (int i = 0; i < 30; ++i) {
        bus.emitHeat(flarePos, 8.0f, 1.0f, 0.15f);
        prowl::StepInput in;
        in.dt         = 0.05f;
        in.pos        = pos;
        in.homePos    = {2.5f, 2.5f};
        in.targetPos  = playerPos;
        in.targetFlow = &flow;
        auto out = brain.step(nav, bus, pf, in);
        assert(out.state == prowl::AiState::Flee);
        pos = out.nextPos;
        bus.update(0.05f);
    }
    assert(prowl::Vec2::dist(pos, flarePos) > startDistToFlare + 1.5f);
    std::cout << "[PASS] Aggression escalation & heat-repelled fleeing\n";
}

void testDirectorFlankCoordination() {
    prowl::Director dir;
    prowl::AggressionProfile prof;
    prof.flankPreference = 0.65f;

    prowl::AgentBrain a(1, prof);
    prowl::AgentBrain b(2, prof);
    prowl::AgentBrain c(3, prof);
    a.state = prowl::AiState::Hunt;
    b.state = prowl::AiState::Hunt;
    c.state = prowl::AiState::Hunt;

    std::vector<prowl::Director::AgentEntry> entries = {
        {&a, {3.0f, 3.0f}},
        {&b, {8.0f, 3.0f}},
        {&c, {11.0f, 4.0f}},
    };
    dir.coordinate(0.1f, {2.0f, 3.0f}, entries);

    assert(a.role == prowl::TacticalRole::Pursuer);
    assert(b.role == prowl::TacticalRole::Flanker || c.role == prowl::TacticalRole::Flanker);
    assert(dir.tension() > 0.0f);
    std::cout << "[PASS] Director Pursuer/Flanker role coordination\n";
}

} // namespace

int main() {
    testAStarAroundWallAndNoCornerCutting();
    testStimulusInvestigationAndCorridorSweep();
    testAggressionEscalationAndFlee();
    testDirectorFlankCoordination();
    std::cout << "All Prowl-CPP tests passed!\n";
    return 0;
}
