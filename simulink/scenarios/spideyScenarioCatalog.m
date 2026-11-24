function scenarios = spideyScenarioCatalog()
%SPIDEYSCENARIOCATALOG Fifteen configurable ground-truth scenarios.
% World axes initially align with wearable axes: +X right, +Y forward.

scenarios = repmat(baseScenario(), 15, 1);

scenarios(1) = makeScenario("walk_toward", "Person walking directly toward stationary wearer", 7, ...
    target(1, [0 8], [0 -1.5]), wearer([0 0], [0 0]), true);
scenarios(2) = makeScenario("run_toward", "Person running toward wearer", 5, ...
    target(1, [0 12], [0 -3.2]), wearer([0 0], [0 0]), true);
scenarios(3) = makeScenario("cyclist_fast", "Fast cyclist approaching wearer", 4, ...
    target(1, [0 20], [0 -6.0]), wearer([0 0], [0 0]), true);
scenarios(4) = makeScenario("walk_past", "Person walking past outside corridor", 7, ...
    target(1, [1.6 8], [0 -1.5]), wearer([0 0], [0 0]), false);
scenarios(5) = makeScenario("cross_front", "Person crossing in front", 6, ...
    target(1, [-5 3], [2.0 0]), wearer([0 0], [0 0]), false);
scenarios(6) = makeScenario("wearer_to_obstacle", "Wearer walks toward stationary obstacle", 7, ...
    target(1, [0 8], [0 0]), wearer([0 0], [0 1.4]), true);

s = makeScenario("wearer_rotates", "Wearer rotates while target remains stationary", 6, ...
    target(1, [0 4], [0 0]), wearer([0 0], [0 0]), false);
s.wearer.yawSegments = [1.0 0.65; 3.0 -0.65; 5.0 0];
scenarios(7) = s;

scenarios(8) = makeScenario("approach_left", "Target approaching from left", 6, ...
    target(1, [-5 5], [1 -1]), wearer([0 0], [0 0]), true);
scenarios(9) = makeScenario("approach_right", "Target approaching from right", 6, ...
    target(1, [5 5], [-1 -1]), wearer([0 0], [0 0]), true);

s = makeScenario("approach_rear", "Target approaching from behind with rear coverage", 7, ...
    target(1, [0 -8], [0 1.5]), wearer([0 0], [0 0]), true);
s.coverage = "full360";
scenarios(10) = s;

scenarios(11) = makeScenario("multiple_targets", "Multiple simultaneous approaching targets", 7, ...
    [target(1, [0 9], [0 -1.8]); target(2, [-5 6], [0.9 -0.8]); target(3, [4 7], [-0.7 -1.0])], ...
    wearer([0 0], [0 0]), true);

s = makeScenario("noisy_intermittent", "Noisy measurements and intermittent detections", 7, ...
    target(1, [0.2 9], [0 -1.8]), wearer([0 0], [0 0]), true);
s.overrides = struct('rangeStdM',0.35,'angleStdDeg',8,'probabilityDetection',0.75, ...
    'frameDropProbability',0.15);
scenarios(12) = s;

scenarios(13) = makeScenario("crossing_targets", "Two targets crossing and challenging association", 7, ...
    [target(1, [-4 4], [1.2 0]); target(2, [4 4.2], [-1.2 0])], ...
    wearer([0 0], [0 0]), false);

t = target(1, [0 9], [0 -2.0]);
t.velocitySegments = [2.8 0 0; 4.0 0 1.0];
scenarios(14) = makeScenario("target_maneuver", "Target stops then changes direction", 7, ...
    t, wearer([0 0], [0 0]), false);

scenarios(15) = makeScenario("high_closing_speed", "High closing speed requiring early warning", 4, ...
    target(1, [0 20], [0 -8.0]), wearer([0 0], [0 0]), true);
end

function s = baseScenario()
s = struct('id',"",'name',"",'durationS',5,'targets',target(1,[0 5],[0 -1]), ...
    'wearer',wearer([0 0],[0 0]),'expectedCollision',false,'coverage',"forward", ...
    'overrides',struct());
end

function s = makeScenario(id, name, durationS, targets, w, expectedCollision)
s = baseScenario();
s.id = id; s.name = name; s.durationS = durationS; s.targets = targets;
s.wearer = w; s.expectedCollision = expectedCollision;
end

function t = target(id, p0, v0)
t = struct('id',id,'position0M',p0,'velocity0Mps',v0,'velocitySegments',zeros(0,3));
end

function w = wearer(p0, v0)
w = struct('position0M',p0,'velocity0Mps',v0,'velocitySegments',zeros(0,3), ...
    'yaw0Rad',0,'yawSegments',zeros(0,2));
end
