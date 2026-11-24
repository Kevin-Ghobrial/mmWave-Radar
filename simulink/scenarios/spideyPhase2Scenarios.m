function scenarios = spideyPhase2Scenarios()
%SPIDEYPHASE2SCENARIOS Phase 1 catalog plus independent challenge cases.
scenarios=spideyScenarioCatalog(); extra=repmat(scenarios(1),9,1);

s=scenarios(4); s.id="close_pass_margin"; s.name="Close pass at 0.95 m without collision";
s.targets.position0M=[0.95 8]; s.targets.velocity0Mps=[0 -1.5]; s.durationS=7; s.expectedCollision=false; extra(1)=s;

s=scenarios(14); s.id="approach_turn_away"; s.name="Brief approach followed by turn away";
s.targets.position0M=[0 8]; s.targets.velocity0Mps=[0 -2];
s.targets.velocitySegments=[2.5 1.8 0.5]; s.durationS=7; s.expectedCollision=false; extra(2)=s;

s=scenarios(5); s.id="fov_edge_pass"; s.name="Target enters and leaves FOV without collision";
s.targets.position0M=[-9 4]; s.targets.velocity0Mps=[2 0]; s.durationS=9; s.expectedCollision=false; extra(3)=s;

s=scenarios(4); s.id="clutter_only"; s.name="No in-range target with elevated clutter";
s.targets.position0M=[100 100]; s.targets.velocity0Mps=[0 0]; s.durationS=10; s.expectedCollision=false;
s.overrides=struct('falseAlarmRateHz',1.0,'probabilityDetection',1.0); extra(4)=s;

s=scenarios(7); s.id="lateral_wearer_pass"; s.name="Wearer moves laterally past stationary obstacle";
s.targets.position0M=[0 5]; s.targets.velocity0Mps=[0 0]; s.wearer.position0M=[-3 0];
s.wearer.velocity0Mps=[1 0]; s.wearer.yawSegments=zeros(0,2); s.durationS=7; s.expectedCollision=false; extra(5)=s;

s=scenarios(7); s.id="rotate_translate"; s.name="Wearer translates and rotates near stationary target";
s.targets.position0M=[2 6]; s.wearer.velocity0Mps=[0 0.8];
s.wearer.yawSegments=[1 0.45;3 -0.45;5 0]; s.durationS=7; s.expectedCollision=false; extra(6)=s;

s=scenarios(2); s.id="accelerating_approach"; s.name="Target accelerates toward wearer";
s.targets.position0M=[0 15]; s.targets.velocity0Mps=[0 -2]; s.targets.velocitySegments=[2 0 -5];
s.durationS=6; s.expectedCollision=true; extra(7)=s;

s=scenarios(1); s.id="dropout_collision"; s.name="Head-on collision with severe intermittent frames";
s.targets.position0M=[0 10]; s.targets.velocity0Mps=[0 -2.2]; s.durationS=6; s.expectedCollision=true;
s.overrides=struct('rangeStdM',0.2,'angleStdDeg',5,'probabilityDetection',0.75,'frameDropProbability',0.25); extra(8)=s;

s=scenarios(8); s.id="fov_entry_collision"; s.name="Side target enters FOV on collision trajectory";
s.targets.position0M=[-10 3]; s.targets.velocity0Mps=[2 -0.6]; s.durationS=6; s.expectedCollision=true; extra(9)=s;

scenarios=[scenarios;extra];
end
