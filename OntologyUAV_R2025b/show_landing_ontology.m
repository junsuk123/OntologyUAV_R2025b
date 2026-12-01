% Show the landing ontology that structures the policy: the graph with the
% MLP placed on every node and relation, and the tables behind it.
clear; clc;
cfg = uavrl.defaultConfig();
O = uavrl.landing.ontology(cfg);

fprintf("=== Policy observation (26-D) ===\n");
disp(uavrl.landing.observationSchema(cfg));

fprintf("=== Nodes: %d concepts, one MLP each ===\n",numel(O.node));
node = struct2table(O.node);
node.ownInputs = cellfun(@numel,node.inputRows);
node.incomingRelations = cellfun(@numel,node.inEdges);
disp(node(:,["symbol","name","layer","ownInputs","incomingRelations","inputDim","hidden","outputDim","key"]));
fprintf("Control nodes (their output is the action mean): %s\n\n", ...
    strjoin([O.node(O.actionNodes).symbol],", "));

fprintf("=== Relations: %d, one MLP each ===\n",numel(O.edge));
relation = string({O.edge.relation})';
for r = O.relationTypes
    j = find(relation==r);
    pairs = arrayfun(@(k)O.node(O.edge(k).src).symbol+"->"+O.node(O.edge(k).dst).symbol,j);
    fprintf("  %-18s %2d  %s\n",r,numel(j),strjoin(pairs,", "));
end

rng(0);
A = uavrl.landing.actorInit(cfg,O);
fprintf("\nActor parameters: %d (node MLPs %d, relation MLPs %d, log sigma 3); " + ...
    "parameter sets: %d node, %d relation.\n",uavrl.landing.countParameters(A), ...
    uavrl.landing.countParameters(A.node),uavrl.landing.countParameters(A.edge), ...
    numel(fieldnames(A.node)),numel(fieldnames(A.edge)));

uavrl.landing.plotOntology(O);
