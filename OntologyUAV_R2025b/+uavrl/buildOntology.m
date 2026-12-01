function O = buildOntology(cfg)
% cfg (optional) supplies cfg.router.inverseRelations and
% cfg.router.attentionScope; without it the defaultConfig values are used.
if nargin<1, cfg=uavrl.defaultConfig(); end
O.nodes=["UAV","Environment","Mission","GNSS","IMU","Camera","LiDAR","Barometer","UWB", ...
    "Road","Obstacle","LandingPad","State", ...
    "Policy_Cruise","Policy_RoadFollow","Policy_Avoid","Policy_Explore","Policy_Landing","Policy_Hover"];
O.nodeCount=numel(O.nodes);
O.relations=["hasSensor","observes","affects","requires","supports","constrains","achieves"];
O.baseRelations=O.relations;
R=numel(O.relations); N=O.nodeCount;
O.A=cell(R,1);
for r=1:R, O.A{r}=zeros(N,N,"single"); end
idx=@(name)find(O.nodes==name,1);
add("hasSensor","UAV","GNSS");
add("hasSensor","UAV","IMU");
add("hasSensor","UAV","Camera");
add("hasSensor","UAV","LiDAR");
add("hasSensor","UAV","Barometer");
add("hasSensor","UAV","UWB");   % the UWB ranging sensor is on the vehicle too
add("observes","GNSS","State");
add("observes","IMU","State");
add("observes","Barometer","State");
add("observes","Camera","Road");
add("observes","Camera","LandingPad");
add("observes","LiDAR","Obstacle");
add("observes","UWB","LandingPad");
add("affects","Environment","GNSS");
add("affects","Environment","Camera");
add("affects","Environment","LiDAR");
add("requires","Policy_Cruise","State");
add("requires","Policy_RoadFollow","Road");
add("requires","Policy_RoadFollow","Camera");
add("requires","Policy_Avoid","Obstacle");
add("requires","Policy_Avoid","LiDAR");
add("requires","Policy_Explore","Environment");
add("requires","Policy_Explore","Camera");
add("requires","Policy_Landing","LandingPad");
add("requires","Policy_Landing","State");
add("requires","Policy_Hover","State");
add("supports","GNSS","Policy_Cruise");
add("supports","Camera","Policy_RoadFollow");
add("supports","LiDAR","Policy_Avoid");
add("supports","Camera","Policy_Explore");
add("supports","UWB","Policy_Landing");
add("constrains","Obstacle","Policy_Cruise");
add("constrains","Obstacle","Policy_RoadFollow");
add("constrains","Obstacle","Policy_Landing");
add("achieves","Policy_Cruise","Mission");
add("achieves","Policy_RoadFollow","Mission");
add("achieves","Policy_Avoid","Mission");
add("achieves","Policy_Explore","Mission");
add("achieves","Policy_Landing","Mission");
add("achieves","Policy_Hover","Mission");
% Inverse relations (R-GCN convention): the triples above stay as they are,
% but each one also carries a message from its object back to its subject
% under a separate relation "<name>_inv" with its own weights. Without them
% nothing flows into the UAV node (which the value head reads) or into
% Policy_Hover, and a policy never hears from the entities it "requires".
if cfg.router.inverseRelations
    for k=1:numel(O.baseRelations)
        O.relations(end+1)=O.baseRelations(k)+"_inv";
        O.A{end+1,1}=O.A{k}';
    end
end
O.relations(end+1)="self";
O.A{end+1,1}=eye(N,"single");
% "across": one attention softmax per node over all incoming relations.
% "within": one softmax per relation (the original behaviour).
O.attentionScope=string(cfg.router.attentionScope);
assert(any(O.attentionScope==["across","within"]), ...
    "cfg.router.attentionScope must be ""across"" or ""within"".");

    function add(rel,src,dst)
        % A(dst,src)=1: information flows from src to dst.
        if ~any(O.relations==rel), return; end
        r=find(O.relations==rel,1);
        i=idx(src); j=idx(dst);
        if isempty(i)||isempty(j), return; end
        O.A{r}(j,i)=1;
    end
O.policyNodeIdx=[idx("Policy_Cruise"),idx("Policy_RoadFollow"),idx("Policy_Avoid"), ...
    idx("Policy_Explore"),idx("Policy_Landing"),idx("Policy_Hover")];
O.uavNodeIdx=idx("UAV");
end
