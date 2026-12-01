function visualize(L,M,W,cfg) %#ok<INUSD>
skills=uavrl.skillNames();
figure("Name","Ontology-RGAT UAV 3D Mission","Color","w");
ax=axes; hold(ax,"on"); grid(ax,"on"); view(ax,[-35 25]); axis(ax,"equal");
xlabel(ax,"East (m)"); ylabel(ax,"North (m)"); zlabel(ax,"Up (m)");
title(ax,"3D UAV mission: inspection points, then the moving landing pad");
% Keep one handle per legend entry. legend(ax,labels) on its own labels the
% first N graphics objects in creation order, i.e. ground + 9 boxes.
h=gobjects(0); names=strings(0);
h(end+1)=patch(ax,[-22 23 23 -22],[-15 -15 15 15],[0 0 0 0],[0.82 0.84 0.86], ...
    "FaceAlpha",0.25,"EdgeColor","none"); names(end+1)="Ground";
for i=1:size(W.buildings,1)
    hb=drawBox(ax,W.buildings(i,:),[0.55 0.59 0.64]);
    if i==1, h(end+1)=hb; names(end+1)="Buildings"; end %#ok<AGROW>
end
for i=1:size(W.staticObstacles,1)
    hb=drawBox(ax,W.staticObstacles(i,:),[0.9 0.38 0.18]);
    if i==1, h(end+1)=hb; names(end+1)="Static obstacles"; end %#ok<AGROW>
end
for i=1:size(W.dynamicObstacleBase,1)
    hb=drawBox(ax,W.dynamicObstacleBase(i,:),[0.8 0.25 0.25]);
    if i==1, h(end+1)=hb; names(end+1)="Moving obstacle"; end %#ok<AGROW>
end
h(end+1)=plot3(ax,W.road.centerline(:,1),W.road.centerline(:,2), ...
    0.08*ones(size(W.road.centerline,1),1),"k--","LineWidth",4); names(end+1)="Road";
h(end+1)=plot3(ax,L.p(:,1),L.p(:,2),L.p(:,3),"b-","LineWidth",2.0); names(end+1)="UAV path";
h(end+1)=plot3(ax,L.p(1,1),L.p(1,2),L.p(1,3),"go","MarkerFaceColor","g"); names(end+1)="Start";
h(end+1)=plot3(ax,L.p(end,1),L.p(end,2),L.p(end,3),"ro","MarkerFaceColor","r"); names(end+1)="End";
% The pad moves: draw its track over the episode and its final position.
padTrack=zeros(numel(L.t),3);
for i=1:numel(L.t)
    wi=uavrl.worldAtTime(W,L.t(i)); padTrack(i,:)=wi.pad.position';
end
plot3(ax,padTrack(:,1),padTrack(:,2),padTrack(:,3),"m-","LineWidth",1.0);
h(end+1)=plot3(ax,padTrack(end,1),padTrack(end,2),padTrack(end,3),"mp", ...
    "MarkerSize",14,"MarkerFaceColor","m"); names(end+1)="Landing pad";
% Inspection points, numbered in mission order; filled once inspected.
inspected=L.inspected(end,:);
for i=1:size(W.frontiers,1)
    if inspected(i), face=[0 0.75 0.75]; else, face="none"; end
    hf=plot3(ax,W.frontiers(i,1),W.frontiers(i,2),W.frontiers(i,3),"^", ...
        "Color",[0 0.6 0.6],"MarkerFaceColor",face,"MarkerSize",9,"LineWidth",1.2);
    text(ax,W.frontiers(i,1),W.frontiers(i,2),W.frontiers(i,3)+1.2,string(i), ...
        "HorizontalAlignment","center","Color",[0 0.45 0.45],"FontWeight","bold");
    if i==1, h(end+1)=hf; names(end+1)="Inspection points (filled = inspected)"; end %#ok<AGROW>
end
legend(ax,h,names,"Location","northeastoutside");
xlim(ax,[-22 23]); ylim(ax,[-15 15]); zlim(ax,[0 20]);

figure("Name","Policy and Sensor Diagnostics","Color","w");
tiledlayout(4,1,"TileSpacing","compact");
nexttile;
plot(L.t,L.policyProb,"LineWidth",1.2); grid on;
ylim([0 1.05]); ylabel("Policy probability");
legend(string(skills),"Location","eastoutside");
nexttile;
plot(L.t,L.sensorQuality,"LineWidth",1.1); grid on;
ylabel("Sensor quality"); legend("GNSS","Camera","LiDAR","Barometer","Location","eastoutside");
nexttile;
yyaxis left; plot(L.t,L.covTrace,"LineWidth",1.2); ylabel("trace(P)");
yyaxis right; plot(L.t,L.minObstacle,"LineWidth",1.0); ylabel("Obstacle clearance (m)");
grid on;
nexttile;
plot(L.t,L.action,"LineWidth",1.0); grid on;
ylabel("Control"); xlabel("Time (s)");
legend("a_x","a_y","a_z","yaw rate","Location","eastoutside");

figure("Name","State Estimation and Mission Metrics","Color","w");
tiledlayout(2,2,"TileSpacing","compact");
nexttile;
plot(L.t,L.p(:,1)-L.pEst(:,1),L.t,L.p(:,2)-L.pEst(:,2),L.t,L.p(:,3)-L.pEst(:,3));
grid on; title("Position estimation error"); ylabel("Error (m)"); xlabel("Time (s)");
legend("E","N","U");
nexttile;
yyaxis left; plot(L.t,L.padDistance,"LineWidth",1.3); ylabel("Pad distance (m)");
yyaxis right; stairs(L.t,sum(L.inspected,2),"LineWidth",1.3); ylabel("Points inspected");
ylim([0 size(L.inspected,2)+0.5]); yticks(0:size(L.inspected,2));
grid on; title("Mission progress"); xlabel("Time (s)");
nexttile;
stairs(L.t,L.policy,"LineWidth",1.4); grid on; title("Selected policy");
ylim([0.5 numel(skills)+0.5]); yticks(1:numel(skills)); yticklabels(string(skills));
nexttile;
plot(L.t,cumsum(L.reward),"LineWidth",1.4); grid on; title("Cumulative mission reward"); xlabel("Time (s)");

fprintf("\n=== Episode Metrics ===\n");
disp(struct2table(M));
end

function h=drawBox(ax,b,c)
x=[b(1) b(2)]; y=[b(3) b(4)]; z=[b(5) b(6)];
V=[x(1) y(1) z(1);x(2) y(1) z(1);x(2) y(2) z(1);x(1) y(2) z(1); ...
   x(1) y(1) z(2);x(2) y(1) z(2);x(2) y(2) z(2);x(1) y(2) z(2)];
F=[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
h=patch(ax,"Vertices",V,"Faces",F,"FaceColor",c,"FaceAlpha",0.55,"EdgeColor",[0.25 0.25 0.25]);
end
