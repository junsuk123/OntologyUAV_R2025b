function visualize(log,cfg)
% Figures of one landing episode (log from uavrl.landing.runEpisode).
L=cfg.landing;
C=uavrl.landing.statusCodes();
eTrue=log.p-log.padP;
vrTrue=log.v(:,1:2)-log.padV(:,1:2);
outcome=strrep(log.reason,"_"," ");

% ---- 1. Trajectory ---------------------------------------------------------
figure("Name","Landing: trajectory","Color","w");
tiledlayout(1,2,"TileSpacing","compact");
ax=nexttile; hold(ax,"on"); grid(ax,"on"); view(ax,[-35 25]); axis(ax,"equal");
plot3(ax,log.p(:,1),log.p(:,2),log.p(:,3),"b-","LineWidth",1.8);
plot3(ax,log.padP(:,1),log.padP(:,2),log.padP(:,3),"m-","LineWidth",1.4);
plot3(ax,log.p(1,1),log.p(1,2),log.p(1,3),"go","MarkerFaceColor","g");
plot3(ax,log.final.p(1),log.final.p(2),log.final.p(3),"ro","MarkerFaceColor","r");
h=L.pad.halfSize; c=log.final.padP;
patch(ax,c(1)+[-h h h -h],c(2)+[-h -h h h],c(3)*ones(1,4),[1 0.6 1],"FaceAlpha",0.6);
xlabel(ax,"East (m)"); ylabel(ax,"North (m)"); zlabel(ax,"Up (m)");
legend(ax,"UAV","Platform","Start","End","Pad at the end","Location","northeast");
title(ax,"World frame (ENU), outcome: "+outcome);
ax=nexttile; hold(ax,"on"); grid(ax,"on"); axis(ax,"equal");
plot(ax,eTrue(:,1),eTrue(:,2),"b-","LineWidth",1.8);
plot(ax,log.eEst(:,1),log.eEst(:,2),"c--","LineWidth",1.0);
plot(ax,[-h h h -h -h],[-h -h h h -h],"m-","LineWidth",1.4);
th=linspace(0,2*pi,100);
plot(ax,L.contact.position*cos(th),L.contact.position*sin(th),"k:");
xlabel(ax,"e_x (m)"); ylabel(ax,"e_y (m)");
legend(ax,"True","Estimated","Pad","Position tolerance","Location","best");
title(ax,"Relative position p_{uav} - p_{pad}, top view");

% ---- 2. Relative state: what the policy is told and the truth --------------
figure("Name","Landing: relative state","Color","w");
tiledlayout(3,1,"TileSpacing","compact");
nexttile; hold on; grid on;
co=colororder;
for i=1:3
    plot(log.t,eTrue(:,i),"-","Color",co(i,:),"LineWidth",1.4);
    plot(log.t,log.eEst(:,i),"--","Color",co(i,:),"LineWidth",1.0);
end
ylabel("Relative position (m)");
legend("e_x true","e_x estimate","e_y true","e_y estimate","e_z true","e_z estimate", ...
    "Location","eastoutside");
nexttile; hold on; grid on;
for i=1:2
    plot(log.t,vrTrue(:,i),"-","Color",co(i,:),"LineWidth",1.4);
    plot(log.t,log.vrEst(:,i),"--","Color",co(i,:),"LineWidth",1.0);
end
ylabel("Relative velocity (m/s)");
legend("v_{rx} true","v_{rx} estimate","v_{ry} true","v_{ry} estimate","Location","eastoutside");
nexttile; hold on; grid on;
% The platform velocity is not observed: it follows from v_p = v_u - v_r.
vp=log.vuEst(:,1:2)-log.vrEst;
for i=1:2
    plot(log.t,log.padV(:,i),"-","Color",co(i,:),"LineWidth",1.4);
    plot(log.t,vp(:,i),"--","Color",co(i,:),"LineWidth",1.0);
end
ylabel("Platform velocity (m/s)"); xlabel("Time (s)");
legend("v_{px} true","v_{ux}-v_{rx}","v_{py} true","v_{uy}-v_{ry}","Location","eastoutside");

% ---- 3. Action and the action modules ---------------------------------------
figure("Name","Landing: action","Color","w");
hasModules=any(isfinite(log.components),"all");
tiledlayout(2+2*hasModules,1,"TileSpacing","compact");
nexttile; plot(log.t,log.action,"LineWidth",1.3); grid on;
ylabel("Command (m/s^2)"); legend("a_x","a_y","a_z","Location","eastoutside");
title("Commanded net acceleration a = a_{max} tanh(z)");
if hasModules
    nexttile; plot(log.t,log.components(:,1:4),"LineWidth",1.2); grid on;
    ylabel("Horizontal modules");
    legend("q_{x+}","q_{x-}","q_{y+}","q_{y-}","Location","eastoutside");
    title("\mu_x = q_{x+} - q_{x-},  \mu_y = q_{y+} - q_{y-}");
    nexttile; plot(log.t,log.components(:,[5 7 6]),"LineWidth",1.2); grid on;
    ylabel("Vertical modules");
    legend("hold","q_{descend}","gate E","Location","eastoutside");
    title("\mu_z = hold - E q_{descend}");
end
nexttile; plot(log.t,cumsum(log.reward),"LineWidth",1.3); grid on;
ylabel("Cumulative reward"); xlabel("Time (s)");

% ---- 4. Observation status ---------------------------------------------------
figure("Name","Landing: observation status","Color","w");
tiledlayout(3,1,"TileSpacing","compact");
nexttile; plot(log.t,log.age,"LineWidth",1.2); grid on;
ylabel("Age (s)");
legend("\tau_{img} last image","\tau_{proc} last processed image", ...
    "\tau_{accept} last accepted measurement","\tau_{nav} navigation sample", ...
    "Location","eastoutside");
title("Ages: policy time minus source time stamp");
nexttile; stairs(log.t,log.status,"LineWidth",1.3); grid on;
ylim([-0.5 5.5]); yticks(0:5); yticklabels(strrep(C.names,"_","\_"));
title("measurement\_status of the last processed frame");
nexttile; hold on; grid on;
stairs(log.t,double(log.trackValid)+0.04,"LineWidth",1.3);
stairs(log.t,double(log.navValid),"LineWidth",1.3);
stairs(log.t,double(log.inView)-0.04,"LineWidth",1.3);
ylim([-0.2 1.2]); yticks([0 1]); yticklabels(["false","true"]); xlabel("Time (s)");
legend("track\_valid","navigation\_valid","marker in image (truth)","Location","eastoutside");
end
