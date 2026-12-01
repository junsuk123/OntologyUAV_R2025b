function plotTraining(histories,names)
% Learning curves of one or more training runs on common axes.
%   histories  history table, or a cell array of them
%   names      their labels
if ~iscell(histories), histories={histories}; end
names=string(names);
figure("Name","Landing policy training ("+strjoin(names," vs ")+")","Color","w");
tiledlayout(3,1,"TileSpacing","compact");
co=colororder;
ax=nexttile; hold(ax,"on"); grid(ax,"on");
for i=1:numel(histories)
    plot(ax,histories{i}.TotalSteps,histories{i}.MeanReturn,"LineWidth",1.4,"Color",co(i,:));
end
ylabel(ax,"Mean episode return"); legend(ax,names,"Location","southeast");
ax=nexttile; hold(ax,"on"); grid(ax,"on");
labels=strings(0);
for i=1:numel(histories)
    h=histories{i};
    plot(ax,h.TotalSteps,100*h.SuccessRate,":","LineWidth",1.0,"Color",co(i,:));
    v=~isnan(h.ValidationSuccess);
    plot(ax,h.TotalSteps(v),100*h.ValidationSuccess(v),"o-","LineWidth",1.5,"Color",co(i,:));
    labels=[labels,names(i)+": training episodes (sampled actions)",names(i)+": validation (policy mean)"]; %#ok<AGROW>
end
ylabel(ax,"Landing success (%)"); ylim(ax,[0 100]);
legend(ax,labels,"Location","southeast");
ax=nexttile; hold(ax,"on"); grid(ax,"on");
for i=1:numel(histories)
    plot(ax,histories{i}.TotalSteps,histories{i}.Sigma,"LineWidth",1.4,"Color",co(i,:));
end
ylabel(ax,"Mean \sigma of the latent action"); xlabel(ax,"Control steps");
end
