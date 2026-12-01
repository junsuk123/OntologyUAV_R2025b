function plotOntology(O)
% Draw the landing ontology as the policy network: every node box is a node
% MLP (input - hidden - output width under its name), every arrow a relation
% MLP, coloured by relation type. The control nodes (thick frame) output the
% action mean; there is no other operation in the policy.
figure("Name","Landing ontology and MLP placement","Color","w","Position",[60 60 1500 820]);
ax=axes("Position",[0.03 0.05 0.94 0.88]); hold(ax,"on"); axis(ax,"off");
n=numel(O.node);
% Layout: one column per layer, X-plane nodes in the upper half, Y-plane
% nodes in the lower half, common nodes in between.
x=zeros(1,n); y=zeros(1,n);
rowOf=struct("Q",0,"Z",1.6,"H",-1.6,"G",4.6,"M",6.2,"A",7.8,"S",4.6,"V",6.2,"C",7.8, ...
    "L",6.2,"E",0,"D",0);
for i=1:n
    nd=O.node(i);
    x(i)=3.2*(nd.layer-1);
    r=rowOf.(nd.class);
    if nd.plane=="y", r=-r; end
    y(i)=r;
end
x(O.index.D)=3.2*3; x(O.index.E)=3.2*2;

relationColor=lines(numel(O.relationTypes));
legendHandles=gobjects(1,numel(O.relationTypes));
for j=1:numel(O.edge)
    e=O.edge(j);
    k=find(O.relationTypes==e.relation);
    hLine=plot(ax,[x(e.src)+0.95 x(e.dst)-0.95],[y(e.src) y(e.dst)],"-", ...
        "Color",[relationColor(k,:) 0.75],"LineWidth",1.2);
    plot(ax,x(e.dst)-0.95,y(e.dst),">","Color",relationColor(k,:), ...
        "MarkerFaceColor",relationColor(k,:),"MarkerSize",4);
    legendHandles(k)=hLine;
end
for i=1:n
    nd=O.node(i);
    isControl=any(O.actionNodes==i);
    if nd.layer==1, face=[0.86 0.92 1]; elseif nd.layer==2, face=[0.88 0.97 0.88]; else, face=[1 0.93 0.82]; end
    rectangle(ax,"Position",[x(i)-0.95 y(i)-0.55 1.9 1.1],"Curvature",0.25, ...
        "FaceColor",face,"EdgeColor",[0.25 0.25 0.25],"LineWidth",1.0+1.4*isControl);
    text(ax,x(i),y(i)+0.2,nd.symbol+"  "+strrep(nd.name,"_"," "),"HorizontalAlignment","center", ...
        "FontSize",8,"FontWeight","bold");
    text(ax,x(i),y(i)-0.25,sprintf("MLP %d-%d-%d",nd.inputDim,nd.hidden,nd.outputDim), ...
        "HorizontalAlignment","center","FontSize",8,"Color",[0.2 0.2 0.2]);
end
% The output of a control node is the action mean of its axis.
xa=max(x)+2.3;
names=["\mu_x","\mu_y","\mu_z"];
for i=1:3
    k=O.actionNodes(i);
    plot(ax,[x(k)+0.95 xa-0.5],[y(k) y(k)],"k-","LineWidth",1.0);
    plot(ax,xa-0.5,y(k),"k>","MarkerFaceColor","k","MarkerSize",4);
    text(ax,xa-0.3,y(k),names(i),"HorizontalAlignment","left","FontSize",11);
end
text(ax,xa+1.4,-1.6,"z ~ N(\mu,\sigma^2),  a = a_{max} tanh(z)","HorizontalAlignment","right","FontSize",9);
text(ax,0,9.2,"observation nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
text(ax,3.2,9.2,"situation nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
text(ax,3.2*2.5,9.2,"descent suitability and control nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
legend(ax,legendHandles,O.relationTypes+" (relation MLP "+O.featureDim+"-"+O.edgeHidden+"-"+O.featureDim+")", ...
    "Location","southoutside","NumColumns",4,"FontSize",8);
title(ax,sprintf("Landing ontology as the policy network: %d node MLPs, %d relation MLPs; the control nodes output the action mean", ...
    n,numel(O.edge)),"FontSize",11);
xlim(ax,[-1.4 xa+1.6]); ylim(ax,[-9 9.8]);
end
