function plotOntology(O)
% Draw the landing ontology as the policy network: every node box is a node
% MLP (input - hidden - output width under its name), every arrow an edge
% MLP, coloured by relation type; the fixed action composition is on the right.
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
    if nd.layer==1, face=[0.86 0.92 1]; elseif nd.layer==2, face=[0.88 0.97 0.88]; else, face=[1 0.93 0.82]; end
    rectangle(ax,"Position",[x(i)-0.95 y(i)-0.55 1.9 1.1],"Curvature",0.25, ...
        "FaceColor",face,"EdgeColor",[0.25 0.25 0.25],"LineWidth",1.0);
    text(ax,x(i),y(i)+0.2,nd.symbol+"  "+strrep(nd.name,"_"," "),"HorizontalAlignment","center", ...
        "FontSize",8,"FontWeight","bold");
    text(ax,x(i),y(i)-0.25,sprintf("MLP %d-%d-%d",nd.inputDim,nd.hidden,O.featureDim), ...
        "HorizontalAlignment","center","FontSize",8,"Color",[0.2 0.2 0.2]);
end
% Fixed action composition.
xa=3.2*4+0.4;
rules=["\mu_x = q_{x+} - q_{x-}","\mu_z = hold - E \cdot q_{descend}","\mu_y = q_{y+} - q_{y-}"];
from=[O.index.Lx,O.index.D,O.index.Ly];
ya=[y(O.index.Lx),0,y(O.index.Ly)];
for i=1:3
    plot(ax,[x(from(i))+0.95 xa-1.25],[y(from(i)) ya(i)],"k-","LineWidth",1.0);
    rectangle(ax,"Position",[xa-1.25 ya(i)-0.5 2.5 1.0],"FaceColor",[0.95 0.95 0.95], ...
        "EdgeColor","k","LineStyle","--");
    text(ax,xa,ya(i),rules(i),"HorizontalAlignment","center","FontSize",9);
end
% The gate E of DescentSuitability enters the vertical rule directly.
plot(ax,[x(O.index.E)+0.5 x(O.index.E)+0.9 xa-1.7 xa-1.25],[-0.55 -0.95 -0.95 -0.4], ...
    "k:","LineWidth",1.2);
text(ax,(x(O.index.E)+xa)/2,-1.2,"gate E","HorizontalAlignment","center","FontSize",8);
text(ax,xa,-1.6,"a = a_{max} tanh(z),  z ~ N(\mu,\sigma^2)","HorizontalAlignment","center","FontSize",9);
text(ax,xa,9.2,"fixed composition","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
text(ax,0,9.2,"observation nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
text(ax,3.2,9.2,"situation nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
text(ax,3.2*2.5,9.2,"decision nodes","HorizontalAlignment","center","FontSize",9,"FontAngle","italic");
legend(ax,legendHandles,O.relationTypes+" (edge MLP "+O.featureDim+"-8-"+O.featureDim+")", ...
    "Location","southoutside","NumColumns",4,"FontSize",8);
title(ax,sprintf("Landing ontology as the policy network: %d node MLPs, %d edge MLPs", ...
    n,numel(O.edge)),"FontSize",11);
xlim(ax,[-1.4 xa+1.6]); ylim(ax,[-9 9.8]);
end
