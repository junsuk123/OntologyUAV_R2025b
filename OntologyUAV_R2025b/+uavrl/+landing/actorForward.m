function [mu,aux] = actorForward(A,in,O)
% Mean of the latent (pre-tanh) action, one column per sample.
%   in   graph inputs (44xB, uavrl.landing.graphInputs) for the "ontology"
%        and "semantic_mlp" actors, observations (26xB) for "mlp"
% Works on numeric arrays and on dlarrays.
%
% "ontology": the policy is the composition the ontology prescribes and
% nothing else.
%   message of relation i->j   m_ij = g_ij(h_i)                 (relation MLP)
%   node j                     h_j  = f_j([x_j; m_ij ...])      (node MLP)
% in the order of the DAG, so a node only ever sees its own inputs and the
% nodes the ontology connects to it. The control nodes end the graph, and
% their outputs are the action mean (ENU, up is positive):
%   mu_x = h_Lx   HorizontalControl_X
%   mu_y = h_Ly   HorizontalControl_Y
%   mu_z = h_D    VerticalControl
%
% aux (optional): aux.nodeFeatures, the output of every node.
if O.actor~="ontology"
    h=in;
    n=numel(A.mlp.W);
    for i=1:n-1
        h=tanh(A.mlp.W{i}*h+A.mlp.b{i});
    end
    mu=A.mlp.W{n}*h+A.mlp.b{n};
    aux=struct();
    return
end

n=numel(O.nodeKey);
h=cell(1,n);
for i=1:n
    rows=O.nodeRows{i};
    first=true;
    if ~isempty(rows)
        x=in(rows,:);
        first=false;
    end
    for j=O.nodeIn{i}
        m=mlp(A.edge.(O.edgeKey{j}),h{O.edgeSrc(j)});
        if first, x=m; first=false; else, x=[x;m]; end %#ok<AGROW>
    end
    h{i}=mlp(A.node.(O.nodeKey{i}),x);
end
k=O.actionNodes;
mu=[h{k(1)};h{k(2)};h{k(3)}];
if nargout>1
    aux.nodeFeatures=h;
end
end

function y = mlp(p,x)
y=p.W2*tanh(p.W1*x+p.b1)+p.b2;
end
