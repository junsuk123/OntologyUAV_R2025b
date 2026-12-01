function U = estimatePolicyUncertainty(p,X,varX,O)
% Finite-difference Jacobian for selected uncertain graph features.
% Pq ~= Jx * Px * Jx'. This is a local first-order approximation.
[base,~,~]=uavrl.rgatForward(p,dlarray(single(X)),O);
q=double(extractdata(base(:)));
idx=find(varX(:)>1e-8);
J=zeros(numel(q),numel(idx));
epsFD=1e-3;
for n=1:numel(idx)
    Xp=X; Xm=X;
    Xp(idx(n))=Xp(idx(n))+epsFD;
    Xm(idx(n))=Xm(idx(n))-epsFD;
    qp=double(extractdata(uavrl.rgatForward(p,dlarray(single(Xp)),O)));
    qm=double(extractdata(uavrl.rgatForward(p,dlarray(single(Xm)),O)));
    J(:,n)=(qp(:)-qm(:))/(2*epsFD);
end
v=varX(idx);
Pq=J*diag(v)*J';
Pq=(Pq+Pq')/2+1e-9*eye(size(Pq));
K=numel(q); C=zeros(K);
for i=1:K
    for j=1:K
        sig=sqrt(max(1e-12,Pq(i,i)+Pq(j,j)-2*Pq(i,j)));
        C(i,j)=0.5*(1+erf((q(i)-q(j))/(sig*sqrt(2))));
    end
end
U.q=q; U.Pq=Pq; U.rankConfidence=C; U.J=J; U.uncertainFeatureCount=numel(idx);
end
