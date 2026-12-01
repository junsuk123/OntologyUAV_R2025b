function v = criticForward(C,obs)
% Normalised state value for each observation column (26xB -> 1xB).
% Works on numeric arrays and on dlarrays.
h=obs;
n=numel(C.W);
for i=1:n-1
    h=tanh(C.W{i}*h+C.b{i});
end
v=C.W{n}*h+C.b{n};
end
