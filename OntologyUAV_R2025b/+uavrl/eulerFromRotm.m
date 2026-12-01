function e = eulerFromRotm(R)
theta=asin(max(-1,min(1,-R(3,1))));
if abs(cos(theta))>1e-6
    phi=atan2(R(3,2),R(3,3));
    psi=atan2(R(2,1),R(1,1));
else
    phi=0;
    psi=atan2(-R(1,2),R(2,2));
end
e=[phi;theta;psi];
end
