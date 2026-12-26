function lim = toleranciaXY(modelo,registos)
% Estimar a tolerância apenas com as quatro direções usadas no ajuste XY.
assert(rcond(modelo.B)>1e-8,'Calibração XY singular.');
rho=cell(4,1); indices=[1 2 3 5];
for j=1:4
    d=registos{indices(j)};
    U=([d.Mx_al d.My_al]-modelo.centro)/modelo.B;
    rho{j}=vecnorm(U,2,2);
end
lim=3*sqrt(mean((vertcat(rho{:})-1).^2));
assert(isfinite(lim) && lim>0,'Rever as leituras de calibração.');
end
