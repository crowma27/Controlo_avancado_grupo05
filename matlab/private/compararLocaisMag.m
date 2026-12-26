function resumo = compararLocaisMag(d)
% Compara tres janelas de 3 s de um percurso A-B-A com orientacao fixa.
% Usar compararLocaisMag(dadosDeslocamento) ou passar outra tabela de 25 s.
t = d.t_s-d.t_s(1);
M = [d.Mx_al d.My_al d.Mz_al];
inicio = [0;11;21];
medias = zeros(3,3); dispersao = medias;
n = zeros(3,1);
for j=1:3
    i = t>=inicio(j) & t<inicio(j)+3 & all(isfinite(M),2) & bitand(d.estado,14)==0;
    n(j) = nnz(i);
    assert(n(j)>1,'Sem dados suficientes na janela %d.',j);
    medias(j,:) = mean(M(i,:),1);
    dispersao(j,:) = std(M(i,:),0,1);
end
distancia = vecnorm(medias-medias(1,:),2,2);
resumo = array2table([inicio n medias dispersao distancia],'VariableNames',...
    {'Inicio_s','N','Mx','My','Mz','StdX','StdY','StdZ','DistanciaA'},...
    'RowNames',{'A_inicial','B','A_regresso'});
disp(resumo)
figure('Name','Deslocamento A-B-A','Color','w');
plot(t,M); grid on; xlabel('Tempo (s)'); ylabel('Campo alinhado (contagens)');
legend('X','Y','Z');
xline([0 3 11 14 21 24],'--','HandleVisibility','off');
end
