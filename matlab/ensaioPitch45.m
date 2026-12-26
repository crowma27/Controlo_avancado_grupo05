function [dados,resumo] = ensaioPitch45(dados)
% Sem argumentos recolhe um ensaio. Com uma tabela reanalisa o registo.
[offset,escala]=lerSeisFaces();
if nargin==0
    input('Prepara o apoio de 45 graus. Placa horizontal e imovel. Prime Enter. ','s');
    dados = adquirirIMU(32,"",true);
end
assert(dados.t_s(end)-dados.t_s(1)>=31.95 && dados.k(1)==0,'Registo incompleto.');
r = kalmanPitch(dados,offset,escala,1,0.01,1,false);
% Os dois primeiros segundos ficam reservados para inicializacao.
inicio = (2:7:30)';
alvo = [0;-45;0;45;0];
valores = zeros(5,8);
for j = 1:5
    i = r.t>=inicio(j) & r.t<inicio(j)+2;
    assert(nnz(i)>=98,'Faltam amostras no patamar %d.',j);
    e = r.pitch(i)-alvo(j);
    valores(j,:) = [nnz(i) mean(r.pitch(i)) mean(e) sqrt(mean(e.^2)) ...
        std(r.pitch(i)) std(dados.Gy_dps(i)) mean(r.y(i)) mean(r.gyro(i))];
end
resumo = array2table([inicio alvo valores],'VariableNames', ...
    {'Inicio_s','Alvo_deg','N','MediaKF_deg','ErroMedio_deg','RMSE_deg','StdKF_deg','StdGy_dps','Acel_deg','Giro_deg'});
disp(resumo)
figure('Name','Pitch e referencias mecanicas','Color','w');
plot(r.t,r.pitch,'LineWidth',1.3); hold on; grid on
for j = 1:5
    plot(inicio(j)+[0 2],[alvo(j) alvo(j)],'r--','LineWidth',2);
end
xlabel('Tempo (s)'); ylabel('Pitch relativo (graus)');
legend('Kalman inicial','Referencia nominal','Location','best');
end
