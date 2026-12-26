function [r,parametros,patamares] = testePitch(modo,porta,offset,escala)
% testePitch() ou testePitch("esp32","",offset,escala)
if nargin<1, modo="dados"; end
if nargin<2, porta=""; end
if nargin<3
    disp('A usar as seis faces guardadas no projeto.');
    [offset,escala]=lerSeisFaces();
elseif nargin~=4
    error('Indica offset e escala em conjunto.');
end
%% 1. Teste inicial. Comparar a inclinação pela gravidade com a integração.
d=registoEnsaio(modo,porta,"20261224_125133_414",15, ...
    "Repouso 3 s. Inclina em torno de Y, mantém de 6 a 11 s e regressa.");
t=d.t_s-d.t_s(1); inicio=t<2;
A=([d.Ax_g d.Ay_g d.Az_g]-offset)./escala;
angulo=atan2d(-A(:,1),hypot(A(:,2),A(:,3)));
giro=cumtrapz(t,d.Gy_dps-mean(d.Gy_dps(inicio)));
figure('Name','Pitch antes da fusão');
plot(t,[angulo-mean(angulo(inicio)) giro-mean(giro(inicio))]);
grid on; xlabel('Tempo (s)'); ylabel('Pitch (graus)'); legend('Acelerómetro','Giroscópio');
%% 2. Solução. Prever pelo giroscópio e corrigir com o acelerómetro.
% Em kalmanPitch, xp e Pp são (1) e (2). L é (3), x é (4) e P usa
% a forma de Joseph de (5). R é a variância angular inicial em graus^2.
[r,parametros]=kalmanPitch(d,offset,escala);
%% 3. Validação. Separar o regresso do ensaio com alvos manuais.
fim=t>t(end)-1;
disp(array2table(mean(r{fim,{'y','gyro','pitch'}},1),'VariableNames',{'Acel_deg','Giro_deg','KF_deg'}));
patamares=table();
if string(modo)=="dados"
    pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
    [~,patamares]=ensaioPitch45(readtable(fullfile(pasta,'imu_20261224_171811_761.csv')));
end
end
