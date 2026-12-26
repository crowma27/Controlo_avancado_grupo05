function r = reproduzirProjeto(completo)
% Reproduz os registos guardados sem abrir uma porta serie.
% reproduzirProjeto(true) acrescenta os ensaios de sensibilidade e diagnostico.
if nargin==0, completo=false; end
pasta=fullfile(fileparts(mfilename('fullpath')),'dados');
ler=@(nome) readtable(fullfile(pasta,nome));
[r.biasG,~,r.giroscopio]=calibrarGiroscopio();
[r.acelerometro,offset,escala]=validarAcelerometro();
[r.pitch,r.paramPitch]=kalmanPitch(ler('imu_20261224_125133_414.csv'),offset,escala);
[~,r.patamaresPitch]=ensaioPitch45(ler('imu_20261224_171811_761.csv'));
[r.yaw,r.resumoYaw,r.paramYaw]=kalmanYaw();
[r.campo,r.curvas]=validarCampoYaw();
% Mesma importancia por patamar. As referencias manuais sao nominais.
[r.variarR,r.variarQ]=sintonizarYaw();
r.variarR.RMSEnominal_deg=erroNominal(r.variarR);
r.variarQ.RMSEnominal_deg=erroNominal(r.variarQ);
disp(r.variarR); disp(r.variarQ)
assert(height(r.pitch)==750 && height(r.yaw)==2000);
assert(all(abs(r.campo.ComArranque-[0.095957;-5.5666])<0.01), ...
    'Verificar os dados e parametros da referencia magnetica.');
if completo
    [r.pitchR,r.pitchQ]=sintonizarPitch();
    [r.magnetometro,r.modelo,r.ajustes]=testeMagnetometro();
    r.local1=compararLocaisMag(ler('imu_20261224_181814_346.csv'));
    r.local2=compararLocaisMag(ler('imu_20261224_182202_042.csv'));
    d=ler('imu_20261225_140639_977.csv');
    figure('Name','Amostragem'); plot(d.t_s(2:end),diff(d.t_us)/1000);
    xlabel('Tempo (s)'); ylabel('Intervalo (ms)'); grid on
    figure('Name','Pitch | ganho e inovação');
    subplot(2,1,1); plot(r.pitch.t,r.pitch.ganho); grid on; ylabel('Ganho angular');
    subplot(2,1,2); plot(r.pitch.t,r.pitch.inovacao); grid on
    xlabel('Tempo (s)'); ylabel('Inovação (graus)');
    [r.periodos,r.diagnostico]=analisarGanhoYaw(r.yaw,r.paramYaw);
    [r.deriva,r.curvas120]=diagnosticarYaw120();
end
end

function e=erroNominal(t)
d=[t.Patamar1_deg t.Patamar2_deg t.Regresso_deg]-[-90 90 0];
d=mod(d+180,360)-180;
e=sqrt(mean(d.^2,2));
end
