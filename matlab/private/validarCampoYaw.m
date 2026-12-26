function [resumo,curvas] = validarCampoYaw()
% Compara os mesmos incrementos ZARU com e sem correcao magnetica do rumo.
[~,~,curvas]=compararYawSeparado();
pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
s=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'modelo');
nomes=["imu_20261225_131154_379.csv","imu_20261225_140639_977.csv"];
% Calibracao estatica independente dos dois registos dinamicos.
cal=load(fullfile(pasta,'rumoXY_20261225_132929_086.mat'),'registos');
lim=toleranciaXY(s.modelo,cal.registos);
fprintf('Banda experimental XY: %.4f a %.4f\n',1-lim,1+lim);
dur=[40 120]; valores=zeros(2,8);
figure('Name','Validacao da referencia magnetica','Color','w');
tiledlayout(2,2);
for j=1:2
    d=readtable(fullfile(pasta,nomes(j)));
    r=curvas{j}; t=r.t;
    [seguro,yaw,aceita,ganho,nu,rho,usar,inicial]=corrigirRumo(d,r,s.modelo,lim);
    % Comparar as médias finais. A variante com teste no arranque mantém ZARU se o campo inicial falhar.
    fim=t>=dur(j)-5;
    valores(j,:)=[dur(j) inicial usar nnz(aceita) mean(r.zaru(fim)) ...
        mean(r.yaw(fim)) mean(yaw(fim)) mean(seguro(fim))];
    r.rho=rho; r.porAmostra=yaw; r.comArranque=seguro;
    r.aceitaNorma=aceita; r.aceitaArranque=aceita & usar;
    r.inovacaoNorma=nu; r.ganhoNorma=ganho; curvas{j}=r;
    nexttile(j); plot(t,rho); yline([1-lim 1+lim],'--'); grid on
    title(sprintf('%d s',dur(j))); ylabel('Norma XY')
    nexttile(j+2); plot(t,[r.zaru yaw]); grid on; xlabel('Tempo (s)');
    ylabel('Rumo (graus)'); legend('ZARU','Teste por amostra');
end
resumo=array2table(valores,'VariableNames',{'Tempo_s','NormaInicial','UsarMag',...
    'AceitesPorAmostra','ZARU','Separado','PorAmostra','ComArranque'});
disp(resumo)
end
