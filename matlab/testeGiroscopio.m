function [resumo,bias,curvas] = testeGiroscopio(modo,porta)
% testeGiroscopio() ou testeGiroscopio("esp32","/dev/ttyACM0")
if nargin<1, modo="dados"; end
if nargin<2, porta=""; end
%% 1. Teste inicial. Em repouso, espera-se velocidade nula nos três eixos.
cal=registoEnsaio(modo,porta,"20261224_113845_963",30,"Deixa a placa imóvel sobre a mesa.");
G=[cal.Gx_dps cal.Gy_dps cal.Gz_dps];
figure('Name','Giroscópio em repouso');
plot(cal.t_s,G); yline(0,'k--'); grid on
xlabel('Tempo (s)'); ylabel('Velocidade (graus/s)'); legend('X','Y','Z');
%% 2. Problema. Um desvio constante acumula ângulo ao integrar.
val=registoEnsaio(modo,porta,"20261224_114030_368",30,"Repete em repouso sem tocar na placa.");
velocidade=[val.Gx_dps val.Gy_dps val.Gz_dps];
bruto=cumtrapz(val.t_us/1e6,velocidade);
%% 3. Solução. Estimar o desvio no primeiro registo e subtraí-lo ao segundo.
% calibrarGiroscopio verifica o estado do MPU e desenha as duas integrações.
[bias,curvas,resumo]=calibrarGiroscopio(cal,val);
%% 4. Validação independente. A mesma base temporal deve dar o mesmo integral.
corrigido=cumtrapz(val.t_us/1e6,velocidade-mean(G,1));
assert(max(abs([bruto-curvas.antes_deg corrigido-curvas.depois_deg]),[],'all')<1e-6);
fprintf('Y em repouso | antes %.3f graus | depois %.3f graus\n',bruto(end,2),corrigido(end,2));
end
