function [resultado, parametros] = kalmanPitch(d,offset,escala,fatorR,sigmaB,fatorQ,mostrar)
% Uso: [resultado,parametros] = kalmanPitch(dadosDinamicos,offset,escala);
% d vem de adquirirIMU. Manter a placa imovel nos primeiros 2 s.
% Modelo de pitch em torno de Y, para movimentos que nao atravessem +/-90 graus.
% fatorQ multiplica a matriz Q completa. mostrar=false suprime os graficos e a consola.
if nargin<6, fatorQ = 1; end
if nargin<7, mostrar = true; end
validateattributes(fatorQ,{'numeric'},{'scalar','finite','positive'});
if nargin<4, fatorR = 1; end
if nargin<5, sigmaB = 0.01; end % (graus/s)/sqrt(s), hipotese inicial
validateattributes(fatorR,{'numeric'},{'scalar','finite','positive'});
validateattributes(sigmaB,{'numeric'},{'scalar','finite','nonnegative'});
t = d.t_s-d.t_s(1);
a = ([d.Ax_g d.Ay_g d.Az_g]-reshape(offset,1,3))./reshape(escala,1,3);
u = d.Gy_dps; % Leitura original, o estado b ja inclui o bias total.
assert(t(end)>4 && all(diff(t)>0) && all(diff(d.k)==1) && ...
    all(isfinite([a u t]),'all'),'Verifica duracao, lacunas e leituras da IMU.');
% 1. Referencia inicial e variancias em repouso.
inicio = t<2;
m = nnz(inicio);
assert(m>=2,'Faltam amostras iniciais.');
angulo = atan2d(-a(:,1),hypot(a(:,2),a(:,3)));
y = angulo-mean(angulo(inicio));
b0 = mean(u(inicio));
R0 = var(y(inicio));
R = fatorR*R0;
varG = var(u(inicio));
assert(R>0,'Variancia nula do acelerometro. Verifica o registo.');
% 2. Estado [pitch relativo; bias total]. Os primeiros 2 s so inicializam.
x = [0;b0];
P = diag([R0 varG/m]);
C = [1 0];
N = numel(t);
X = nan(2,N); X(:,m) = x;
inovacao = nan(N,1); ganho = nan(N,1);
for k = m+1:N
    dt = t(k)-t(k-1);
    Ad = [1 -dt; 0 1];
    Bd = [dt;0];
    Q = fatorQ*diag([dt^2*varG sigmaB^2*dt]);
    % Equações (1) e (2) da aula. Previsão do estado e da covariância.
    xp = Ad*x + Bd*u(k-1);
    Pp = Ad*P*Ad' + Q;
    % Inovação e ganho de Kalman, equação (3).
    inovacao(k) = y(k)-C*xp;
    L = Pp*C'/(C*Pp*C'+R);
    % Equações (4) e (5). Correção e forma de Joseph da covariância.
    x = xp + L*inovacao(k);
    F = eye(2)-L*C;
    P = F*Pp*F' + L*R*L';
    X(:,k) = x;
    ganho(k) = L(1);
end
% Reproduzir a referencia do ensaio anterior (trapezios, bias fixo).
gyro = cumtrapz(t,u-b0);
gyro = gyro-mean(gyro(inicio));
pitch = X(1,:)'; bias = X(2,:)';
resultado = table(t,y,gyro,pitch,bias,inovacao,ganho);
parametros = struct('b0',b0,'R0',R0,'R',R,'varG',varG,'sigmaB',sigmaB,'fatorQ',fatorQ);
if ~mostrar, return; end
fim = t>t(end)-1;
fprintf('R = %.6f | varG = %.6f | bias inicial = %.5f graus/s\n',R,varG,b0);
fprintf('Ultimo segundo: A = %.3f | G = %.3f | KF = %.3f graus\n', ...
    mean(y(fim)),mean(gyro(fim)),mean(pitch(fim)));
fprintf('Bias final estimado = %.5f graus/s\n',bias(end));
figure('Name','Kalman - pitch e bias','Color','w');
tiledlayout(2,1);
nexttile
plot(t,y,t,gyro,t,pitch,'LineWidth',1.1); grid on
ylabel('Pitch relativo (graus)'); legend('Acelerometro','Giroscopio','Kalman');
nexttile
plot(t,bias,'LineWidth',1.2); yline(b0,'--'); grid on
ylabel('Bias Y (graus/s)'); xlabel('Tempo do ESP32 (s)');
end
