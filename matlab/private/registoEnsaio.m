function d = registoEnsaio(modo,porta,id,segundos,instrucao)
% Um único ponto de entrada para dados reais, guardados ou recebidos por USB.
arguments
    modo (1,1) string {mustBeMember(modo,["dados","esp32"])}
    porta (1,1) string
    id (1,1) string
    segundos (1,1) double
    instrucao (1,1) string
end
if modo=="esp32"
    assert(porta~="simular","Indica a porta USB da placa real.");
    fprintf('\n%d s | %s\n',segundos,instrucao);
    input('Enter para começar. ','s');
    d=adquirirIMU(segundos,porta);
else
    pasta=fullfile(fileparts(fileparts(mfilename('fullpath'))),'dados');
    d=readtable(fullfile(pasta,"imu_"+id+".csv"));
end
assert(height(d)>1 && all(diff(d.k)==1) && all(diff(d.t_s)>0), ...
    'Verificar a sequência das amostras e o tempo.');
end
