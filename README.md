# Teleoperação do Unitree G1 • Grupo 05

O comando usa uma IMU e um ESP32-C6. O pitch controla o avanço ou o recuo e o yaw relativo controla a velocidade de rotação do G1 no MuJoCo.

## Por onde começar

| Objetivo | Abrir | Resultado |
|---|---|---|
| Seguir o código do comando | [Guia_G1.docx](Guia_G1.docx) | Resumo do projeto e guia dos ficheiros Python |
| Ler o relatório | [relatorio/main.pdf](relatorio/main.pdf) | Experiências, equações, resultados e limitações |
| Reproduzir os resultados sem placa | [matlab/EXECUTAR.md](matlab/EXECUTAR.md) | Tabelas e gráficos a partir dos registos originais |
| Recolher dados ou testar a placa | [testes/EXECUTAR.md](testes/EXECUTAR.md) | Seleção do programa a carregar no Arduino IDE |
| Conduzir o G1 | [deploy/EXECUTAR.md](deploy/EXECUTAR.md) | Simulação com gestos de teste ou com Bluetooth |
| Verificar o estimador e o recetor | [verificacao/EXECUTAR.md](verificacao/EXECUTAR.md) | Testes C++ e Python sem placa |
| Preparar a demonstração | [VIDEO.md](VIDEO.md) | Sequência para a gravação dos dois planos |

Para rever o desenvolvimento, começar pelo MATLAB. Para jogar com a placa já programada com imu_ble, basta seguir o guia de deploy. O MATLAB não precisa de ficar aberto.

## Organização

A pasta deploy contém a integração Python, o jogo, a configuração e a política pré-treinada. O modelo do G1 e as malhas ficam em resources. Conservar estes caminhos ao extrair o ZIP. O cenário e a política foram fornecidos com o projeto da disciplina. A licença está em LICENSE.

Os registos de calibração correspondem à montagem ensaiada. Se mudar a IMU ou a sua posição, confirmar o alinhamento, refazer a calibração e rever as constantes nos dois ficheiros Estimador.h antes de comparar os resultados.

Para recompilar o relatório, executar na raiz do projeto com LaTeX e o suporte para português instalados.

~~~bash
cd relatorio
latexmk -pdf -interaction=nonstopmode -halt-on-error main.tex
~~~
