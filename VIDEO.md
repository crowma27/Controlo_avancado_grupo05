# Vídeo demonstrativo · Grupo 05

## Preparação

Gravar a janela do MuJoCo e a imagem da breadboard em simultâneo. Uma forma simples é usar uma única cena no OBS com captura da janela e uma câmara apontada para a mesa. Posicionar a câmara num canto sem cobrir o G1, a meta, o comando de velocidade ou a pontuação. Usar uma marca de orientação bem visível na placa e uma marca correspondente na mesa. Deixar folga no cabo.

Abrir o jogo com a ligação BLE real. Confirmar que os ângulos aparecem no ecrã. Abrir o monitor série a 115200 baud para repetir a calibração com R depois de começar a gravação. Se forem usadas duas gravações, fazer um gesto visível em ambas antes da calibração e alinhar as imagens por esse evento. Manter a duração real dos dois planos.

## Sequência contínua

| Momento | Ação da mão | O que deve ficar visível |
|---|---|---|
| Calibração | Com a placa horizontal e imóvel, enviar R. Aguardar o fim da calibração. | Placa nivelada e estado CALIBRAR seguido da indicação dos ângulos. |
| Repouso | A partir do fim da calibração, manter a placa imóvel durante pelo menos cinco segundos completos. | As duas referências de velocidade a zero. |
| Aproximação | Rodar suavemente para alinhar com a meta. Inclinar 15° a 25° para avançar e ajustar a direção. | Resposta do G1 e passagem pelos obstáculos. |
| Chegada | Atingir a zona laranja e recentrar a placa. | Mudança de pontuação ou aparecimento da meta seguinte. |

Antes da entrega, reproduzir o vídeo e confirmar a sincronização, a legibilidade, os cinco segundos completos e a chegada. Se houver cortes, preservar a ordem e o intervalo de repouso. Evitar apresentar uma execução com a opção de demonstração como teleoperação física.
