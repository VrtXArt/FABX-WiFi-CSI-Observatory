# Documentação técnica — Observatório CSI 06

## Ambiente e reprodução

Processing 4.3.4, modo Java, biblioteca Serial; Linux com FFmpeg e xwininfo (captura X11). Dois ESP32, exemplos csi_send e csi_recv do ESP-CSI, revisão `8633d67152db2808f141cc1595970aa9cf406045`, ESP-IDF 5.5. Porta do receptor `/dev/ttyACM0`, 921600 baud (ajustar PORTA se necessário). Alimentar ambos, abrir o sketch e, se não houver dados, pressionar EN no receptor. Não é necessário regravar dispositivos já configurados. A causa da falha inicial de recepção não foi determinada.

O acervo local do FABX preserva fontes e configurações históricas, mas não constitui um projeto autônomo de compilação. Para reconstrução, obter a revisão original do ESP-CSI, usar os exemplos completos e dependências correspondentes e comparar as configurações. Os binários de aplicação isolados não incluem bootloader nem tabela de partições. Não se verificou a identidade byte a byte da flash instalada. A reprodução por terceiros ainda não foi testada.

## Matemática implementada

Cada mensagem CSI_DATA aceita contém 384 inteiros, interpretados como 192 pares Q,I. O parser verifica comprimento, RSSI finito, flag 0/1 e conversão integral dos valores. Se first_word_invalid=1, exclui os pares 0 e 1 das análises. Não se presume que todos os demais índices correspondam a subportadoras físicas válidas.

- Amplitude por par: A = sqrt(I² + Q²); amplitude média: soma das amplitudes dividida pelo número de pares incluídos.
- Fase circular do último pacote: atan2(soma Q/A, soma I/A), excluindo A=0; indefinida quando a resultante é menor ou igual a 10⁻⁶ vezes o número de pares não nulos.
- RSSI e amplitude: médias dos pacotes na janela nominal de 120 ms.
- I e Q: médias dos pares do último pacote, não médias temporais da janela.
- Diferença: amplitude média da janela atual menos a anterior.
- Variabilidade: média dos desvios-padrão populacionais de amplitude por índice na janela, sqrt(max(0,E[A²]−E[A]²)).
- Normalização móvel: (v−mín)/(máx−mín), limitada a [0,1], em até 42 janelas (~5 s); usa 0,5 quando há menos de três valores ou faixa inferior a 0,0001.

## Seis mapeamentos

1. RSSI → deslocamento horizontal.
2. Amplitude → deslocamento vertical.
3. I → horizontal (normalização móvel); Q → vertical (faixa ilustrativa −80 a 80).
4. Fase → trajetória elíptica, x=1032+190 cos(fase), y=495+150 sin(fase).
5. Diferença de amplitude → diâmetro 18–115.
6. Variabilidade → luminosidade 30–255.

A esfera interpola 16% da distância ao alvo por quadro. Os mapeamentos não representam coordenadas físicas; a fase bruta não representa distância. A visualização espectral é amplitude por índice recebido, não uma identificação calibrada de frequências.

Teclas 1–6 ou clique nos painéis: seleção; espaço: pausa visual; R: limpa referências e trilha; V: espectro; G: inicia/encerra gravação; S: PNG. Registros em Desktop/FABX_Observatorio_CSI_Registros. CSV resumido nominalmente a cada 500 ms; CSV bruto por pacote aceito.

## Sessão de referência

CSI_20261227_203250: relatório de 173,83 s, 10453 pacotes aceitos e zero rejeitados. Conferência dos CSVs: 10453 linhas brutas de 387 campos (tempo, RSSI, flag, 384 inteiros); todos os flags=1, valores brutos entre −128 e 127; 342 linhas resumidas de 28 campos; tempos não decrescentes em ambos. São 4013952 valores brutos registrados. A contagem de rejeições não mede perdas de rádio. Os CSVs têm cadências distintas e não garantem reconstrução exata de todas as janelas.

Vídeo: 45665563 bytes, duração de contêiner 174,4 s (ffprobe). FFmpeg retornou 255; o arquivo foi finalizado segundo o log, mas não foi feita nesta conferência decodificação integral. Não há marcação independente dos movimentos.

Integridade: Referencias/SHA256_PUBLICO.txt registra as assinaturas dos arquivos disponibilizados. Os relatórios públicos tiveram caminhos pessoais anonimizados. Os firmwares históricos permanecem no acervo local, aguardando revisão das condições de redistribuição.
