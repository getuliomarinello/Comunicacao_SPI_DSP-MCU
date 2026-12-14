# Comunicação SPI entre DSP e MCU

> **Resumo:** Este repositório contém o firmware da comunicação **SPI** entre o **DSP** (TMS320F28379D) e o **MCU** (MSP432E401Y) de um agente da microrrede do Laboratório de Microrredes da Unioeste, desenvolvido em pesquisa de Iniciação Científica. A cada 1 ms, o DSP (mestre) e o MCU (escravo) trocam um pacote de 64 palavras de 16 bits, verificado por CRC16. O MCU devolve ao DSP um eco da mensagem recebida, o que permite conferir o caminho e medir o tempo de ida e volta DSP → MCU → DSP.

---

## 📑 Sumário

- [Como funciona](#-como-funciona)
- [Estrutura do repositório](#-estrutura-do-repositório)
- [Hardware e ferramentas](#-hardware-e-ferramentas)
- [Ligação DSP → MCU](#-ligação-dsp--mcu)
- [Como usar](#-como-usar)
- [LEDs](#-leds)
- [Protocolo](#-protocolo)
- [Código de terceiros](#-código-de-terceiros)

---

## 🔄 Como funciona

```
DSP ──SPI (mensagem do DSP)──────────────► MCU
DSP ◄──SPI (eco + mensagem do MCU)──────── MCU
```

1. O DSP envia um número, o `meu_valor`.
2. O MCU guarda a mensagem e a devolve no eco. O DSP vê o número de volta em `meu_valor_voltou`.
3. O MCU também envia o seu próprio número, o `mcu_valor`, que aparece no DSP em `valor_do_mcu`.
4. O DSP mede o **tempo de ida e volta** DSP → MCU → DSP, com um ping a cada 10 ms.

---

## 📁 Estrutura do repositório

```
Comunicação DSP-MCU/
├── DSP_SPI/     → projeto do DSP (mestre do SPI)
└── MCU_SPI/     → projeto do MCU (escravo do SPI)
```

Cada pasta é um projeto do Code Composer Studio (CCS).

| Arquivo | Placa | Função |
|---|---|---|
| `main.c` | DSP | Envia o valor, lê o eco e a mensagem do MCU e mede o ping |
| `spi_mestre.c` / `.h` | DSP | SPI-B mestre: um pacote de 64 palavras a cada 1 ms |
| `main.c` | MCU | Guarda a mensagem do DSP, monta o eco e publica a mensagem do MCU |
| `spi_escravo.c` / `.h` | MCU | SSI2 como escravo SPI, por interrupção |
| `spi_protocolo.h` | ambas | Formato do pacote e CRC16 (idêntico nos dois projetos) |
| `zzWatch_*.txt` | ambas | Variáveis para importar na janela Watch do CCS |

---

## 🧰 Hardware e ferramentas

| Item | Uso |
|---|---|
| **LAUNCHXL-F28379D** | DSP. O programa roda da RAM. |
| **MSP-EXP432E401Y** | MCU. O programa fica gravado na flash. |
| **Code Composer Studio 21** | IDE para compilar e gravar. |
| **C2000Ware 26.01** | Bibliotecas do DSP. |
| **SimpleLink MSP432E4 SDK 4.20.00.12** | Bibliotecas do MCU. |

---

## 🔌 Ligação DSP → MCU

São 5 fios:

| DSP | Sinal | MCU |
|---|:---:|---|
| GPIO65 | CLK → | PD3 |
| GPIO63 | SIMO → | PD0 |
| GPIO64 | ← SOMI | PD1 |
| GPIO66 | CS → | PD2 |
| GND | GND | GND |

> ⚠️ O **GND comum é obrigatório**.

---

## ▶️ Como usar

1. **Ligue os 5 fios** conforme a tabela acima.
2. **Importe os dois projetos no CCS** em *File → Import Projects*.
3. **Grave o MCU** (`MCU_SPI`) com *Debug → Resume*. Sem o DSP, o LED D1 pisca rápido.
4. **Rode o DSP** (`DSP_SPI`) com *Debug → Resume* e importe o `zzWatch_DSP_SPI.txt` na janela Watch.
5. **Teste:**
   - no DSP, escreva `meu_valor = 3.25`;
   - no DSP, deve aparecer `meu_valor_voltou = 3.25`;
   - no MCU, deve aparecer `valor_do_dsp = 3.25`;
   - no MCU, mude `mcu_valor`, e o DSP deve mostrar o novo valor em `valor_do_mcu`.

---

## 💡 LEDs

| LED | O que significa |
|---|---|
| **MCU D1** | Pisca a 1 Hz quando o DSP está conversando, e a 5 Hz quando não há DSP |
| **MCU D2** | Aceso quando o MCU recebe pacotes válidos do DSP |
| **DSP azul** (GPIO31) | Pisca a ~2 Hz quando chegam ecos novos do MCU |
| **DSP vermelho** (GPIO34) | Aceso quando não há conversa com o MCU (confira os fios e o GND) |

---

## 📦 Protocolo

<details>
<summary><b>Mensagem</b> (14 palavras de 16 bits)</summary>

```
seq | flags | estado | aux | f[0] f[1] f[2] f[3] f[4]
```

- `seq` muda a cada publicação (1 ms). Se ficar parado por 10 ms, quem mandou é considerado caído.
- `f[0..4]` são 5 números float.
- O DSP usa `f[0]` para o `meu_valor` e `aux` para o número do ping.

</details>

<details>
<summary><b>Pacote SPI</b> (64 palavras a cada 1 ms, 2 MHz, full-duplex)</summary>

| Palavra | DSP → MCU | MCU → DSP |
|---|---|---|
| w0 | `0xA5 << 8 \| seq` (início) | `0xA5 << 8 \| seq` |
| w1 | livre | flags (bit 0 = MCU recebendo o DSP) |
| w2–w15 | mensagem do DSP | eco da mensagem do DSP |
| w16–w29 | zeros | mensagem do MCU |
| w30–w59 | zeros | zeros |
| w60–w62 | zeros | erros de CRC, erros de início e pacotes válidos vistos pelo MCU |
| w63 | CRC16 | CRC16 |

- O pacote vai em 4 blocos de 16 palavras, porque a FIFO do SPI do DSP tem 16 posições.
- O CRC16 é o CRC16-CCITT (polinômio 0x1021, início 0xFFFF), calculado sobre w0–w62.

</details>

Os detalhes estão nos comentários de `spi_protocolo.h`.

---

## 📄 Código de terceiros

Alguns arquivos são da **Texas Instruments** e mantêm as licenças originais nos cabeçalhos:

- **DSP:** a pasta `device/` (C2000Ware, licença BSD).
- **MCU:** `system_msp432e401y.c`, `gcc/startup_msp432e401y_gcc.c` e `msp432e401y.lds` (SimpleLink MSP432E4 SDK, licença BSD).
