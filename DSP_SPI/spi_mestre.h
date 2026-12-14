/*
 * spi_mestre.h
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 * Lado DSP (F28379D) da comunicacao SPI: o SPI-B, como mestre, troca um
 * pacote de 64 palavras com o MCU MSP432E401Y a cada 1 ms.
 * Formato do pacote em spi_protocolo.h (igual no MCU).
 *
 * COMO USAR (tudo dentro da mesma interrupcao, a isr_comm do main.c):
 *
 *   Spi_init();                               // uma vez, no main
 *
 *   isr_comm (Timer1 a SPI_SERVICE_HZ = 5 kHz):
 *     if (Spi_service())                      // da "true" 1 vez por ms
 *     {
 *         e = Spi_recebeEco();                // != 0 se chegou eco novo
 *         m = Spi_recebeMcu();                // != 0 se chegou mensagem nova do MCU
 *
 *         Spi_tx.f[0] = ...;                  // o que o DSP vai mandar
 *         Spi_publica();                      // vai no proximo pacote
 *     }
 *
 * WATCH (o que olhar para achar problema):
 *   Spi_diag   enlace com o MCU e erros
 *   Spi_tx     o que o DSP esta mandando
 *   Spi_eco    o que o MCU recebeu do DSP e devolveu
 *   Spi_mcu    a mensagem do MCU
 *
 * LIGACAO (LAUNCHXL-F28379D -> MSP-EXP432E401Y):
 *   GPIO65 SPICLKB   -> MCU PD3   clock
 *   GPIO63 SPISIMOB  -> MCU PD0   dados DSP -> MCU
 *   GPIO64 SPISOMIB  <- MCU PD1   dados MCU -> DSP
 *   GPIO66 CS        -> MCU PD2   "chip select" (baixo = pacote)
 *   GND              -- MCU GND   terra comum (OBRIGATORIO)
 */

#ifndef SPI_MESTRE_H_
#define SPI_MESTRE_H_

#include <stdint.h>
#include <stdbool.h>
#include "driverlib.h"
#include "device.h"
#include "spi_protocolo.h"

// -----------------------------------------------------------------------------
// Configuracao
// -----------------------------------------------------------------------------
#define SPI_BASE_DSP            SPIB_BASE
#define SPI_BITRATE             2000000UL   // 2 MHz: bloco de 16 palavras em 128 us
#define SPI_PIN_CS              66U
#define SPI_SERVICE_HZ          5000U       // Spi_service a 5 kHz (5 chamadas = 1 pacote = 1 ms)
#define SPI_TIMEOUT_MS          10U         // mensagem sem seq novo por 10 ms -> ok = 0
#define SPI_MCU_TIMEOUT_MS      20U         // MCU sem pacote valido por 20 ms -> link_mcu = 0

// -----------------------------------------------------------------------------
// Mensagem (14 palavras, mesma ordem de spi_protocolo.h)
// -----------------------------------------------------------------------------
typedef struct
{
    uint16_t seq;                   // contador de publicacoes (muda a cada ms)
    uint16_t flags;                 // livre
    uint16_t estado;                // livre
    uint16_t aux;                   // livre
    float    f[SPI_N_FLOATS];       // 5 numeros
} st_Spi_Msg;

// Situacao de uma mensagem recebida (eco ou MCU)
typedef struct
{
    st_Spi_Msg msg;                 // ultima mensagem recebida
    uint16_t ok;                    // 1 = seq mudou ha menos de 10 ms
    uint16_t idade_ms;              // ms desde a ultima mensagem nova
    uint16_t novo;                  // mensagem nova ainda nao lida
    uint16_t tem_dado;              // ja recebeu alguma mensagem
    uint32_t recebidas;             // mensagens novas recebidas
    uint32_t puladas;               // seq pulou (mensagens perdidas)
    uint32_t quedas;                // vezes que ok caiu de 1 para 0
} st_Spi_Rx;

// Diagnostico
typedef struct
{
    uint16_t link_mcu;              // 1 = MCU respondendo no SPI
    uint16_t mcu_ve_dsp;            // 1 = o MCU diz que recebe pacotes validos do DSP
    uint16_t mcu_idade_ms;          // ms desde o ultimo pacote valido do MCU
    uint16_t mcu_err_crc;           // erros de CRC que o MCU viu nos pacotes do DSP
    uint16_t mcu_err_sof;           // pacotes sem SOF que o MCU viu
    uint16_t mcu_pkt_ok;            // pacotes validos que o MCU recebeu (16 bits)
    uint32_t pacotes;               // pacotes SPI validos (+1000 por segundo)
    uint32_t err_sof;               // pacote sem marca de inicio (MCU desligado / fio solto)
    uint32_t err_crc;               // CRC errado (ruido no SPI)
    uint32_t err_fifo;              // bloco SPI nao terminou a tempo
    uint32_t publicadas;            // chamadas de Spi_publica
} st_Spi_Diag;

extern st_Spi_Msg   Spi_tx;
extern st_Spi_Rx    Spi_eco;
extern st_Spi_Rx    Spi_mcu;
extern st_Spi_Diag  Spi_diag;

// -----------------------------------------------------------------------------
// Funcoes
// -----------------------------------------------------------------------------
void               Spi_init(void);              // configura pinos e SPI-B
bool               Spi_service(void);           // chamar a 5 kHz; true 1 vez por ms
void               Spi_publica(void);           // Spi_tx vai no proximo pacote
const st_Spi_Msg  *Spi_recebeEco(void);         // eco novo, ou 0
const st_Spi_Msg  *Spi_recebeMcu(void);         // mensagem nova do MCU, ou 0

#endif /* SPI_MESTRE_H_ */
