/*
 * spi_protocolo.h
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 * Formato do pacote SPI trocado entre o DSP (mestre) e o MCU (escravo).
 * >>> Arquivo IDENTICO no DSP (C28x) e no MCU (MSP432E4). <<<
 *
 * ---------------------------------------------------------------------------
 * MENSAGEM (14 palavras de 16 bits)
 * ---------------------------------------------------------------------------
 *   seq | flags | estado | aux | f[0] f[1] f[2] f[3] f[4]
 *
 *   seq     contador; soma 1 a cada publicacao (1 vez por ms). E ele que
 *           mostra que quem mandou esta vivo: seq parado por 10 ms -> caido.
 *   flags, estado, aux   palavras livres para a aplicacao
 *   f[0..4] 5 numeros float (cada um ocupa 2 palavras)
 *
 * ---------------------------------------------------------------------------
 * PACOTE SPI: 64 palavras de 16 bits, troca a cada 1 ms
 * ---------------------------------------------------------------------------
 * O SPI e full-duplex: enquanto o DSP manda 64 palavras, o MCU devolve 64.
 *
 *   DSP -> MCU                          MCU -> DSP
 *   w0     0xA5 << 8 | seq_pacote       w0     0xA5 << 8 | seq_pacote
 *   w1     0 (livre)                    w1     flags (SPI_F_*)
 *   w2-15  mensagem do DSP              w2-15  ECO: a ultima mensagem que o
 *                                              MCU recebeu do DSP
 *   w16-62 zeros (livres)               w16-29 mensagem do MCU
 *                                       w30-59 zeros (livres)
 *                                       w60    erros de CRC vistos pelo MCU
 *                                       w61    pacotes sem SOF vistos pelo MCU
 *                                       w62    pacotes validos recebidos pelo MCU
 *                                              (16 bits, da a volta)
 *   w63    CRC16                        w63    CRC16
 *
 *   0xA5 = "marca de inicio" (SOF). CRC16 = soma de verificacao: se um bit
 *   mudar no fio, o CRC nao confere e o pacote e jogado fora.
 *   O ECO serve para conferir o caminho de ida (DSP -> MCU) e, junto com o
 *   campo aux, para medir o tempo de ida e volta DSP -> MCU -> DSP.
 * ---------------------------------------------------------------------------
 */

#ifndef SPI_PROTOCOLO_H_
#define SPI_PROTOCOLO_H_

#include <stdint.h>

#define SPI_N_FLOATS        5U
#define SPI_MSG_WORDS       14U         // 4 palavras + 5 floats

// Posicoes dentro da mensagem
#define SPI_M_SEQ           0U
#define SPI_M_FLAGS         1U
#define SPI_M_ESTADO        2U
#define SPI_M_AUX           3U
#define SPI_M_F0            4U          // float k ocupa as palavras 4+2k e 5+2k

// Pacote
#define SPI_PKT_WORDS       64U
#define SPI_BLOCO_WORDS     16U         // o DSP manda em 4 blocos de 16 (FIFO do C28x)
#define SPI_BLOCOS          (SPI_PKT_WORDS / SPI_BLOCO_WORDS)

#define SPI_SOF             0xA500U     // marca de inicio do pacote
#define SPI_SOF_MASK        0xFF00U

#define SPI_W_HDR           0U
#define SPI_W_INFO          1U
#define SPI_W_MSG           2U          // DSP -> MCU: mensagem do DSP
#define SPI_W_ECO           2U          // MCU -> DSP: eco da mensagem do DSP
#define SPI_W_MCU           16U         // MCU -> DSP: mensagem do MCU
#define SPI_W_ERR_CRC       60U
#define SPI_W_ERR_SOF       61U
#define SPI_W_PKT_OK        62U
#define SPI_W_CRC           63U

// Flags do MCU (w1, MCU -> DSP)
#define SPI_F_DSP_OK        0x01U       // o MCU esta recebendo pacotes validos do DSP

// -----------------------------------------------------------------------------
// CRC16-CCITT (polinomio 0x1021, inicio 0xFFFF) por tabela.
// Chamar Spi_crcInit() uma vez no inicio. Cada palavra entra como 2 bytes
// (MSB primeiro): mesmo resultado no C28x (char de 16 bits) e no ARM.
// -----------------------------------------------------------------------------
extern uint16_t Spi_crcTabela[256];

static inline void Spi_crcInit(void)
{
    uint16_t i, k, c;
    for (i = 0U; i < 256U; i++)
    {
        c = (uint16_t)(i << 8);
        for (k = 0U; k < 8U; k++)
        {
            c = (c & 0x8000U) ? (uint16_t)((uint16_t)(c << 1) ^ 0x1021U)
                              : (uint16_t)(c << 1);
        }
        Spi_crcTabela[i] = c;
    }
}

static inline uint16_t Spi_crc16(const uint16_t *w, uint16_t n)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i, b;
    for (i = 0U; i < n; i++)
    {
        b   = (uint16_t)((w[i] >> 8) & 0xFFU);
        crc = (uint16_t)((uint16_t)(crc << 8) ^ Spi_crcTabela[((crc >> 8) ^ b) & 0xFFU]);
        b   = (uint16_t)(w[i] & 0xFFU);
        crc = (uint16_t)((uint16_t)(crc << 8) ^ Spi_crcTabela[((crc >> 8) ^ b) & 0xFFU]);
    }
    return crc;
}

// Grava o CRC na ultima palavra do pacote
static inline void Spi_fecha(uint16_t *pkt)
{
    pkt[SPI_W_CRC] = Spi_crc16(pkt, SPI_PKT_WORDS - 1U);
}

// Confere um pacote recebido: 0 = ok | 1 = sem marca de inicio | 2 = CRC errado
static inline uint16_t Spi_confere(const uint16_t *pkt)
{
    if ((pkt[SPI_W_HDR] & SPI_SOF_MASK) != SPI_SOF)               return 1U;
    if (Spi_crc16(pkt, SPI_PKT_WORDS - 1U) != pkt[SPI_W_CRC])     return 2U;
    return 0U;
}

#endif /* SPI_PROTOCOLO_H_ */
