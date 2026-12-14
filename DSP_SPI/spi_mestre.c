/*
 * spi_mestre.c
 * Comunicacao SPI entre DSP e MCU - Microrrede (Unioeste, Iniciacao Cientifica)
 *
 * Lado DSP (F28379D, mestre do SPI). Ver spi_mestre.h.
 *
 * Spi_service() e chamada a 5 kHz (a cada 200 us). Um pacote de 64 palavras
 * vai em 4 blocos de 16 (a FIFO do SPI do C28x tem 16 posicoes):
 *
 *   chamada 0: monta o pacote, baixa o CS, escreve o bloco 0 na FIFO
 *   chamada 1: le o bloco 0 que voltou do MCU, escreve o bloco 1
 *   chamada 2: le o bloco 1, escreve o bloco 2
 *   chamada 3: le o bloco 2, escreve o bloco 3
 *   chamada 4: le o bloco 3, sobe o CS e confere o pacote
 *
 *   -> 1 pacote por ms, sem esperar: o SPI transmite sozinho
 *      (128 us por bloco a 2 MHz) enquanto a CPU faz outra coisa.
 *   -> o CS fica alto ~200 us entre pacotes; o MCU usa essa pausa para
 *      preparar a resposta.
 */

#include <string.h>
#include "spi_mestre.h"

uint16_t    Spi_crcTabela[256];         // tabela do CRC (spi_protocolo.h)
st_Spi_Msg  Spi_tx;                     // mensagem do DSP
st_Spi_Rx   Spi_eco;                    // eco: o que o MCU recebeu do DSP
st_Spi_Rx   Spi_mcu;                    // mensagem do MCU
st_Spi_Diag Spi_diag;

// A mensagem tem que ocupar exatamente SPI_MSG_WORDS palavras
// (se nao ocupar, esta linha da erro de compilacao de proposito)
typedef char spi_confere_tamanho[(sizeof(st_Spi_Msg) == SPI_MSG_WORDS) ? 1 : -1];

static uint16_t pkt_tx[SPI_PKT_WORDS];      // pacote que vai para o MCU
static uint16_t pkt_rx[SPI_PKT_WORDS];      // pacote que volta do MCU
static uint16_t seq_pkt  = 0U;
static uint16_t fase     = 0U;      // 0 = livre | 1..4 = esperando o bloco fase-1
static uint16_t espera   = 0U;
static uint16_t sub_ms   = 0U;

#define CHAMADAS_POR_MS     (SPI_SERVICE_HZ / 1000U)

// -----------------------------------------------------------------------------
// Inicializacao: GPIO63..66 e SPI-B mestre, 16 bits, com FIFO
// -----------------------------------------------------------------------------
void Spi_init(void)
{
    Spi_crcInit();

    memset(&Spi_tx,   0, sizeof(Spi_tx));
    memset(&Spi_eco,  0, sizeof(Spi_eco));
    memset(&Spi_mcu,  0, sizeof(Spi_mcu));
    memset(&Spi_diag, 0, sizeof(Spi_diag));
    Spi_eco.idade_ms       = 0xFFFFU;
    Spi_mcu.idade_ms       = 0xFFFFU;
    Spi_diag.mcu_idade_ms  = 0xFFFFU;

    // --- Pinos ---------------------------------------------------------------
    GPIO_setPinConfig(GPIO_63_SPISIMOB);                // dados DSP -> MCU PD0
    GPIO_setPadConfig(63, GPIO_PIN_TYPE_STD);

    GPIO_setPinConfig(GPIO_64_SPISOMIB);                // dados MCU -> DSP PD1
    GPIO_setPadConfig(64, GPIO_PIN_TYPE_PULLUP);        // MCU desligado -> le 0xFFFF (sem SOF)
    GPIO_setQualificationMode(64, GPIO_QUAL_ASYNC);     // obrigatorio para entrada de SPI

    GPIO_setPinConfig(GPIO_65_SPICLKB);                 // clock -> MCU PD3
    GPIO_setPadConfig(65, GPIO_PIN_TYPE_STD);

    GPIO_setPinConfig(GPIO_66_GPIO66);                  // CS por software -> MCU PD2
    GPIO_setPadConfig(SPI_PIN_CS, GPIO_PIN_TYPE_STD);
    GPIO_writePin(SPI_PIN_CS, 1);                       // alto = sem pacote
    GPIO_setDirectionMode(SPI_PIN_CS, GPIO_DIR_MODE_OUT);

    // --- SPI-B ---------------------------------------------------------------
    // POL0PHA0 no C28x = SSI_FRF_MOTO_MODE_1 no MSP432E4 (mesmo modo)
    SysCtl_enablePeripheral(SYSCTL_PERIPH_CLK_SPIB);
    SPI_disableModule(SPI_BASE_DSP);
    SPI_setConfig(SPI_BASE_DSP, DEVICE_LSPCLK_FREQ, SPI_PROT_POL0PHA0,
                  SPI_MODE_CONTROLLER, SPI_BITRATE, 16);
    SPI_disableLoopback(SPI_BASE_DSP);
    SPI_setEmulationMode(SPI_BASE_DSP, SPI_EMULATION_FREE_RUN);
    SPI_enableFIFO(SPI_BASE_DSP);
    SPI_resetTxFIFO(SPI_BASE_DSP);
    SPI_resetRxFIFO(SPI_BASE_DSP);
    SPI_enableModule(SPI_BASE_DSP);

    fase = 0U;
}

// -----------------------------------------------------------------------------
// Publica Spi_tx: soma 1 no seq. E o seq novo que mostra ao MCU (e ao eco)
// que o DSP esta vivo e mandou mensagem nova.
// -----------------------------------------------------------------------------
void Spi_publica(void)
{
    Spi_tx.seq++;
    Spi_diag.publicadas++;
}

// -----------------------------------------------------------------------------
// Mensagem nova? Devolve ponteiro para ela (e marca como lida) ou 0.
// -----------------------------------------------------------------------------
static const st_Spi_Msg *recebe(st_Spi_Rx *r)
{
    if (!r->novo) return 0;
    r->novo = 0U;
    return &r->msg;
}

const st_Spi_Msg *Spi_recebeEco(void) { return recebe(&Spi_eco); }
const st_Spi_Msg *Spi_recebeMcu(void) { return recebe(&Spi_mcu); }

// -----------------------------------------------------------------------------
// Monta o pacote DSP -> MCU: SOF, mensagem, zeros, CRC
// -----------------------------------------------------------------------------
static void monta_tx(void)
{
    memset(pkt_tx, 0, sizeof(pkt_tx));
    seq_pkt = (seq_pkt + 1U) & 0xFFU;
    pkt_tx[SPI_W_HDR] = SPI_SOF | seq_pkt;
    memcpy(&pkt_tx[SPI_W_MSG], &Spi_tx, SPI_MSG_WORDS);     // no C28x, sizeof conta palavras
    Spi_fecha(pkt_tx);
}

// Guarda a mensagem que veio na posicao pos do pacote (se o seq for novo)
static void guarda(st_Spi_Rx *r, uint16_t pos)
{
    uint16_t seq = pkt_rx[pos + SPI_M_SEQ];
    uint16_t dif;

    if (r->tem_dado && seq == r->msg.seq) return;           // nada novo

    if (r->tem_dado)
    {
        dif = (uint16_t)(seq - r->msg.seq);
        if (dif > 1U && dif < 100U) r->puladas += (uint32_t)(dif - 1U);   // >= 100: reiniciou
    }
    memcpy(&r->msg, &pkt_rx[pos], SPI_MSG_WORDS);
    r->tem_dado = 1U;
    r->novo     = 1U;
    r->idade_ms = 0U;
    r->recebidas++;
}

// Confere o pacote que voltou do MCU e guarda o eco e a mensagem do MCU
static void trata_rx(void)
{
    uint16_t r = Spi_confere(pkt_rx);

    if (r == 1U) { Spi_diag.err_sof++; return; }
    if (r == 2U) { Spi_diag.err_crc++; return; }

    Spi_diag.pacotes++;
    Spi_diag.mcu_idade_ms = 0U;
    Spi_diag.mcu_ve_dsp   = (pkt_rx[SPI_W_INFO] & SPI_F_DSP_OK) ? 1U : 0U;
    Spi_diag.mcu_err_crc  = pkt_rx[SPI_W_ERR_CRC];
    Spi_diag.mcu_err_sof  = pkt_rx[SPI_W_ERR_SOF];
    Spi_diag.mcu_pkt_ok   = pkt_rx[SPI_W_PKT_OK];

    // O eco so vale se o MCU esta recebendo os pacotes do DSP
    if (Spi_diag.mcu_ve_dsp) guarda(&Spi_eco, SPI_W_ECO);
    guarda(&Spi_mcu, SPI_W_MCU);
}

// Base de tempo de 1 ms: idade das mensagens e queda por falta de seq novo
static void idade(st_Spi_Rx *r)
{
    uint16_t ok;

    if (r->idade_ms < 0xFFFFU) r->idade_ms++;
    ok = (r->idade_ms < SPI_TIMEOUT_MS) ? 1U : 0U;
    if (r->ok && !ok) r->quedas++;
    r->ok = ok;
}

static void tick_ms(void)
{
    if (Spi_diag.mcu_idade_ms < 0xFFFFU) Spi_diag.mcu_idade_ms++;
    Spi_diag.link_mcu = (Spi_diag.mcu_idade_ms < SPI_MCU_TIMEOUT_MS) ? 1U : 0U;
    if (!Spi_diag.link_mcu) Spi_diag.mcu_ve_dsp = 0U;

    idade(&Spi_eco);
    idade(&Spi_mcu);
}

// -----------------------------------------------------------------------------
// Chamar a SPI_SERVICE_HZ (5 kHz) dentro da isr_comm. Devolve true 1 vez por ms.
// -----------------------------------------------------------------------------
bool Spi_service(void)
{
    uint16_t k, b;

    if (fase == 0U)
    {
        // Comeca um pacote novo
        monta_tx();
        GPIO_writePin(SPI_PIN_CS, 0);
        for (k = 0U; k < SPI_BLOCO_WORDS; k++) SPI_writeDataNonBlocking(SPI_BASE_DSP, pkt_tx[k]);
        espera = 0U;
        fase   = 1U;
    }
    else if (SPI_getRxFIFOStatus(SPI_BASE_DSP) == SPI_FIFO_RX16)
    {
        // Bloco terminou: 16 palavras do MCU na FIFO de recepcao
        b = (fase - 1U) * SPI_BLOCO_WORDS;
        for (k = 0U; k < SPI_BLOCO_WORDS; k++) pkt_rx[b + k] = SPI_readDataNonBlocking(SPI_BASE_DSP);
        espera = 0U;

        if (fase < SPI_BLOCOS)
        {
            b += SPI_BLOCO_WORDS;       // manda o proximo bloco
            for (k = 0U; k < SPI_BLOCO_WORDS; k++) SPI_writeDataNonBlocking(SPI_BASE_DSP, pkt_tx[b + k]);
            fase++;
        }
        else
        {
            GPIO_writePin(SPI_PIN_CS, 1);   // fim do pacote
            trata_rx();
            fase = 0U;
        }
    }
    else if (++espera > 2U)
    {
        // Bloco nao terminou em 3 chamadas (600 us): desiste deste pacote.
        // O MCU ve o clock parar no meio do pacote e se realinha.
        GPIO_writePin(SPI_PIN_CS, 1);
        SPI_resetTxFIFO(SPI_BASE_DSP);
        SPI_resetRxFIFO(SPI_BASE_DSP);
        Spi_diag.err_fifo++;
        fase = 0U;
    }

    if (++sub_ms >= CHAMADAS_POR_MS)
    {
        sub_ms = 0U;
        tick_ms();
        return true;
    }
    return false;
}
