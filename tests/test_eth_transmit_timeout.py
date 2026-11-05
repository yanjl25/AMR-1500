"""Compile the actual vendored HAL transmit function with host-only register/clock stubs.

This exercises its polling/timeout path, not a second implementation. DMA/PHY
timing and actual ownership recovery still require target validation.
"""
from pathlib import Path
import subprocess
import sys
import tempfile
import re

root = Path(__file__).resolve().parents[1]
source = (root / 'vendor/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_eth.c').read_text(encoding='utf-8')
start = source.index('HAL_StatusTypeDef HAL_ETH_Transmit(')
opening = source.index('{', start)
depth, end = 1, opening + 1
while depth:
    depth += (source[end] == '{') - (source[end] == '}')
    end += 1
actual_function = source[start:end]
header = (root / 'vendor/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_eth.h').read_text(encoding='utf-8')
for name, value in {'OWN': 0x80000000, 'FS': 0x10000000, 'LS': 0x20000000,
                    'TCH': 0x00100000, 'TER': 0x00200000}.items():
    definition = re.search(r'^#define ETH_DMATXDESC_' + name + r'\s+(0x[0-9A-Fa-f]+)', header, re.M)
    assert definition and int(definition[1], 16) == value, name
fixture = r'''
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define RESET 0U
#define HAL_MAX_DELAY UINT32_MAX
#define HAL_ETH_ERROR_NONE 0U
#define HAL_ETH_ERROR_PARAM 1U
#define HAL_ETH_ERROR_BUSY 2U
#define HAL_ETH_ERROR_DMA 4U
#define HAL_ETH_ERROR_TIMEOUT 8U
#define HAL_ETH_STATE_STARTED 1U
#define ETH_DMATXDESC_OWN 0x80000000U
#define ETH_DMATXDESC_FS 0x10000000U
#define ETH_DMATXDESC_LS 0x20000000U
#define ETH_DMATXDESC_TCH 0x00100000U
#define ETH_DMATXDESC_TER 0x00200000U
#define ETH_DMASR_FBES 0x00002000U
#define INCR_TX_DESC_INDEX(index,n) ((index)=((index)+(n))%4U)
#define WRITE_REG(reg,value) ((reg)=(value))
#define __DSB() ((void)0)
typedef enum {HAL_OK,HAL_ERROR} HAL_StatusTypeDef;
typedef struct {volatile uint32_t DESC0;} ETH_DMADescTypeDef;
typedef struct {uint32_t unused;} ETH_TxPacketConfig;
typedef struct {volatile uint32_t DMATPDR,DMASR;} Registers;
typedef struct {
    uint32_t gState,ErrorCode,DMAErrorCode;
    Registers *Instance;
    struct {uintptr_t TxDesc[4];uint32_t CurTxDesc;} TxDescList;
} ETH_HandleTypeDef;
static ETH_DMADescTypeDef desc[4];
static Registers regs;
static unsigned scenario,tick_calls,failures;
static uint32_t prepare_error;
static uint32_t HAL_GetTick(void){
    if(++tick_calls==1U)return 0U;
    if(scenario==0U||scenario==1U)desc[0].DESC0&=~ETH_DMATXDESC_OWN;
    return scenario==0U?1U:11U;
}
static uint32_t ETH_Prepare_Tx_Descriptors(ETH_HandleTypeDef *h,ETH_TxPacketConfig *c,uint32_t mode)
{(void)h;(void)c;(void)mode;return prepare_error;}
static void setup(ETH_HandleTypeDef *h,unsigned mode){
    memset(h,0,sizeof *h);memset(&regs,0,sizeof regs);
    scenario=mode;tick_calls=0;prepare_error=0;
    h->gState=HAL_ETH_STATE_STARTED;h->Instance=&regs;
    for(unsigned i=0;i<4;i++){
        desc[i].DESC0=ETH_DMATXDESC_OWN|ETH_DMATXDESC_TCH;
        h->TxDescList.TxDesc[i]=(uintptr_t)&desc[i];
    }
}
#define CHECK(x) do {if(!(x)){fprintf(stderr,"failed line %d: %s\n",__LINE__,#x);failures++;}}while(0)
'''
main = r'''
int main(void){
    ETH_HandleTypeDef h;ETH_TxPacketConfig packet={0};
    setup(&h,0);CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_OK);
    CHECK(desc[0].DESC0&ETH_DMATXDESC_TCH);
    /* Completion between the OWN condition and the expired-clock sample. */
    setup(&h,1);CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_OK);
    CHECK(h.ErrorCode==0);CHECK(desc[0].DESC0&ETH_DMATXDESC_TCH);
    setup(&h,1);h.ErrorCode=HAL_ETH_ERROR_PARAM;
    CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_OK);CHECK(h.ErrorCode==HAL_ETH_ERROR_PARAM);
    setup(&h,2);CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_ERROR);
    CHECK(h.ErrorCode&HAL_ETH_ERROR_TIMEOUT);
    CHECK(desc[0].DESC0&ETH_DMATXDESC_TCH);
    CHECK(!(desc[0].DESC0&ETH_DMATXDESC_OWN));
    setup(&h,2);desc[0].DESC0=(desc[0].DESC0&~ETH_DMATXDESC_TCH)|ETH_DMATXDESC_TER;
    CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_ERROR);CHECK(desc[0].DESC0&ETH_DMATXDESC_TER);
    setup(&h,2);CHECK(HAL_ETH_Transmit(&h,&packet,0)==HAL_ERROR);
    CHECK(desc[0].DESC0&ETH_DMATXDESC_TCH);
    setup(&h,2);regs.DMASR=ETH_DMASR_FBES;
    CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_ERROR);CHECK(h.ErrorCode&HAL_ETH_ERROR_DMA);
    CHECK(desc[0].DESC0&ETH_DMATXDESC_OWN);
    setup(&h,2);prepare_error=1;
    CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_ERROR);CHECK(h.ErrorCode&HAL_ETH_ERROR_BUSY);
    CHECK(h.TxDescList.CurTxDesc==0);
    setup(&h,2);CHECK(HAL_ETH_Transmit(&h,NULL,10)==HAL_ERROR);CHECK(h.ErrorCode&HAL_ETH_ERROR_PARAM);
    setup(&h,2);h.gState=0;CHECK(HAL_ETH_Transmit(&h,&packet,10)==HAL_ERROR);
    if(!failures)puts("actual HAL transmit: normal/late completion/timeout linkage/zero timeout/fatal DMA/BUSY/invalid PASS");
    return failures?1:0;
}
'''
with tempfile.TemporaryDirectory() as directory:
    base = Path(directory)
    program, binary = base / 'eth_timeout.c', base / 'eth_timeout.exe'
    program.write_text(fixture + '\n' + actual_function + '\n' + main, encoding='utf-8')
    subprocess.run([sys.argv[1], '-std=c99', '-Wall', '-Wextra', '-Werror',
                    '-Wno-pointer-to-int-cast', str(program), '-o', str(binary)], check=True)
    subprocess.run([str(binary)], check=True)
