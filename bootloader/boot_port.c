#include "boot_port.h"
#include "stm32f4xx.h"
#include <string.h>

#define CYCLES_MS 16000u
#define FLASH_ERRORS (FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR)

void amr_boot_feed(void *unused)
{
    (void)unused; IWDG->KR = 0xAAAAu;
}

static uint32_t millis(void *unused)
{
    (void)unused;
    /* Extend the 32-bit cycle counter across its 268s wrap into milliseconds. */
    static uint32_t previous, remainder, elapsed;
    uint32_t now = DWT->CYCCNT, delta = now - previous;
    previous = now;
    elapsed += delta / CYCLES_MS;
    remainder += delta % CYCLES_MS;
    elapsed += remainder / CYCLES_MS; remainder %= CYCLES_MS;
    return elapsed;
}

static void select_spi(void *unused, bool active)
{
    (void)unused; GPIOD->BSRR = active ? 1u << 19 : 1u << 3;
}

static bool spi_byte(void *unused, uint8_t tx, uint8_t *rx)
{
    (void)unused;
    uint32_t start = DWT->CYCCNT;
    while (!(SPI1->SR & SPI_SR_TXE)) {
        if ((uint32_t)(DWT->CYCCNT - start) >= 20u * CYCLES_MS) return false;
    }
    *(__IO uint8_t *)&SPI1->DR = tx;
    while (!(SPI1->SR & SPI_SR_RXNE)) {
        if ((SPI1->SR & (SPI_SR_MODF | SPI_SR_OVR)) ||
            (uint32_t)(DWT->CYCCNT - start) >= 20u * CYCLES_MS) return false;
    }
    *rx = *(__IO uint8_t *)&SPI1->DR;
    while (SPI1->SR & SPI_SR_BSY) {
        if ((uint32_t)(DWT->CYCCNT - start) >= 20u * CYCLES_MS) return false;
    }
    return true;
}

/* Whole busy path executes from SRAM, including timeout/reset/feed. No calls,
 * Flash data or literal references are allowed here while BSY is set. */
static bool __attribute__((section(".ramfunc"), noinline))
flash_operation(bool erase, unsigned sector, uint32_t address, uint8_t value)
{
    uint32_t started = DWT->CYCCNT;
    while (FLASH->SR & FLASH_SR_BSY) {
        IWDG->KR = 0xAAAA;
        if ((uint32_t)(DWT->CYCCNT - started) >= 8000u * CYCLES_MS) goto reset;
    }
    if ((erase && (sector < 4 || sector > 7)) ||
        (!erase && (address < 0x08010000u || address >= 0x08080000u))) return false;
    if (FLASH->CR & FLASH_CR_LOCK) { FLASH->KEYR = 0x45670123; FLASH->KEYR = 0xCDEF89AB; }
    if (FLASH->CR & FLASH_CR_LOCK) return false;
    FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
    /* PSIZE=x8. Do not set MER or modify any option bytes. */
    FLASH->CR = erase ? FLASH_CR_SER | (sector << 3) : FLASH_CR_PG;
    started = DWT->CYCCNT;
    if (erase) FLASH->CR |= FLASH_CR_STRT;
    else *(__IO uint8_t *)(uintptr_t)address = value;
    __DSB();
    while (FLASH->SR & FLASH_SR_BSY) {
        IWDG->KR = 0xAAAA;
        if ((uint32_t)(DWT->CYCCNT - started) >= 8000u * CYCLES_MS) goto reset;
    }
    bool ok = (FLASH->SR & FLASH_ERRORS) == 0;
    FLASH->CR = FLASH_CR_LOCK;
    return ok;
reset:
    __DSB();
    SCB->AIRCR = (0x5FAu << 16) | SCB_AIRCR_SYSRESETREQ_Msk;
    __DSB();
    for (;;) { __NOP(); } /* No feed: watchdog also provides a reset fallback. */
}

static bool app_read(void *unused, uint32_t address, uint8_t *out, size_t size)
{
    (void)unused;
    if (!out || size > 256 || !amr_ota_range_contains(AMR_OTA_APP_BASE, AMR_OTA_APP_SIZE, address, (uint32_t)size)) return false;
    memcpy(out, (const void *)(uintptr_t)address, size); return true;
}

static bool app_erase(void *unused)
{
    (void)unused;
    for (unsigned sector = 4; sector <= 7; ++sector) {
        if (!flash_operation(true, sector, 0, 0)) return false;
        amr_boot_feed(NULL);
    }
    for (uint32_t address = AMR_OTA_APP_BASE; address < AMR_OTA_APP_BASE + AMR_OTA_APP_SIZE; address += 4) {
        if (*(volatile const uint32_t *)(uintptr_t)address != UINT32_MAX) return false;
        if (!(address & 255u)) amr_boot_feed(NULL);
    }
    return true;
}

static bool app_program(void *unused, uint32_t address, const uint8_t *bytes, size_t size)
{
    (void)unused;
    uintptr_t buffer = (uintptr_t)bytes;
    if (!bytes || size > 256 || buffer < 0x20000000u || buffer > 0x20020000u - size ||
        !amr_ota_range_contains(AMR_OTA_APP_BASE, AMR_OTA_APP_SIZE, address, (uint32_t)size)) return false;
    for (size_t i = 0; i < size; ++i) {
        if ((*(volatile const uint8_t *)(uintptr_t)(address + i) & bytes[i]) != bytes[i]) return false;
        if (!flash_operation(false, 0, address + (uint32_t)i, bytes[i]) ||
            *(volatile const uint8_t *)(uintptr_t)(address + i) != bytes[i]) return false;
    }
    return true;
}

static void gpio(GPIO_TypeDef *port, unsigned pin, unsigned mode, unsigned af)
{
    port->OTYPER &= ~(1u << pin);
    port->OSPEEDR = (port->OSPEEDR & ~(3u << (2 * pin))) | (1u << (2 * pin));
    port->PUPDR &= ~(3u << (2 * pin));
    port->AFR[pin / 8] = (port->AFR[pin / 8] & ~(15u << (4 * (pin % 8)))) | (af << (4 * (pin % 8)));
    port->MODER = (port->MODER & ~(3u << (2 * pin))) | (mode << (2 * pin));
}

bool amr_boot_port_init(amr_ota_nor_t *nor, amr_ota_boot_io_t *io)
{
    __disable_irq();
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOFEN;
    (void)RCC->AHB1ENR;
    GPIOF->BSRR = 1u << 24; gpio(GPIOF, 8, 1, 0); /* OUT00 NC: coil off. */
    if ((RCC->CFGR & RCC_CFGR_SWS) != 0) return false; /* Reset/HSI only. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0; DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t counter_before = DWT->CYCCNT;
    for (volatile unsigned i = 0; i < 64; ++i) { __NOP(); }
    if (DWT->CYCCNT == counter_before) return false;
    FLASH->ACR = 0; FLASH->ACR = FLASH_ACR_ICRST | FLASH_ACR_DCRST; FLASH->ACR = 0;
    RCC->CSR |= RCC_CSR_LSION;
    uint32_t start = DWT->CYCCNT;
    while (!(RCC->CSR & RCC_CSR_LSIRDY)) {
        if ((uint32_t)(DWT->CYCCNT - start) >= 100u * CYCLES_MS) return false;
        amr_boot_feed(NULL);
    }
    /* Start first: PVU/RVU cannot complete reliably before the IWDG clock runs.
     * Same ordering as vendor HAL_IWDG_Init. */
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555; IWDG->PR = 3; IWDG->RLR = 1999;
    start = DWT->CYCCNT;
    while (IWDG->SR) {
        if ((uint32_t)(DWT->CYCCNT - start) >= 100u * CYCLES_MS) return false;
        amr_boot_feed(NULL);
    }
    amr_boot_feed(NULL);
    GPIOD->BSRR = 1u << 3; gpio(GPIOD, 3, 1, 0);
    gpio(GPIOA, 5, 2, 5); gpio(GPIOB, 4, 2, 5); gpio(GPIOB, 5, 2, 5);
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN; (void)RCC->APB2ENR;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST; RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
    SPI1->CR2 = 0;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (5u << 3) | SPI_CR1_SPE; /* HSI/64=250kHz */
    amr_ota_spi_t spi = {NULL, select_spi, spi_byte, millis, amr_boot_feed};
    if (!amr_ota_nor_init(nor, &spi)) return false;
    io->nor = amr_ota_nor_io(nor); io->context = NULL;
    io->app_read = app_read; io->app_erase = app_erase;
    io->app_program = app_program; io->feed = amr_boot_feed;
    return true;
}

static void __attribute__((naked, noreturn)) branch(uint32_t sp __attribute__((unused)),
                                                   uint32_t reset __attribute__((unused)))
{
    __asm volatile("movs r2, #0\n msr control, r2\n msr basepri, r2\n msr faultmask, r2\n"
                   "msr msp, r0\n isb\n cpsie i\n bx r1\n");
}

void amr_boot_jump(void)
{
    __disable_irq();
    SysTick->CTRL = 0; SysTick->LOAD = 0; SysTick->VAL = 0;
    SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk | SCB_ICSR_PENDSVCLR_Msk;
    for (unsigned i = 0; i < 8; ++i) { NVIC->ICER[i] = UINT32_MAX; NVIC->ICPR[i] = UINT32_MAX; }
    select_spi(NULL, false); SPI1->CR1 = 0;
    RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST; RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
    RCC->APB2ENR &= ~RCC_APB2ENR_SPI1EN;
    DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
    SCB->VTOR = AMR_OTA_APP_BASE; __DSB(); __ISB();
    amr_boot_feed(NULL);
    branch(*(volatile const uint32_t *)AMR_OTA_APP_BASE,
           *(volatile const uint32_t *)(AMR_OTA_APP_BASE + 4));
}
