/* Learned parameters in flash (store.h). Runs from program RAM (Makefile
 * RAM): the CPU can't read the flash while the controller erases or
 * programs it, so the wait loops, and the interrupts (whose handler calls
 * code in flash) are off meanwhile. FTFE as in the toolchain's flash agent:
 * FCCOB at +2 .. +7, FSTAT (CCIF, ACCERR, FPVIOL, MGSTAT0) at +0. */
#include "store.h"
#include "mc56f83789.h"

#define STORE_MAGIC     0x5A3C
#define STORE_PWORD     0x1FC00UL   /* the last of 128 sectors of 1024 words */
#define FSTAT_CCIF      0x80
#define FSTAT_ERR       0x31        /* ACCERR | FPVIOL | MGSTAT0 */
#define CMD_PROGRAM     0x07        /* a phrase: 4 words */
#define CMD_ERASE       0x09        /* a sector */
#define WORDS           ((uint16_t)(sizeof(store_t) / 2))
#define PHRASES         ((WORDS + 3) / 4)

void pmem_read(int16_t *dst, const void *src, uint16_t n);

static uint16_t checksum(const store_t *s)
{
    const uint16_t *w = (const uint16_t *)s;
    uint16_t a = 0, b = 0;
    for (uint16_t k = 0; k < WORDS - 1; k++) {
        a = (uint16_t)(a + w[k]);
        b = (uint16_t)(b + a);
    }
    return (uint16_t)(a ^ (b << 1) ^ 0x1234);
}

int store_load(store_t *s)
{
    static int16_t buf[PHRASES * 4];
    pmem_read(buf, (const void *)(STORE_PWORD * 2), PHRASES * 4);
    const uint16_t *w = (const uint16_t *)buf;
    if (w[0] != STORE_MAGIC || w[1] != STORE_VERSION || w[2] != WORDS)
        return 0;
    uint16_t *d = (uint16_t *)s;
    for (uint16_t k = 0; k < WORDS; k++)
        d[k] = w[k];
    return s->sum == checksum(s);
}

/* One FTFE command, from RAM with the interrupts off. */
static uint16_t command(uint16_t cmd, uint32_t byte_addr, const uint16_t *data)
{
    if (DSC_REG16(FTFE_BASE) & 0x30)
        DSC_REG16(FTFE_BASE) = 0x30;
    DSC_REG16(FTFE_BASE + 2) = (uint16_t)byte_addr;
    DSC_REG16(FTFE_BASE + 3) = (uint16_t)((cmd << 8) | ((byte_addr >> 16) & 0xFF));
    if (data)
        for (uint16_t k = 0; k < 4; k++)
            DSC_REG16(FTFE_BASE + 4 + k) = data[k];
    DSC_REG16(FTFE_BASE) = FSTAT_CCIF;
    while (!(DSC_REG16(FTFE_BASE) & FSTAT_CCIF))
        ;
    return DSC_REG16(FTFE_BASE) & FSTAT_ERR;
}

const char *store_save(store_t *s)
{
    s->magic = STORE_MAGIC;
    s->version = STORE_VERSION;
    s->words = WORDS;
    s->sum = checksum(s);
    static uint16_t buf[PHRASES * 4];
    const uint16_t *w = (const uint16_t *)s;
    for (uint16_t k = 0; k < PHRASES * 4; k++)
        buf[k] = k < WORDS ? w[k] : 0xFFFF;
    if (!(DSC_REG16(FTFE_BASE) & FSTAT_CCIF))
        return "flash controller busy";
    __asm__ volatile("bfset #$0300,SR");
    uint16_t e = command(CMD_ERASE, STORE_PWORD * 2, 0);
    for (uint16_t p = 0; p < PHRASES && !e; p++)
        e = command(CMD_PROGRAM, (STORE_PWORD + 4 * p) * 2, buf + 4 * p);
    DSC_REG16(MCM_CPCR) |= MCM_CPCR_FCCCLR;     /* no stale flash cache */
    __asm__ volatile("bfclr #$0300,SR");
    if (e)
        return "flash command failed";
    store_t c;
    return store_load(&c) ? 0 : "read back differs";
}

int store_matches(const store_t *s, const motor_t *m)
{
    float r = m->rs / s->motor.rs, l = m->ld / s->motor.ld;
    return r > 0.75f && r < 1.25f && l > 0.75f && l < 1.25f;
}
