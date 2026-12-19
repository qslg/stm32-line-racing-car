#include "race_profile.h"
#include "control_config.h"
#include "final_course.h"
#include "stm32f10x.h"

/* STM32F103C8 最后 1KB 页保留给决赛比赛配置 */
#define PROFILE_ADDRESS 0x0800FC00u
#define PROFILE_MAGIC   0xC805u
#define FLASH_FLAGS     (FLASH_SR_EOP | FLASH_SR_PGERR | FLASH_SR_WRPRTERR)
#define FLASH_ERRORS    (FLASH_SR_PGERR | FLASH_SR_WRPRTERR)

enum {
    IR_SENSOR, IR_FLAGS, IR_FORWARD, IR_SPRINT, IR_TURN, IR_ADVANCE,
    IR_KP, IR_KD, IR_KNL, IR_KGZ,
    IR_CHECK, IR_COMMIT, IR_WORDS
};

static uint16_t checksum(const uint16_t *words)
{
    uint16_t value = PROFILE_MAGIC;
    uint8_t i;
    for (i = 0; i < IR_CHECK; ++i) {
        value = (uint16_t)(((uint32_t)value << 5) | (value >> 11));
        value = (uint16_t)(value ^ words[i]);
    }
    return value;
}

static uint8_t valid(const uint16_t *words)
{
    uint16_t right = words[IR_SENSOR] >> 8;
    uint8_t plan = (uint8_t)(words[IR_FLAGS] & 0x0Fu);
    int16_t kp = (int16_t)words[IR_KP];
    int16_t kd = (int16_t)words[IR_KD];
    int16_t knl = (int16_t)words[IR_KNL];
    int16_t kgz = (int16_t)words[IR_KGZ];
    return (uint8_t)(words[IR_COMMIT] == PROFILE_MAGIC &&
                     words[IR_CHECK] == checksum(words) &&
                     (right == 1u || right == 8u) &&
                     plan < FINAL_GRID_PLANS &&
                     ((words[IR_FLAGS] >> 8) & 3u) <= FAST_FULL &&
                     words[IR_FORWARD] >= FOLLOW_MIN_PWM && words[IR_FORWARD] <= FOLLOW_MAX_PWM &&
                     words[IR_SPRINT] >= SPRINT_MIN_PWM && words[IR_SPRINT] <= SPRINT_MAX_PWM &&
                     words[IR_TURN] >= PIVOT_MIN_PWM && words[IR_TURN] <= PIVOT_MAX_PWM &&
                     words[IR_ADVANCE] <= CORNER_ADVANCE_MAX_MS &&
                     kp >= LINE_KP_MIN && kp <= LINE_KP_MAX &&
                     kd >= LINE_KD_MIN && kd <= LINE_KD_MAX &&
                     knl >= LINE_KNL_MIN && knl <= LINE_KNL_MAX &&
                     kgz >= LINE_KGZ_MIN && kgz <= LINE_KGZ_MAX);
}

uint8_t race_profile_load(race_profile_t *profile)
{
    const volatile uint16_t *flash = (const volatile uint16_t *)PROFILE_ADDRESS;
    uint16_t words[IR_WORDS];
    uint8_t i;
    for (i = 0; i < IR_WORDS; ++i) words[i] = flash[i];
    if (!valid(words)) return 0;
    profile->blue = (uint8_t)words[IR_SENSOR];
    profile->right_channel = (uint8_t)(words[IR_SENSOR] >> 8);
    profile->grid_plan = (uint8_t)(words[IR_FLAGS] & 0x0Fu);
    profile->mirror = (uint8_t)((words[IR_FLAGS] >> 4) & 0x01u);
    profile->shortcut_en = (uint8_t)((words[IR_FLAGS] >> 5) & 0x01u);
    profile->free_follow = (uint8_t)((words[IR_FLAGS] >> 6) & 0x01u);
    profile->arc_en = (uint8_t)((words[IR_FLAGS] >> 7) & 0x01u);
    /* 旧档的高字节为零，读取后自然使用原速。 */
    profile->fast_mode = (uint8_t)((words[IR_FLAGS] >> 8) & 3u);
    profile->base = (int16_t)words[IR_FORWARD];
    profile->sprint_pwm = (int16_t)words[IR_SPRINT];
    profile->pivot_pwm = (int16_t)words[IR_TURN];
    profile->advance_ms = words[IR_ADVANCE];
    profile->line_kp = (int16_t)words[IR_KP];
    profile->line_kd = (int16_t)words[IR_KD];
    profile->line_knl = (int16_t)words[IR_KNL];
    profile->line_kgz = (int16_t)words[IR_KGZ];
    return 1;
}

static uint8_t flash_wait(void)
{
    uint32_t remaining = 720000u;
    while (FLASH->SR & FLASH_SR_BSY) {
        if (!--remaining) return 0;
    }
    return (uint8_t)((FLASH->SR & FLASH_ERRORS) == 0u);
}

uint8_t race_profile_save(const race_profile_t *profile)
{
    volatile uint16_t *flash = (volatile uint16_t *)PROFILE_ADDRESS;
    uint16_t words[IR_WORDS];
    uint8_t i, ok;

    if (profile->fast_mode > FAST_FULL) return 0;
    words[IR_SENSOR] = (uint16_t)((uint16_t)profile->right_channel << 8 | profile->blue);
    words[IR_FLAGS] = (uint16_t)((profile->grid_plan & 0x0Fu) |
                                 ((profile->mirror ? 1u : 0u) << 4) |
                                 ((profile->shortcut_en ? 1u : 0u) << 5) |
                                 ((profile->free_follow ? 1u : 0u) << 6) |
                                 ((profile->arc_en ? 1u : 0u) << 7) |
                                 ((uint16_t)profile->fast_mode << 8));
    words[IR_FORWARD] = (uint16_t)profile->base;
    words[IR_SPRINT] = (uint16_t)profile->sprint_pwm;
    words[IR_TURN] = (uint16_t)profile->pivot_pwm;
    words[IR_ADVANCE] = profile->advance_ms;
    words[IR_KP] = (uint16_t)profile->line_kp;
    words[IR_KD] = (uint16_t)profile->line_kd;
    words[IR_KNL] = (uint16_t)profile->line_knl;
    words[IR_KGZ] = (uint16_t)profile->line_kgz;
    words[IR_CHECK] = checksum(words);
    words[IR_COMMIT] = PROFILE_MAGIC;
    if (!valid(words)) return 0;

    for (i = 0; i < IR_WORDS && flash[i] == words[i]; ++i) {}
    if (i == IR_WORDS) return 1;

    if (FLASH->SR & FLASH_SR_BSY) return 0;
    FLASH->KEYR = 0x45670123u;
    FLASH->KEYR = 0xCDEF89ABu;
    if (FLASH->CR & FLASH_CR_LOCK) return 0;
    FLASH->SR = FLASH_FLAGS;
    FLASH->CR = FLASH_CR_PER;
    FLASH->AR = PROFILE_ADDRESS;
    FLASH->CR |= FLASH_CR_STRT;
    ok = flash_wait();
    FLASH->CR = FLASH_CR_PG;
    for (i = 0; i < IR_WORDS && ok; ++i) {
        if (words[i] == 0xFFFFu) continue;
        FLASH->SR = FLASH_FLAGS;
        flash[i] = words[i];
        ok = (uint8_t)(flash_wait() && flash[i] == words[i]);
    }
    FLASH->CR = FLASH_CR_LOCK;
    FLASH->SR = FLASH_FLAGS;
    return ok;
}

uint8_t race_reset_button(void)
{
    uint32_t cause = RCC->CSR;
    const uint32_t other = RCC_CSR_PORRSTF | RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF |
                           RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF;
    RCC->CSR |= RCC_CSR_RMVF;
    return (uint8_t)((cause & (RCC_CSR_PINRSTF | other)) == RCC_CSR_PINRSTF);
}
