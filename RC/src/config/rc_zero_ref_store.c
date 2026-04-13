#include "config/rc_zero_ref_store.h"

#include <string.h>

#define RC_ZERO_REF_FLASH_MAGIC               0x525A4631UL
#define RC_ZERO_REF_FLASH_VERSION             0x00000001UL
#define RC_ZERO_REF_FLASH_VALID_FLAG          0x00000001UL
#define RC_ZERO_REF_FLASH_SECTOR              FLASH_SECTOR_11
#define RC_ZERO_REF_FLASH_BASE_ADDR           0x080E0000UL
#define RC_ZERO_REF_FLASH_VOLTAGE_RANGE       VOLTAGE_RANGE_3

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t valid_flag;
    uint32_t zero_ref_bits;
    uint32_t checksum;
} RcZeroRefFlashRecord_t;

static RcZeroRefState_t s_zero_ref_state;

static uint32_t rc_zero_ref_store_calc_checksum(const RcZeroRefFlashRecord_t *record);
static uint8_t rc_zero_ref_store_is_record_valid(const RcZeroRefFlashRecord_t *record);
static uint32_t rc_zero_ref_store_float_to_u32(float value);
static float rc_zero_ref_store_u32_to_float(uint32_t value_bits);

/**
 * @brief 上电读取 Flash 中保存的零点参考角
 *
 * @note
 * 1. 该函数在应用层初始化时调用一次。
 * 2. 这里只做只读校验，不擦写 Flash。
 * 3. Flash 无效时不会报错停机，而是把状态标成“未配置”，由上层决定是否允许 CH5 回零。
 */
void rc_zero_ref_store_init(void)
{
    const RcZeroRefFlashRecord_t *flash_record =
        (const RcZeroRefFlashRecord_t *)RC_ZERO_REF_FLASH_BASE_ADDR;

    s_zero_ref_state.is_valid = 0U;
    s_zero_ref_state.zero_ref_rad = 0.0f;

    if (!rc_zero_ref_store_is_record_valid(flash_record)) {
        return;
    }

    s_zero_ref_state.is_valid = 1U;
    s_zero_ref_state.zero_ref_rad = rc_zero_ref_store_u32_to_float(flash_record->zero_ref_bits);
}

RcZeroRefState_t rc_zero_ref_store_get_state(void)
{
    return s_zero_ref_state;
}

uint8_t rc_zero_ref_store_is_valid(void)
{
    return s_zero_ref_state.is_valid;
}

float rc_zero_ref_store_get_zero_ref_rad(void)
{
    return s_zero_ref_state.zero_ref_rad;
}

/**
 * @brief 保存零点参考角到内部 Flash
 *
 * @param zero_ref_rad 需要保存的零点角，单位 rad
 * @retval HAL_OK 表示保存成功，其它表示 Flash 操作失败
 *
 * @note
 * 1. 该函数会擦除整个 Sector 11，因此不能放进 1ms/10ms/20ms 周期函数里。
 * 2. 调用位置应当是应用层的非实时命令处理链，而不是串口中断回调。
 * 3. 之所以单独占用最后一个 128KB 扇区，是为了避免和程序正文区混写。
 */
HAL_StatusTypeDef rc_zero_ref_store_save(float zero_ref_rad)
{
    HAL_StatusTypeDef status = HAL_OK;
    FLASH_EraseInitTypeDef erase_config;
    uint32_t flash_error_code = 0U;
    RcZeroRefFlashRecord_t record;
    const uint32_t *record_words = (const uint32_t *)&record;
    uint32_t write_addr = RC_ZERO_REF_FLASH_BASE_ADDR;
    uint32_t word_index = 0U;

    memset(&erase_config, 0, sizeof(erase_config));

    record.magic = RC_ZERO_REF_FLASH_MAGIC;
    record.version = RC_ZERO_REF_FLASH_VERSION;
    record.valid_flag = RC_ZERO_REF_FLASH_VALID_FLAG;
    record.zero_ref_bits = rc_zero_ref_store_float_to_u32(zero_ref_rad);
    record.checksum = rc_zero_ref_store_calc_checksum(&record);

    HAL_FLASH_Unlock();

    erase_config.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_config.Sector = RC_ZERO_REF_FLASH_SECTOR;
    erase_config.NbSectors = 1U;
    erase_config.VoltageRange = RC_ZERO_REF_FLASH_VOLTAGE_RANGE;

    status = HAL_FLASHEx_Erase(&erase_config, &flash_error_code);
    if (status != HAL_OK) {
        HAL_FLASH_Lock();
        return status;
    }

    for (word_index = 0U; word_index < (sizeof(record) / sizeof(uint32_t)); ++word_index) {
        status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                                   write_addr,
                                   record_words[word_index]);
        if (status != HAL_OK) {
            HAL_FLASH_Lock();
            return status;
        }
        write_addr += sizeof(uint32_t);
    }

    HAL_FLASH_Lock();

    s_zero_ref_state.is_valid = 1U;
    s_zero_ref_state.zero_ref_rad = zero_ref_rad;
    return HAL_OK;
}

HAL_StatusTypeDef rc_zero_ref_store_clear(void)
{
    HAL_StatusTypeDef status = HAL_OK;
    FLASH_EraseInitTypeDef erase_config;
    uint32_t flash_error_code = 0U;

    memset(&erase_config, 0, sizeof(erase_config));

    HAL_FLASH_Unlock();

    erase_config.TypeErase = FLASH_TYPEERASE_SECTORS;
    erase_config.Sector = RC_ZERO_REF_FLASH_SECTOR;
    erase_config.NbSectors = 1U;
    erase_config.VoltageRange = RC_ZERO_REF_FLASH_VOLTAGE_RANGE;

    status = HAL_FLASHEx_Erase(&erase_config, &flash_error_code);
    HAL_FLASH_Lock();

    if (status == HAL_OK) {
        s_zero_ref_state.is_valid = 0U;
        s_zero_ref_state.zero_ref_rad = 0.0f;
    }

    return status;
}

static uint32_t rc_zero_ref_store_calc_checksum(const RcZeroRefFlashRecord_t *record)
{
    if (record == NULL) {
        return 0U;
    }

    return record->magic ^
           record->version ^
           record->valid_flag ^
           record->zero_ref_bits ^
           0xA5A55A5AUL;
}

static uint8_t rc_zero_ref_store_is_record_valid(const RcZeroRefFlashRecord_t *record)
{
    if (record == NULL) {
        return 0U;
    }

    if (record->magic != RC_ZERO_REF_FLASH_MAGIC) {
        return 0U;
    }

    if (record->version != RC_ZERO_REF_FLASH_VERSION) {
        return 0U;
    }

    if (record->valid_flag != RC_ZERO_REF_FLASH_VALID_FLAG) {
        return 0U;
    }

    if (record->checksum != rc_zero_ref_store_calc_checksum(record)) {
        return 0U;
    }

    return 1U;
}

static uint32_t rc_zero_ref_store_float_to_u32(float value)
{
    uint32_t value_bits = 0U;

    memcpy(&value_bits, &value, sizeof(value_bits));
    return value_bits;
}

static float rc_zero_ref_store_u32_to_float(uint32_t value_bits)
{
    float value = 0.0f;

    memcpy(&value, &value_bits, sizeof(value));
    return value;
}
