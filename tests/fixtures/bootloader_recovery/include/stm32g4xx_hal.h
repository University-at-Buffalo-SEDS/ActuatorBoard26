/* Host flash HAL for Bootloader/storage_internal_flash.c: the board's 512 KiB
 * internal flash is a file mapped at its real address (0x08000000), so the
 * driver's direct reads and read-back verification work unchanged. Programming
 * follows the G4 rules: 8-byte aligned double words into erased cells only. */
#pragma once
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct {
    uint32_t TypeErase;
    uint32_t Banks;
    uint32_t Page;
    uint32_t NbPages;
} FLASH_EraseInitTypeDef;

#define FLASH_BASE 0x08000000u
#define FLASH_PAGE_SIZE 0x800u
#define FLASH_BANK_1 1u
#define FLASH_BANK_2 2u
#define FLASH_TYPEERASE_PAGES 0u
#define FLASH_TYPEPROGRAM_DOUBLEWORD 0u
#define FLASH_FLAG_SR_ERRORS 0u
#define __HAL_FLASH_CLEAR_FLAG(flags) ((void)(flags))
#define __HAL_FLASH_INSTRUCTION_CACHE_RESET() ((void)0)
#define __HAL_FLASH_DATA_CACHE_DISABLE() ((void)0)
#define __HAL_FLASH_DATA_CACHE_ENABLE() ((void)0)
#define __DSB() ((void)0)
#define __ISB() ((void)0)
static __attribute__((unused)) struct { unsigned ECCR; } host_flash_registers;
#define FLASH (&host_flash_registers)
#define FLASH_ECCR_ECCD 0x80000000u
#define FLASH_ECCR_ECCC 0x40000000u
#define __get_PRIMASK() 0u
#define __set_PRIMASK(m) ((void)(m))
#define __disable_irq() ((void)0)

HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *page_error);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t address, uint64_t data);
