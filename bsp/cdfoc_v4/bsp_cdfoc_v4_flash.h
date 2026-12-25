/*
 * bsp_cdfoc_v4_flash.h - STM32G431CB 内部 Flash A/B 双页乒乓掉电存储驱动接口
 *
 * 针对 CDFOC v4.3.1 所用 STM32G431CBUx（128 KB Flash，64 页 × 2 KB，64 位双字编程）：
 *  - 使用末两页作为 A/B 双页乒乓槽位：
 *      Slot A = Page 62 (0x0801F000, 2 KB)
 *      Slot B = Page 63 (0x0801F800, 2 KB)
 *  - 每次写入仅擦除并编程非活动页，写入头含魔数、单调递增序号与 IEEE CRC32；
 *  - 即使擦写瞬间意外断电，上电仍可自动回退加载另一页历史有效配置，实现工业级防掉电写坏。
 */

#ifndef WG_FOC_BSP_CDFOC_V4_FLASH_H
#define WG_FOC_BSP_CDFOC_V4_FLASH_H

#include "app/param_store.h"
#include "core/types.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* STM32G431CB (128 KB, 单 Bank 2 KB/页) 末两页默认地址与页号 */
#ifndef CDFOC_FLASH_PAGE_SIZE
#define CDFOC_FLASH_PAGE_SIZE (2048U)
#endif

#ifndef CDFOC_FLASH_SLOT_A_PAGE
#define CDFOC_FLASH_SLOT_A_PAGE (62U)
#endif

#ifndef CDFOC_FLASH_SLOT_B_PAGE
#define CDFOC_FLASH_SLOT_B_PAGE (63U)
#endif

#ifndef CDFOC_FLASH_SLOT_A_ADDR
#define CDFOC_FLASH_SLOT_A_ADDR (0x0801F000UL)
#endif

#ifndef CDFOC_FLASH_SLOT_B_ADDR
#define CDFOC_FLASH_SLOT_B_ADDR (0x0801F800UL)
#endif

/* 导出直接挂载至 foc_app_hw_t.nv_storage 的 STM32G431 A/B 乒乓存储句柄 */
foc_nv_storage_t bsp_cdfoc_v4_flash_storage(void);

/* 查询当前有效活动槽位编号（0=Slot A, 1=Slot B, 0xFF=无有效数据）与序号 */
uint8_t bsp_cdfoc_v4_flash_active_slot(uint32_t *seq_out);

#ifndef WG_FOC_USE_STM32G4_HAL
/* 仅用于 PC 端离线单元测试：重置模拟 Flash 页或模拟指定槽位掉电写坏 */
void bsp_cdfoc_v4_flash_sim_reset(void);
void bsp_cdfoc_v4_flash_sim_corrupt_slot(uint8_t slot);
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_CDFOC_V4_FLASH_H */
