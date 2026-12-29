/*
 * bsp_wg_dual_r5_flash.h - AT32F435RGT7 1 MB 内部 Flash 双轴独立 A/B 乒乓掉电存储接口
 *
 * 针对 WG Dual FOC R5 所用 AT32F435RGT7（1024 KB Flash，Bank2 末尾 2 KB/扇区，32 位字编程）：
 *  - 为轴 A 与轴 B 各分配 2 个 4 KB（各 2 个 2 KB 扇区）独立 A/B 乒乓槽位：
 *      轴 A Slot A = 0x080FC000 (4 KB)
 *      轴 A Slot B = 0x080FD000 (4 KB)
 *      轴 B Slot A = 0x080FE000 (4 KB)
 *      轴 B Slot B = 0x080FF000 (4 KB)
 *  - 单槽可用载荷 4080 字节，完整容纳 foc_nv_params_t（含 256 点齿槽表 + 64 点 INL 表）；
 *  - 每次写入仅擦除并编程非活动槽位，写入 16 字节头（魔数 + 单调序号 + 长度 + IEEE CRC32），
 *    写后立即回读校验；擦写瞬间断电时上电自动回退到另一有效槽位，防止双轴参数互相干扰或写坏。
 */

#ifndef WG_FOC_BSP_WG_DUAL_R5_FLASH_H
#define WG_FOC_BSP_WG_DUAL_R5_FLASH_H

#include "app/param_store.h"
#include "core/types.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef BSP_WG_R5_FLASH_SECTOR_SIZE
#define BSP_WG_R5_FLASH_SECTOR_SIZE (2048U) /* AT32F435 Bank2 扇区大小 2 KB */
#endif

#ifndef BSP_WG_R5_FLASH_SLOT_SIZE
#define BSP_WG_R5_FLASH_SLOT_SIZE (4096U) /* 每轴单槽 4 KB (2 个扇区) */
#endif

#ifndef BSP_WG_R5_BOOT_BASE
#define BSP_WG_R5_BOOT_BASE (0x08000000UL) /* Bootloader 分区起始 (32 KB，IAP 严格只读保护) */
#endif
#ifndef BSP_WG_R5_BOOT_SIZE
#define BSP_WG_R5_BOOT_SIZE (32UL * 1024UL)
#endif

#ifndef BSP_WG_R5_APP_BASE
#define BSP_WG_R5_APP_BASE (0x08008000UL) /* 主应用固件分区起始 (976 KB，允许 0x08 IAP 升级) */
#endif
#ifndef BSP_WG_R5_APP_SIZE
#define BSP_WG_R5_APP_SIZE (976UL * 1024UL)
#endif

#ifndef BSP_WG_R5_NV_BASE
#define BSP_WG_R5_NV_BASE (0x080FC000UL) /* 双轴参数分区起始 (16 KB，IAP 严格写保护) */
#endif
#ifndef BSP_WG_R5_NV_SIZE
#define BSP_WG_R5_NV_SIZE (16UL * 1024UL)
#endif

#ifndef BSP_WG_R5_IAP_SIM_SIZE
#define BSP_WG_R5_IAP_SIM_SIZE (64UL * 1024UL) /* PC 仿真 IAP 窗口大小 (64 KB @ 0x08008000) */
#endif

#ifndef BSP_WG_R5_FLASH_AXIS_A_SLOT0
#define BSP_WG_R5_FLASH_AXIS_A_SLOT0 (0x080FC000UL)
#endif
#ifndef BSP_WG_R5_FLASH_AXIS_A_SLOT1
#define BSP_WG_R5_FLASH_AXIS_A_SLOT1 (0x080FD000UL)
#endif
#ifndef BSP_WG_R5_FLASH_AXIS_B_SLOT0
#define BSP_WG_R5_FLASH_AXIS_B_SLOT0 (0x080FE000UL)
#endif
#ifndef BSP_WG_R5_FLASH_AXIS_B_SLOT1
#define BSP_WG_R5_FLASH_AXIS_B_SLOT1 (0x080FF000UL)
#endif

/* 导出指定轴（0=轴 A, 1=轴 B）的 foc_nv_storage_t 掉电存储句柄 */
foc_nv_storage_t bsp_wg_r5_flash_storage(uint8_t axis);

/* 查询指定轴当前最新有效槽位编号（0=Slot A, 1=Slot B, 0xFF=无有效配置）及序号 */
uint8_t bsp_wg_r5_flash_active_slot(uint8_t axis, uint32_t *seq_out);

/* 端口 0x08 IAP 安全擦除/编程/读取（严格限定在 [BSP_WG_R5_APP_BASE, BSP_WG_R5_NV_BASE) 内） */
foc_err_t bsp_wg_r5_iap_erase(uint32_t addr, uint32_t len);
foc_err_t bsp_wg_r5_iap_write(uint32_t addr, const uint8_t *data, size_t len);
foc_err_t bsp_wg_r5_iap_read(uint32_t addr, uint8_t *data, size_t len);

#ifndef WG_FOC_USE_AT32F435_HAL
/* 仅用于 PC 单元测试：重置模拟 Flash 全区（含 IAP 模拟区）或模拟指定轴/槽位掉电写坏 */
void bsp_wg_r5_flash_sim_reset(void);
void bsp_wg_r5_flash_sim_corrupt_slot(uint8_t axis, uint8_t slot);
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_WG_DUAL_R5_FLASH_H */
