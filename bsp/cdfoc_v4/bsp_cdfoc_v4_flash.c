/*
 * bsp_cdfoc_v4_flash.c - STM32G431CB 内部 Flash A/B 双页乒乓掉电存储驱动实现
 *
 * 布局格式（每个 2 KB 槽位起始均按 8 字节双字对齐）：
 *  - [0..15]  cdfoc_flash_hdr_t : magic(4) + seq(4) + payload_len(4) + crc32(4)
 *  - [16..]   payload           : 任意长度参数块（最大 CDFOC_FLASH_PAGE_SIZE - 16），不足 8 字节补
 * 0xFF
 *
 * 安全性保证：
 *  - 写入前先扫描 A/B 两页选出当前最新有效页，始终向另一页执行擦除与双字编程；
 *  - 写完立即回读校验 CRC32，仅校验一致才返回 FOC_OK；任意时刻断电最多损坏新页，旧页完好。
 */

#include "bsp_cdfoc_v4_flash.h"

#include <stdbool.h>
#include <string.h>

#ifdef WG_FOC_USE_STM32G4_HAL
#include "main.h"
#endif

#define CDFOC_FLASH_HDR_MAGIC (0x43464E56UL) /* "CFNV" */
#define CDFOC_FLASH_MAX_PAYLOAD (CDFOC_FLASH_PAGE_SIZE - 16U)

typedef struct {
	uint32_t magic;
	uint32_t seq;
	uint32_t payload_len;
	uint32_t crc32;
} cdfoc_flash_hdr_t;

#ifndef WG_FOC_USE_STM32G4_HAL
/* PC 端仿真两页 2 KB Flash（擦除态全 0xFF） */
static uint8_t s_sim_flash[2][CDFOC_FLASH_PAGE_SIZE];
static bool s_sim_inited = false;

/**
 * flash_sim_ensure_init() - 首次访问时将 PC 模拟 Flash 两页初始化为全 0xFF 擦除态
 */
static void flash_sim_ensure_init(void)
{
	if (!s_sim_inited) {
		memset(s_sim_flash, 0xFF, sizeof(s_sim_flash));
		s_sim_inited = true;
	}
}
#endif

/**
 * flash_crc32() - 按 IEEE 802.3 多项式 0xEDB88320 计算 Flash 槽位头部与载荷 CRC32
 * @hdr: 槽位头部指针（计算覆盖 magic / seq / payload_len 前 12 字节）
 * @payload: 载荷字节数组指针
 * @len: 载荷字节数
 *
 * Return: 32 位 CRC 校验值
 */
static uint32_t flash_crc32(const cdfoc_flash_hdr_t *hdr, const uint8_t *payload, size_t len)
{
	uint32_t crc = 0xFFFFFFFFUL;
	const uint8_t *hbytes = (const uint8_t *)hdr;
	size_t i;

	for (i = 0U; i < 12U; i++) {
		uint8_t b;

		crc ^= (uint32_t)hbytes[i];
		for (b = 0U; b < 8U; b++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));

			crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
		}
	}
	for (i = 0U; i < len; i++) {
		uint8_t b;

		crc ^= (uint32_t)payload[i];
		for (b = 0U; b < 8U; b++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));

			crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
		}
	}
	return ~crc;
}

/**
 * flash_slot_ptr() - 获取指定槽位（0=A, 1=B）的只读内存映射基地址
 * @slot: 槽位编号（0 或 1）
 *
 * Return: 指向槽位起始字节的只读指针
 */
static const uint8_t *flash_slot_ptr(uint8_t slot)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	uintptr_t addr =
	    (slot == 0U) ? (uintptr_t)CDFOC_FLASH_SLOT_A_ADDR : (uintptr_t)CDFOC_FLASH_SLOT_B_ADDR;

	return (const uint8_t *)addr;
#else
	flash_sim_ensure_init();
	return s_sim_flash[slot & 1U];
#endif
}

/**
 * flash_validate_slot() - 校验单个 Flash 槽位的魔数、长度与 CRC32 完整性
 * @slot: 槽位编号（0=A, 1=B）
 * @expected_len: 期望载荷长度（0 表示接受任意合法长度）
 * @hdr_out: 输出解析后的槽位头部指针（可为 NULL）
 *
 * Return: true 表示该槽位有效且 CRC32 一致，false 表示空白或损坏
 */
static bool flash_validate_slot(uint8_t slot, size_t expected_len, cdfoc_flash_hdr_t *hdr_out)
{
	const uint8_t *base = flash_slot_ptr(slot);
	cdfoc_flash_hdr_t hdr;
	uint32_t calc;

	memcpy(&hdr, base, sizeof(hdr));
	if (hdr.magic != CDFOC_FLASH_HDR_MAGIC)
		return false;
	if (hdr.payload_len == 0U || hdr.payload_len > CDFOC_FLASH_MAX_PAYLOAD)
		return false;
	if (expected_len > 0U && hdr.payload_len != expected_len)
		return false;

	calc = flash_crc32(&hdr, base + sizeof(hdr), hdr.payload_len);
	if (calc != hdr.crc32)
		return false;

	if (hdr_out != NULL)
		*hdr_out = hdr;
	return true;
}

/**
 * flash_select_active_slot() - 在 A/B 两页中选出序号最新的有效槽位
 * @expected_len: 期望载荷字节长度（0 表示任意合法长度）
 * @seq_out: 输出最新有效槽位序号指针（可为 NULL）
 *
 * Return: 0 表示 Slot A，1 表示 Slot B，0xFF 表示两页均无有效数据
 */
static uint8_t flash_select_active_slot(size_t expected_len, uint32_t *seq_out)
{
	cdfoc_flash_hdr_t hdr_a, hdr_b;
	bool valid_a = flash_validate_slot(0U, expected_len, &hdr_a);
	bool valid_b = flash_validate_slot(1U, expected_len, &hdr_b);

	if (valid_a && valid_b) {
		/* 无符号回绕安全比较：若 (int32_t)(seq_b - seq_a) > 0 则 B 更新 */
		if ((int32_t)(hdr_b.seq - hdr_a.seq) > 0) {
			if (seq_out != NULL)
				*seq_out = hdr_b.seq;
			return 1U;
		}
		if (seq_out != NULL)
			*seq_out = hdr_a.seq;
		return 0U;
	}
	if (valid_a) {
		if (seq_out != NULL)
			*seq_out = hdr_a.seq;
		return 0U;
	}
	if (valid_b) {
		if (seq_out != NULL)
			*seq_out = hdr_b.seq;
		return 1U;
	}
	if (seq_out != NULL)
		*seq_out = 0UL;
	return 0xFFU;
}

/**
 * flash_erase_and_program_slot() - 擦除目标槽位页并以 64 位双字编程写入头部与载荷
 * @slot: 目标槽位编号（0=A, 1=B）
 * @hdr: 已计算好 CRC32 的 16 字节槽位头部指针
 * @data: 待写入载荷字节指针
 * @len: 载荷字节长度
 *
 * Return: FOC_OK 表示擦写并回读校验成功，否则返回错误码
 */
static foc_err_t flash_erase_and_program_slot(uint8_t slot, const cdfoc_flash_hdr_t *hdr,
					      const uint8_t *data, size_t len)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	FLASH_EraseInitTypeDef erase_cfg;
	uint32_t page_err = 0UL;
	uint32_t base_addr = (slot == 0U) ? CDFOC_FLASH_SLOT_A_ADDR : CDFOC_FLASH_SLOT_B_ADDR;
	uint32_t page_num = (slot == 0U) ? CDFOC_FLASH_SLOT_A_PAGE : CDFOC_FLASH_SLOT_B_PAGE;
	uint8_t page_buf[CDFOC_FLASH_PAGE_SIZE];
	size_t total_len = sizeof(*hdr) + len;
	size_t aligned_len = (total_len + 7U) & ~(size_t)7U;
	size_t off;
	HAL_StatusTypeDef st;

	memset(page_buf, 0xFF, aligned_len);
	memcpy(page_buf, hdr, sizeof(*hdr));
	memcpy(page_buf + sizeof(*hdr), data, len);

	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);

	memset(&erase_cfg, 0, sizeof(erase_cfg));
	erase_cfg.TypeErase = FLASH_TYPEERASE_PAGES;
	erase_cfg.Banks = FLASH_BANK_1;
	erase_cfg.Page = page_num;
	erase_cfg.NbPages = 1U;

	st = HAL_FLASHEx_Erase(&erase_cfg, &page_err);
	if (st != HAL_OK) {
		HAL_FLASH_Lock();
		return FOC_ERR_FAULT;
	}

	for (off = 0U; off < aligned_len; off += 8U) {
		uint64_t dword = 0ULL;

		memcpy(&dword, page_buf + off, sizeof(dword));
		st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, base_addr + (uint32_t)off,
				       dword);
		if (st != HAL_OK) {
			HAL_FLASH_Lock();
			return FOC_ERR_FAULT;
		}
	}
	HAL_FLASH_Lock();
#else
	uint8_t *dst;

	flash_sim_ensure_init();
	dst = s_sim_flash[slot & 1U];
	memset(dst, 0xFF, CDFOC_FLASH_PAGE_SIZE);
	memcpy(dst, hdr, sizeof(*hdr));
	memcpy(dst + sizeof(*hdr), data, len);
#endif
	return flash_validate_slot(slot, len, NULL) ? FOC_OK : FOC_ERR_CRC;
}

/**
 * cdfoc_flash_read() - foc_nv_storage_t 读取回调：从最新有效 A/B 槽位加载参数块
 * @ctx: 存储上下文指针（未使用，可为 NULL）
 * @buf: 输出参数块缓冲区指针
 * @len: 期望读取的参数块字节数
 *
 * Return: FOC_OK 表示成功，FOC_ERR_CRC 表示两页均无效或损坏，FOC_ERR_INVALID_ARG 表示参数非法
 */
static foc_err_t cdfoc_flash_read(void *ctx, uint8_t *buf, size_t len)
{
	uint8_t active;
	const uint8_t *base;

	(void)ctx;
	if (buf == NULL || len == 0U || len > CDFOC_FLASH_MAX_PAYLOAD)
		return FOC_ERR_INVALID_ARG;

	active = flash_select_active_slot(len, NULL);
	if (active == 0xFFU)
		return FOC_ERR_CRC;

	base = flash_slot_ptr(active);
	memcpy(buf, base + sizeof(cdfoc_flash_hdr_t), len);
	return FOC_OK;
}

/**
 * cdfoc_flash_write() - foc_nv_storage_t 写入回调：向非活动槽位执行 A/B 乒乓原子更新
 * @ctx: 存储上下文指针（未使用，可为 NULL）
 * @buf: 待持久化参数块字节指针
 * @len: 参数块字节长度
 *
 * Return: FOC_OK 表示写入与回读校验均成功，其余为错误码
 */
static foc_err_t cdfoc_flash_write(void *ctx, const uint8_t *buf, size_t len)
{
	uint32_t cur_seq = 0UL;
	uint8_t active;
	uint8_t target_slot;
	cdfoc_flash_hdr_t hdr;

	(void)ctx;
	if (buf == NULL || len == 0U || len > CDFOC_FLASH_MAX_PAYLOAD)
		return FOC_ERR_INVALID_ARG;

	active = flash_select_active_slot(0U, &cur_seq);
	target_slot = (active == 0U) ? 1U : 0U;

	hdr.magic = CDFOC_FLASH_HDR_MAGIC;
	hdr.seq = (active == 0xFFU) ? 1UL : (cur_seq + 1UL);
	hdr.payload_len = (uint32_t)len;
	hdr.crc32 = flash_crc32(&hdr, buf, len);
	return flash_erase_and_program_slot(target_slot, &hdr, buf, len);
}

static const foc_nv_storage_ops_t k_cdfoc_flash_ops = {
    .read = cdfoc_flash_read,
    .write = cdfoc_flash_write,
};

/**
 * bsp_cdfoc_v4_flash_storage() - 导出 STM32G431CB A/B 双页乒乓 Flash 掉电存储句柄
 *
 * Return: 可直接赋值至 foc_app_hw_t.nv_storage 的句柄
 */
foc_nv_storage_t bsp_cdfoc_v4_flash_storage(void)
{
	foc_nv_storage_t st = {.ctx = NULL, .ops = &k_cdfoc_flash_ops};

	return st;
}

/**
 * bsp_cdfoc_v4_flash_active_slot() - 查询当前有效活动槽位编号及单调序号
 * @seq_out: 输出当前有效序号指针（可为 NULL）
 *
 * Return: 0 表示 Slot A，1 表示 Slot B，0xFF 表示无有效配置
 */
uint8_t bsp_cdfoc_v4_flash_active_slot(uint32_t *seq_out)
{
	return flash_select_active_slot(0U, seq_out);
}

#ifndef WG_FOC_USE_STM32G4_HAL
/**
 * bsp_cdfoc_v4_flash_sim_reset() - 重置 PC 仿真 A/B Flash 两页为全 0xFF 擦除态
 */
void bsp_cdfoc_v4_flash_sim_reset(void)
{
	memset(s_sim_flash, 0xFF, sizeof(s_sim_flash));
	s_sim_inited = true;
}

/**
 * bsp_cdfoc_v4_flash_sim_corrupt_slot() - 模拟指定槽位在掉电瞬间写坏（翻转载荷字节）
 * @slot: 待破坏的槽位编号（0=A, 1=B）
 */
void bsp_cdfoc_v4_flash_sim_corrupt_slot(uint8_t slot)
{
	flash_sim_ensure_init();
	s_sim_flash[slot & 1U][sizeof(cdfoc_flash_hdr_t)] ^= 0x5AU;
}
#endif
